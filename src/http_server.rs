//! Plain-TCP async HTTP/1.1 server wrapping [`picoserve`] and bound to a [`Net`] handle.
//!
//! Operates on plain TCP (`http://`) in v1; TLS / HTTPS is outside v1 scope.

use alloc::{boxed::Box, vec, vec::Vec};
use core::{
    cell::RefCell,
    future::{Future, poll_fn},
    pin::Pin,
    sync::atomic::{AtomicBool, Ordering},
    task::Poll,
};

use embassy_sync::{
    blocking_mutex::{Mutex as BlockingMutex, raw::CriticalSectionRawMutex},
    waitqueue::MultiWakerRegistration,
};
use embassy_time::{Duration, Timer};
pub use picoserve;

use crate::{
    Error, Result,
    overlay::{WIFI_SOCKETS, WifiSlot},
    wifi::Net,
};

const MIN_TCP_BUF: usize = 256;
const MIN_HTTP_BUF: usize = 512;
const MAX_BUF_BYTES: usize = 16 * 1024;

/// Configuration for [`HttpServer`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HttpServerConfig {
    /// Local TCP port to listen on (default: `80`).
    pub port: u16,
    /// Number of concurrent TCP connection handlers (`1..=WIFI_SOCKETS`, default: `2`).
    pub max_connections: usize,
    /// Per-connection TCP RX socket buffer size in bytes (`256..=16384`, default: `1024`).
    pub rx_buf_size: usize,
    /// Per-connection TCP TX socket buffer size in bytes (`256..=16384`, default: `1024`).
    pub tx_buf_size: usize,
    /// Per-connection `picoserve` HTTP scratch buffer size in bytes (`512..=16384`, default: `2048`).
    pub http_buf_size: usize,
    /// Whether to allow HTTP/1.1 keep-alive connections (default: `false` to free sockets promptly).
    pub keep_alive: bool,
    /// Timeout waiting for the first HTTP request line after TCP accept (default: `5s`).
    pub start_read_timeout: Duration,
    /// Timeout waiting for subsequent requests on a keep-alive connection (default: `1s`).
    pub persistent_read_timeout: Duration,
    /// Timeout reading an incoming HTTP request body/headers (default: `3s`).
    pub read_request_timeout: Duration,
    /// Timeout writing an HTTP response (default: `1s`).
    pub write_timeout: Duration,
    /// Grace period allowed for active requests to finish when shutting down (default: `100ms`).
    pub shutdown_timeout: Duration,
}

impl Default for HttpServerConfig {
    fn default() -> Self {
        Self::new()
    }
}

impl HttpServerConfig {
    /// Create default [`HttpServerConfig`] (`port = 80`, `max_connections = 2`).
    pub const fn new() -> Self {
        Self {
            port: 80,
            max_connections: 2,
            rx_buf_size: 1024,
            tx_buf_size: 1024,
            http_buf_size: 2048,
            keep_alive: false,
            start_read_timeout: Duration::from_secs(5),
            persistent_read_timeout: Duration::from_secs(1),
            read_request_timeout: Duration::from_secs(3),
            write_timeout: Duration::from_secs(1),
            shutdown_timeout: Duration::from_millis(100),
        }
    }

    /// Set the TCP listening port (`!= 0`).
    pub const fn with_port(mut self, port: u16) -> Self {
        self.port = port;
        self
    }

    /// Set the maximum number of concurrent connection workers (`1..=WIFI_SOCKETS`).
    pub const fn with_max_connections(mut self, max_connections: usize) -> Self {
        self.max_connections = max_connections;
        self
    }

    /// Enable or disable HTTP/1.1 persistent keep-alive connections.
    pub const fn with_keep_alive(mut self, keep_alive: bool) -> Self {
        self.keep_alive = keep_alive;
        self
    }

    /// Configure per-connection RX, TX, and HTTP scratch buffer sizes in bytes.
    pub const fn with_buffer_sizes(
        mut self,
        rx_buf_size: usize,
        tx_buf_size: usize,
        http_buf_size: usize,
    ) -> Self {
        self.rx_buf_size = rx_buf_size;
        self.tx_buf_size = tx_buf_size;
        self.http_buf_size = http_buf_size;
        self
    }

    /// Set the graceful shutdown timeout.
    pub const fn with_shutdown_timeout(mut self, timeout: Duration) -> Self {
        self.shutdown_timeout = timeout;
        self
    }

    pub(crate) fn validate(&self) -> Result<()> {
        if self.port == 0
            || self.max_connections == 0
            || self.max_connections > WIFI_SOCKETS
            || self.rx_buf_size < MIN_TCP_BUF
            || self.rx_buf_size > MAX_BUF_BYTES
            || self.tx_buf_size < MIN_TCP_BUF
            || self.tx_buf_size > MAX_BUF_BYTES
            || self.http_buf_size < MIN_HTTP_BUF
            || self.http_buf_size > MAX_BUF_BYTES
        {
            return Err(Error::HttpError);
        }
        Ok(())
    }

    fn into_picoserve(self) -> picoserve::Config {
        let timeouts = picoserve::Timeouts {
            start_read_request: self.start_read_timeout,
            persistent_start_read_request: self.persistent_read_timeout,
            read_request: self.read_request_timeout,
            write: self.write_timeout,
        };
        let cfg = picoserve::Config::new(timeouts);
        if self.keep_alive {
            cfg.keep_connection_alive()
        } else {
            cfg.close_connection_after_response()
        }
    }
}

struct SocketPoolGuard<'a> {
    slot: &'a WifiSlot,
    reserved: usize,
}

impl<'a> SocketPoolGuard<'a> {
    fn reserve(slot: &'a WifiSlot, count: usize) -> Result<Self> {
        let mut guard = Self { slot, reserved: 0 };
        for _ in 0..count {
            slot.try_reserve_socket()?;
            guard.reserved += 1;
        }
        Ok(guard)
    }
}

impl Drop for SocketPoolGuard<'_> {
    fn drop(&mut self) {
        for _ in 0..self.reserved {
            self.slot.release_socket();
        }
    }
}

struct ShutdownBus {
    triggered: AtomicBool,
    wakers: BlockingMutex<CriticalSectionRawMutex, RefCell<MultiWakerRegistration<WIFI_SOCKETS>>>,
}

impl ShutdownBus {
    fn new() -> Self {
        Self {
            triggered: AtomicBool::new(false),
            wakers: BlockingMutex::new(RefCell::new(MultiWakerRegistration::new())),
        }
    }

    fn trigger(&self) {
        self.triggered.store(true, Ordering::Release);
        self.wakers.lock(|w| w.borrow_mut().wake());
    }

    async fn wait(&self) {
        poll_fn(|cx| {
            if self.triggered.load(Ordering::Acquire) {
                return Poll::Ready(());
            }
            self.wakers.lock(|w| w.borrow_mut().register(cx.waker()));
            if self.triggered.load(Ordering::Acquire) {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum StopReason {
    UserSignal,
    RadioDraining,
}

/// Plain-TCP async HTTP/1.1 server wrapping [`picoserve`] and bound to a [`Net`] handle.
///
/// Serves up to [`HttpServerConfig::max_connections`] concurrent connections and cancels cleanly
/// when the underlying Wi-Fi / SoftAP session stops or drains.
pub struct HttpServer {
    net: Net,
    config: HttpServerConfig,
}

impl HttpServer {
    /// Create a new [`HttpServer`] on `net` with default [`HttpServerConfig`] (port `80`).
    pub fn new(net: Net) -> Self {
        Self {
            net,
            config: HttpServerConfig::default(),
        }
    }

    /// Create a new [`HttpServer`] on `net` with explicit [`HttpServerConfig`].
    pub fn with_config(net: Net, config: HttpServerConfig) -> Result<Self> {
        config.validate()?;
        Ok(Self { net, config })
    }

    /// Returns the active [`HttpServerConfig`].
    pub const fn config(&self) -> &HttpServerConfig {
        &self.config
    }

    /// Serve `router` until the underlying Wi-Fi / SoftAP session stops or drains.
    ///
    /// Returns `Err(Error::RadioStopped)` when the parent session begins draining.
    pub async fn serve<P>(&self, router: &picoserve::Router<P>) -> Result<()>
    where
        P: picoserve::routing::PathRouter,
    {
        self.serve_with_state_until(router, &(), core::future::pending())
            .await
    }

    /// Serve a stateful `router` with `state` until the underlying Wi-Fi / SoftAP session stops.
    pub async fn serve_with_state<P, S>(
        &self,
        router: &picoserve::Router<P, S>,
        state: &S,
    ) -> Result<()>
    where
        P: picoserve::routing::PathRouter<S>,
    {
        self.serve_with_state_until(router, state, core::future::pending())
            .await
    }

    /// Serve `router` until either `shutdown` completes (`Ok(())`) or the radio drains
    /// (`Err(Error::RadioStopped)`).
    pub async fn serve_until<P, F>(&self, router: &picoserve::Router<P>, shutdown: F) -> Result<()>
    where
        P: picoserve::routing::PathRouter,
        F: Future<Output = ()>,
    {
        self.serve_with_state_until(router, &(), shutdown).await
    }

    /// Serve stateful `router` with `state` until either `shutdown` completes (`Ok(())`) or the
    /// radio drains (`Err(Error::RadioStopped)`).
    pub async fn serve_with_state_until<P, S, F>(
        &self,
        router: &picoserve::Router<P, S>,
        state: &S,
        shutdown: F,
    ) -> Result<()>
    where
        P: picoserve::routing::PathRouter<S>,
        F: Future<Output = ()>,
    {
        let lease = self.net.lease()?;
        let slot = lease.slot();
        let _sock_guard = SocketPoolGuard::reserve(slot, self.config.max_connections)?;
        let stack = lease.stack();
        let pico_cfg = self.config.into_picoserve();
        let bus = ShutdownBus::new();

        let rx_size = self.config.rx_buf_size;
        let tx_size = self.config.tx_buf_size;
        let http_size = self.config.http_buf_size;
        let per_conn = rx_size + tx_size + http_size;
        let mut slab = vec![0u8; per_conn * self.config.max_connections].into_boxed_slice();
        let port = self.config.port;
        let shutdown_timeout = self.config.shutdown_timeout;
        let bound = shutdown_timeout + Duration::from_millis(50);

        let stop_reason = {
            let mut workers: Vec<Option<Pin<Box<dyn Future<Output = ()> + '_>>>> =
                Vec::with_capacity(self.config.max_connections);
            for (id, conn_buf) in slab.chunks_exact_mut(per_conn).enumerate() {
                let app = router.shared().with_state(state);
                let bus_ref = &bus;
                let cfg_ref = &pico_cfg;

                workers.push(Some(Box::pin(async move {
                    let (rx_buf, rest) = conn_buf.split_at_mut(rx_size);
                    let (tx_buf, http_buf) = rest.split_at_mut(tx_size);
                    let _ = picoserve::Server::new(&app, cfg_ref, http_buf)
                        .with_graceful_shutdown(bus_ref.wait(), shutdown_timeout)
                        .listen_and_serve(id, stack, port, rx_buf, tx_buf)
                        .await;
                })));
            }

            let mut shutdown_fut = core::pin::pin!(shutdown);
            let mut drain_fut = core::pin::pin!(self.net.wait_draining());
            let mut stop_reason: Option<StopReason> = None;
            let mut shutdown_timer: Option<Timer> = None;

            poll_fn(|cx| {
                if stop_reason.is_none() {
                    if shutdown_fut.as_mut().poll(cx).is_ready() {
                        stop_reason = Some(StopReason::UserSignal);
                        bus.trigger();
                        shutdown_timer = Some(Timer::after(bound));
                    } else if drain_fut.as_mut().poll(cx).is_ready() {
                        stop_reason = Some(StopReason::RadioDraining);
                        bus.trigger();
                        shutdown_timer = Some(Timer::after(bound));
                    }
                }

                let mut all_done = true;
                for slot in workers.iter_mut() {
                    if let Some(worker) = slot.as_mut() {
                        if worker.as_mut().poll(cx).is_ready() {
                            *slot = None;
                        } else {
                            all_done = false;
                        }
                    }
                }

                if all_done {
                    let reason = stop_reason.unwrap_or_else(|| {
                        if self.net.is_active() {
                            StopReason::UserSignal
                        } else {
                            StopReason::RadioDraining
                        }
                    });
                    return Poll::Ready(reason);
                }

                if let Some(timer) = shutdown_timer.as_mut()
                    && Pin::new(timer).poll(cx).is_ready()
                {
                    return Poll::Ready(stop_reason.unwrap_or(StopReason::UserSignal));
                }

                Poll::Pending
            })
            .await
        };

        match stop_reason {
            StopReason::UserSignal => Ok(()),
            StopReason::RadioDraining => Err(Error::RadioStopped),
        }
    }
}
