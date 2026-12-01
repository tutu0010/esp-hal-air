//! Data-plane networking primitives for [`Net`]: IPv4 config switching, DNS resolution,
//! TCP client/listener streams, and UDP sockets bound by the Epoch-Lease runtime.

use alloc::{boxed::Box, vec};
use core::{
    mem::ManuallyDrop,
    net::{Ipv4Addr, Ipv6Addr, SocketAddr, SocketAddrV4},
    sync::atomic::Ordering,
};

use embassy_futures::select::{Either, select, select3, Either3};
use embassy_net::{IpAddress, IpEndpoint, dns::DnsQueryType};
use embassy_time::{Duration, Instant, Timer};
pub use embassy_net::udp::PacketMetadata as UdpPacketMetadata;

use crate::{
    Error, Result,
    overlay::{self, WIFI_SOCKETS, WifiLease},
    wifi::{IpConfig, Net},
};

const DEFAULT_DNS_TIMEOUT: Duration = Duration::from_secs(10);
const DEFAULT_CONNECT_TIMEOUT: Duration = Duration::from_secs(15);
const DEFAULT_CLOSE_TIMEOUT: Duration = Duration::from_secs(2);

/// Target endpoint for TCP connections or UDP datagrams.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RemoteEndpoint<'a> {
    /// Concrete IPv4 socket address (`ip:port`).
    V4(SocketAddrV4),
    /// Hostname (or IPv4 literal string) paired with a TCP/UDP port.
    Host(&'a str, u16),
}

impl From<SocketAddrV4> for RemoteEndpoint<'_> {
    fn from(addr: SocketAddrV4) -> Self {
        Self::V4(addr)
    }
}

impl From<(Ipv4Addr, u16)> for RemoteEndpoint<'_> {
    fn from((ip, port): (Ipv4Addr, u16)) -> Self {
        Self::V4(SocketAddrV4::new(ip, port))
    }
}

impl<'a> From<(&'a str, u16)> for RemoteEndpoint<'a> {
    fn from((host, port): (&'a str, u16)) -> Self {
        Self::Host(host, port)
    }
}

impl TryFrom<SocketAddr> for RemoteEndpoint<'_> {
    type Error = Error;

    fn try_from(addr: SocketAddr) -> Result<Self> {
        match addr {
            SocketAddr::V4(v4) => Ok(Self::V4(v4)),
            SocketAddr::V6(_) => Err(Error::NetworkError),
        }
    }
}

impl RemoteEndpoint<'_> {
    async fn resolve(self, net: &Net, timeout: Duration) -> Result<SocketAddrV4> {
        match self {
            Self::V4(addr) => {
                if addr.port() == 0 {
                    return Err(Error::NetworkError);
                }
                Ok(addr)
            }
            Self::Host(host, port) => {
                if port == 0 {
                    return Err(Error::NetworkError);
                }
                let ip = net.resolve_with_timeout(host, timeout).await?;
                Ok(SocketAddrV4::new(ip, port))
            }
        }
    }
}

fn endpoint_to_v4(ep: IpEndpoint) -> Result<SocketAddrV4> {
    match ep.addr {
        IpAddress::Ipv4(ip) => Ok(SocketAddrV4::new(ip, ep.port)),
    }
}

impl Net {
    /// Update the IPv4 addressing mode (DHCPv4 or static IPv4) on the active Wi-Fi stack.
    pub fn set_ip_config(&self, ip_config: IpConfig) -> Result<()> {
        let lease = self.lease()?;
        let slot = lease.slot();
        if slot.is_ap && matches!(ip_config, IpConfig::Dhcp) {
            return Err(Error::InvalidState);
        }
        let current = slot.ip_config();
        if matches!(current, IpConfig::Static(_)) && matches!(ip_config, IpConfig::Dhcp) {
            // Switching from Static -> Dhcp adds the internal DHCPv4 socket to `SocketSet`.
            let active = slot.active_sockets.load(Ordering::Acquire);
            if active.saturating_add(2 + slot.extra_reserved_sockets) > WIFI_SOCKETS {
                return Err(Error::NetworkError);
            }
        }
        lease.stack().set_config_v4(ip_config.into_embassy_v4());
        slot.set_ip_config(ip_config);
        slot.dns_cache_clear();
        Ok(())
    }

    /// Returns the active IPv4 addressing mode (DHCPv4 or static IPv4).
    pub fn ip_config_mode(&self) -> Result<IpConfig> {
        let lease = self.lease()?;
        Ok(lease.slot().ip_config())
    }

    /// Returns the total compile-time `smoltcp` socket capacity (`WIFI_SOCKETS`).
    pub const fn socket_capacity(self) -> usize {
        WIFI_SOCKETS
    }

    /// Returns the number of remaining user socket slots available for TCP/UDP/HTTP/MQTT.
    pub fn available_sockets(&self) -> Result<usize> {
        let lease = self.lease()?;
        Ok(lease.slot().available_sockets())
    }

    /// Resolve a hostname (or IPv4 literal) to an IPv4 address using the default 10s timeout.
    pub async fn resolve(&self, host: &str) -> Result<Ipv4Addr> {
        self.resolve_with_timeout(host, DEFAULT_DNS_TIMEOUT).await
    }

    /// Resolve a hostname (or IPv4 literal) to an IPv4 address within `timeout`.
    pub async fn resolve_with_timeout(&self, host: &str, timeout: Duration) -> Result<Ipv4Addr> {
        let lease = self.lease()?;
        if host.is_empty() || host.parse::<Ipv6Addr>().is_ok() {
            return Err(Error::DnsFailed);
        }
        if let Ok(ip) = host.parse::<Ipv4Addr>() {
            return Ok(ip);
        }
        if let Some(ip) = lease.slot().dns_cache_get(host) {
            return Ok(ip);
        }
        match select3(
            lease.stack().dns_query(host, DnsQueryType::A),
            self.wait_draining(),
            Timer::after(timeout),
        )
        .await
        {
            Either3::First(Ok(addrs)) => match addrs.first() {
                Some(IpAddress::Ipv4(ip)) => {
                    lease.slot().dns_cache_put(host, *ip);
                    Ok(*ip)
                }
                None => Err(Error::DnsFailed),
            },
            Either3::First(Err(_)) | Either3::Third(()) => Err(Error::DnsFailed),
            Either3::Second(()) => Err(Error::RadioStopped),
        }
    }

    /// Resolve a hostname (or IPv4 literal) to up to 4 IPv4 addresses within `timeout`.
    pub async fn resolve_all(
        &self,
        host: &str,
        timeout: Duration,
    ) -> Result<heapless::Vec<Ipv4Addr, 4>> {
        let lease = self.lease()?;
        if host.is_empty() || host.parse::<Ipv6Addr>().is_ok() {
            return Err(Error::DnsFailed);
        }
        if let Ok(ip) = host.parse::<Ipv4Addr>() {
            let mut out = heapless::Vec::new();
            let _ = out.push(ip);
            return Ok(out);
        }
        match select3(
            lease.stack().dns_query(host, DnsQueryType::A),
            self.wait_draining(),
            Timer::after(timeout),
        )
        .await
        {
            Either3::First(Ok(addrs)) => {
                let mut out = heapless::Vec::new();
                for IpAddress::Ipv4(ip) in addrs {
                    if out.push(ip).is_err() {
                        break;
                    }
                }
                if out.is_empty() {
                    Err(Error::DnsFailed)
                } else {
                    Ok(out)
                }
            }
            Either3::First(Err(_)) | Either3::Third(()) => Err(Error::DnsFailed),
            Either3::Second(()) => Err(Error::RadioStopped),
        }
    }

    /// Open a plain-TCP client connection to `remote` using caller-supplied socket buffers.
    pub async fn tcp_connect<'buf>(
        &self,
        remote: impl Into<RemoteEndpoint<'_>>,
        rx_buf: &'buf mut [u8],
        tx_buf: &'buf mut [u8],
    ) -> Result<TcpStream<'buf>> {
        self.tcp_connect_with_timeout(remote, rx_buf, tx_buf, DEFAULT_CONNECT_TIMEOUT)
            .await
    }

    /// Open a plain-TCP client connection to `remote` within `timeout`.
    pub async fn tcp_connect_with_timeout<'buf>(
        &self,
        remote: impl Into<RemoteEndpoint<'_>>,
        rx_buf: &'buf mut [u8],
        tx_buf: &'buf mut [u8],
        timeout: Duration,
    ) -> Result<TcpStream<'buf>> {
        if rx_buf.is_empty() || tx_buf.is_empty() {
            return Err(Error::NetworkError);
        }
        let deadline = Instant::now() + timeout;
        let remote_addr = remote.into().resolve(self, timeout).await?;
        let lease = overlay::acquire_wifi_lease::<'static>(self.epoch)?;
        // SAFETY: `socket` is wrapped in `TcpStream` whose `Drop` drops `socket` before `_lease`.
        let slot = unsafe { lease.slot_static() };
        slot.try_reserve_socket()?;
        let stack = unsafe { lease.stack_static() };
        let socket = embassy_net::tcp::TcpSocket::new(stack, rx_buf, tx_buf);
        let mut stream = TcpStream {
            socket: ManuallyDrop::new(socket),
            net: *self,
            _lease: lease,
        };

        let endpoint = (IpAddress::Ipv4(*remote_addr.ip()), remote_addr.port());
        match select3(
            stream.socket.connect(endpoint),
            self.wait_draining(),
            Timer::at(deadline),
        )
        .await
        {
            Either3::First(Ok(())) => Ok(stream),
            Either3::First(Err(_)) | Either3::Third(()) => Err(Error::NetworkError),
            Either3::Second(()) => Err(Error::RadioStopped),
        }
    }

    /// Create a TCP listener bound to `port`.
    pub fn tcp_listen(&self, port: u16) -> Result<TcpListener> {
        if port == 0 {
            return Err(Error::NetworkError);
        }
        let _lease = self.lease()?;
        Ok(TcpListener { net: *self, port })
    }

    /// Convenience helper: listen on `port` and accept a single incoming TCP connection.
    pub async fn tcp_accept<'buf>(
        &self,
        port: u16,
        rx_buf: &'buf mut [u8],
        tx_buf: &'buf mut [u8],
    ) -> Result<TcpStream<'buf>> {
        self.tcp_listen(port)?.accept(rx_buf, tx_buf).await
    }

    /// Convenience helper: listen on `port` and accept a single incoming TCP connection within `timeout`.
    pub async fn tcp_accept_with_timeout<'buf>(
        &self,
        port: u16,
        rx_buf: &'buf mut [u8],
        tx_buf: &'buf mut [u8],
        timeout: Duration,
    ) -> Result<TcpStream<'buf>> {
        self.tcp_listen(port)?
            .accept_with_timeout(rx_buf, tx_buf, Some(timeout))
            .await
    }

    /// Create an unbound UDP socket backed by `buffers`.
    pub fn udp_socket<'buf, const RX_BUF: usize, const TX_BUF: usize, const RX_META: usize, const TX_META: usize>(
        &self,
        buffers: &'buf mut UdpBuffers<RX_BUF, TX_BUF, RX_META, TX_META>,
    ) -> Result<UdpSocket<'buf>> {
        self.udp_from_raw_buffers(
            &mut buffers.rx_meta,
            &mut buffers.rx_buf,
            &mut buffers.tx_meta,
            &mut buffers.tx_buf,
        )
    }

    /// Create a UDP socket bound to `port` (`0` selects an ephemeral local port).
    pub fn udp_bind<'buf, const RX_BUF: usize, const TX_BUF: usize, const RX_META: usize, const TX_META: usize>(
        &self,
        port: u16,
        buffers: &'buf mut UdpBuffers<RX_BUF, TX_BUF, RX_META, TX_META>,
    ) -> Result<UdpSocket<'buf>> {
        let mut sock = self.udp_socket(buffers)?;
        sock.bind(port)?;
        Ok(sock)
    }

    /// Create an unbound UDP socket from raw caller-supplied slices.
    pub fn udp_from_raw_buffers<'buf>(
        &self,
        rx_meta: &'buf mut [UdpPacketMetadata],
        rx_buf: &'buf mut [u8],
        tx_meta: &'buf mut [UdpPacketMetadata],
        tx_buf: &'buf mut [u8],
    ) -> Result<UdpSocket<'buf>> {
        if rx_meta.is_empty() || rx_buf.is_empty() || tx_meta.is_empty() || tx_buf.is_empty() {
            return Err(Error::NetworkError);
        }
        let lease = overlay::acquire_wifi_lease::<'static>(self.epoch)?;
        // SAFETY: `UdpSocket::drop` drops `socket` strictly before `_lease` is dropped.
        let slot = unsafe { lease.slot_static() };
        slot.try_reserve_socket()?;
        let stack = unsafe { lease.stack_static() };
        let socket = embassy_net::udp::UdpSocket::new(stack, rx_meta, rx_buf, tx_meta, tx_buf);
        Ok(UdpSocket {
            socket: ManuallyDrop::new(socket),
            net: *self,
            _lease: lease,
        })
    }
}

/// Epoch-leased TCP listener on `Net`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TcpListener {
    net: Net,
    port: u16,
}

impl TcpListener {
    /// Returns the local TCP port this listener accepts connections on.
    pub const fn port(&self) -> u16 {
        self.port
    }

    /// Wait for and accept an incoming TCP connection using `rx_buf` and `tx_buf`.
    pub async fn accept<'buf>(
        &self,
        rx_buf: &'buf mut [u8],
        tx_buf: &'buf mut [u8],
    ) -> Result<TcpStream<'buf>> {
        self.accept_with_timeout(rx_buf, tx_buf, None).await
    }

    /// Wait for and accept an incoming TCP connection, optionally bounded by `timeout`.
    pub async fn accept_with_timeout<'buf>(
        &self,
        rx_buf: &'buf mut [u8],
        tx_buf: &'buf mut [u8],
        timeout: Option<Duration>,
    ) -> Result<TcpStream<'buf>> {
        if self.port == 0 || rx_buf.is_empty() || tx_buf.is_empty() {
            return Err(Error::NetworkError);
        }
        let lease = overlay::acquire_wifi_lease::<'static>(self.net.epoch)?;
        // SAFETY: `TcpStream::drop` drops `socket` strictly before `_lease` is dropped.
        let slot = unsafe { lease.slot_static() };
        slot.try_reserve_socket()?;
        let stack = unsafe { lease.stack_static() };
        let socket = embassy_net::tcp::TcpSocket::new(stack, rx_buf, tx_buf);
        let mut stream = TcpStream {
            socket: ManuallyDrop::new(socket),
            net: self.net,
            _lease: lease,
        };

        let res = if let Some(limit) = timeout {
            match select3(
                stream.socket.accept(self.port),
                self.net.wait_draining(),
                Timer::after(limit),
            )
            .await
            {
                Either3::First(Ok(())) => Ok(()),
                Either3::First(Err(_)) | Either3::Third(()) => Err(Error::NetworkError),
                Either3::Second(()) => Err(Error::RadioStopped),
            }
        } else {
            match select(stream.socket.accept(self.port), self.net.wait_draining()).await {
                Either::First(Ok(())) => Ok(()),
                Either::First(Err(_)) => Err(Error::NetworkError),
                Either::Second(()) => Err(Error::RadioStopped),
            }
        };

        res.map(|()| stream)
    }
}

/// Active plain-TCP stream pinned by an epoch-checked [`WifiLease`].
///
/// Cancels in-flight async I/O immediately with `Err(Error::RadioStopped)` when the parent
/// Wi-Fi session begins draining/stopping.
pub struct TcpStream<'buf> {
    socket: ManuallyDrop<embassy_net::tcp::TcpSocket<'buf>>,
    net: Net,
    _lease: WifiLease<'static>,
}

impl Drop for TcpStream<'_> {
    fn drop(&mut self) {
        // SAFETY: `socket` is dropped once here before releasing the socket reservation and
        // before `_lease` drops at the end of `Drop`.
        unsafe { ManuallyDrop::drop(&mut self.socket) };
        unsafe { self._lease.slot_static() }.release_socket();
    }
}

impl<'buf> TcpStream<'buf> {
    /// Returns the parent [`Net`] handle.
    pub const fn net(&self) -> Net {
        self.net
    }

    /// Read up to `buf.len()` bytes from the stream (`Ok(0)` indicates remote EOF).
    pub async fn read(&mut self, buf: &mut [u8]) -> Result<usize> {
        if !self.net.is_active() {
            return Err(Error::RadioStopped);
        }
        if buf.is_empty() {
            return Ok(0);
        }
        match select(self.socket.read(buf), self.net.wait_draining()).await {
            Either::First(Ok(n)) => Ok(n),
            Either::First(Err(_)) => Err(Error::NetworkError),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }

    /// Read the exact number of bytes required to fill `buf`.
    pub async fn read_exact(&mut self, mut buf: &mut [u8]) -> Result<()> {
        while !buf.is_empty() {
            let n = self.read(buf).await?;
            if n == 0 {
                return Err(Error::NetworkError);
            }
            buf = &mut buf[n..];
        }
        Ok(())
    }

    /// Write up to `buf.len()` bytes to the stream.
    pub async fn write(&mut self, buf: &[u8]) -> Result<usize> {
        if !self.net.is_active() {
            return Err(Error::RadioStopped);
        }
        if buf.is_empty() {
            return Ok(0);
        }
        match select(self.socket.write(buf), self.net.wait_draining()).await {
            Either::First(Ok(n)) => Ok(n),
            Either::First(Err(_)) => Err(Error::NetworkError),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }

    /// Write the entire `buf` slice to the stream.
    pub async fn write_all(&mut self, mut buf: &[u8]) -> Result<()> {
        while !buf.is_empty() {
            let n = self.write(buf).await?;
            if n == 0 {
                return Err(Error::NetworkError);
            }
            buf = &buf[n..];
        }
        Ok(())
    }

    /// Flush buffered TX bytes and wait for remote TCP ACK.
    pub async fn flush(&mut self) -> Result<()> {
        if !self.net.is_active() {
            return Err(Error::RadioStopped);
        }
        match select(self.socket.flush(), self.net.wait_draining()).await {
            Either::First(Ok(())) => Ok(()),
            Either::First(Err(_)) => Err(Error::NetworkError),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }

    /// Gracefully initiate TCP FIN close and flush (aborting if the peer stalls past 2s).
    pub async fn close(&mut self) -> Result<()> {
        self.socket.close();
        match select3(
            self.socket.flush(),
            self.net.wait_draining(),
            Timer::after(DEFAULT_CLOSE_TIMEOUT),
        )
        .await
        {
            Either3::First(Ok(())) => Ok(()),
            Either3::First(Err(_)) => Err(Error::NetworkError),
            Either3::Second(()) => Err(Error::RadioStopped),
            Either3::Third(()) => {
                self.socket.abort();
                Ok(())
            }
        }
    }

    /// Immediately abort the TCP connection (sends RST).
    pub fn abort(&mut self) {
        self.socket.abort();
    }

    /// Set the socket inactivity timeout.
    pub fn set_timeout(&mut self, duration: Option<Duration>) {
        self.socket.set_timeout(duration);
    }

    /// Set the TCP keep-alive interval.
    pub fn set_keep_alive(&mut self, interval: Option<Duration>) {
        self.socket.set_keep_alive(interval);
    }

    /// Enable or disable Nagle's algorithm.
    pub fn set_nagle_enabled(&mut self, enabled: bool) {
        self.socket.set_nagle_enabled(enabled);
    }

    /// Returns the local IPv4 socket endpoint, if bound/connected.
    pub fn local_endpoint(&self) -> Option<SocketAddrV4> {
        self.socket
            .local_endpoint()
            .and_then(|ep| endpoint_to_v4(ep).ok())
    }

    /// Returns the remote IPv4 socket endpoint, if connected.
    pub fn remote_endpoint(&self) -> Option<SocketAddrV4> {
        self.socket
            .remote_endpoint()
            .and_then(|ep| endpoint_to_v4(ep).ok())
    }

    /// Returns `true` if the receive half is open.
    pub fn may_recv(&self) -> bool {
        self.socket.may_recv()
    }

    /// Returns `true` if the transmit half is open.
    pub fn may_send(&self) -> bool {
        self.socket.may_send()
    }

    /// Split into independent reader and writer halves borrowing this stream.
    pub fn split(&mut self) -> (TcpReader<'_>, TcpWriter<'_>) {
        let (rx, tx) = self.socket.split();
        (
            TcpReader {
                inner: rx,
                net: self.net,
            },
            TcpWriter {
                inner: tx,
                net: self.net,
            },
        )
    }
}

impl embedded_io_async::ErrorType for TcpStream<'_> {
    type Error = Error;
}

impl embedded_io_async::Read for TcpStream<'_> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize> {
        TcpStream::read(self, buf).await
    }
}

impl embedded_io_async::Write for TcpStream<'_> {
    async fn write(&mut self, buf: &[u8]) -> Result<usize> {
        TcpStream::write(self, buf).await
    }

    async fn flush(&mut self) -> Result<()> {
        TcpStream::flush(self).await
    }
}

/// Reader half of a split [`TcpStream`].
pub struct TcpReader<'a> {
    inner: embassy_net::tcp::TcpReader<'a>,
    net: Net,
}

impl TcpReader<'_> {
    /// Read up to `buf.len()` bytes (`Ok(0)` indicates remote EOF).
    pub async fn read(&mut self, buf: &mut [u8]) -> Result<usize> {
        if !self.net.is_active() {
            return Err(Error::RadioStopped);
        }
        if buf.is_empty() {
            return Ok(0);
        }
        match select(self.inner.read(buf), self.net.wait_draining()).await {
            Either::First(Ok(n)) => Ok(n),
            Either::First(Err(_)) => Err(Error::NetworkError),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }

    /// Read the exact number of bytes required to fill `buf`.
    pub async fn read_exact(&mut self, mut buf: &mut [u8]) -> Result<()> {
        while !buf.is_empty() {
            let n = self.read(buf).await?;
            if n == 0 {
                return Err(Error::NetworkError);
            }
            buf = &mut buf[n..];
        }
        Ok(())
    }
}

impl embedded_io_async::ErrorType for TcpReader<'_> {
    type Error = Error;
}

impl embedded_io_async::Read for TcpReader<'_> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize> {
        TcpReader::read(self, buf).await
    }
}

/// Writer half of a split [`TcpStream`].
pub struct TcpWriter<'a> {
    inner: embassy_net::tcp::TcpWriter<'a>,
    net: Net,
}

impl TcpWriter<'_> {
    /// Write up to `buf.len()` bytes.
    pub async fn write(&mut self, buf: &[u8]) -> Result<usize> {
        if !self.net.is_active() {
            return Err(Error::RadioStopped);
        }
        if buf.is_empty() {
            return Ok(0);
        }
        match select(self.inner.write(buf), self.net.wait_draining()).await {
            Either::First(Ok(n)) => Ok(n),
            Either::First(Err(_)) => Err(Error::NetworkError),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }

    /// Write the entire `buf` slice.
    pub async fn write_all(&mut self, mut buf: &[u8]) -> Result<()> {
        while !buf.is_empty() {
            let n = self.write(buf).await?;
            if n == 0 {
                return Err(Error::NetworkError);
            }
            buf = &buf[n..];
        }
        Ok(())
    }

    /// Flush buffered TX bytes and wait for remote TCP ACK.
    pub async fn flush(&mut self) -> Result<()> {
        if !self.net.is_active() {
            return Err(Error::RadioStopped);
        }
        match select(self.inner.flush(), self.net.wait_draining()).await {
            Either::First(Ok(())) => Ok(()),
            Either::First(Err(_)) => Err(Error::NetworkError),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }
}

impl embedded_io_async::ErrorType for TcpWriter<'_> {
    type Error = Error;
}

impl embedded_io_async::Write for TcpWriter<'_> {
    async fn write(&mut self, buf: &[u8]) -> Result<usize> {
        TcpWriter::write(self, buf).await
    }

    async fn flush(&mut self) -> Result<()> {
        TcpWriter::flush(self).await
    }
}

/// Pre-allocated UDP socket buffers (`rx_meta`, `rx_buf`, `tx_meta`, `tx_buf`).
pub struct UdpBuffers<
    const RX_BUF: usize = 1024,
    const TX_BUF: usize = 1024,
    const RX_META: usize = 4,
    const TX_META: usize = 4,
> {
    pub rx_meta: [UdpPacketMetadata; RX_META],
    pub rx_buf: [u8; RX_BUF],
    pub tx_meta: [UdpPacketMetadata; TX_META],
    pub tx_buf: [u8; TX_BUF],
}

impl<const RX_BUF: usize, const TX_BUF: usize, const RX_META: usize, const TX_META: usize>
    UdpBuffers<RX_BUF, TX_BUF, RX_META, TX_META>
{
    /// Create zero-initialized UDP socket buffers.
    pub const fn new() -> Self {
        Self {
            rx_meta: [UdpPacketMetadata::EMPTY; RX_META],
            rx_buf: [0u8; RX_BUF],
            tx_meta: [UdpPacketMetadata::EMPTY; TX_META],
            tx_buf: [0u8; TX_BUF],
        }
    }
}

impl<const RX_BUF: usize, const TX_BUF: usize, const RX_META: usize, const TX_META: usize> Default
    for UdpBuffers<RX_BUF, TX_BUF, RX_META, TX_META>
{
    fn default() -> Self {
        Self::new()
    }
}

/// Active UDP socket pinned by an epoch-checked [`WifiLease`].
pub struct UdpSocket<'buf> {
    socket: ManuallyDrop<embassy_net::udp::UdpSocket<'buf>>,
    net: Net,
    _lease: WifiLease<'static>,
}

impl Drop for UdpSocket<'_> {
    fn drop(&mut self) {
        // SAFETY: `socket` is dropped once here before releasing the socket reservation and
        // before `_lease` drops at the end of `Drop`.
        unsafe { ManuallyDrop::drop(&mut self.socket) };
        unsafe { self._lease.slot_static() }.release_socket();
    }
}

impl UdpSocket<'_> {
    /// Bind the socket to a local UDP port (`0` allocates an ephemeral port).
    pub fn bind(&mut self, port: u16) -> Result<()> {
        if !self.net.is_active() {
            return Err(Error::RadioStopped);
        }
        self.socket.bind(port).map_err(|_| Error::NetworkError)
    }

    /// Returns the bound local port (`0` if unbound).
    pub fn local_port(&self) -> u16 {
        self.socket.endpoint().port
    }

    /// Send a datagram to `remote` (resolving hostnames if needed).
    ///
    /// The socket must already be bound via [`Self::bind`] or [`Net::udp_bind`].
    pub async fn send_to(&self, buf: &[u8], remote: impl Into<RemoteEndpoint<'_>>) -> Result<()> {
        if !self.net.is_active() {
            return Err(Error::RadioStopped);
        }
        if self.local_port() == 0 {
            return Err(Error::NetworkError);
        }
        let addr = remote.into().resolve(&self.net, DEFAULT_DNS_TIMEOUT).await?;
        self.send_to_v4(buf, addr).await
    }

    /// Send a datagram to a concrete IPv4 socket address without DNS lookup.
    pub async fn send_to_v4(&self, buf: &[u8], remote: SocketAddrV4) -> Result<()> {
        if !self.net.is_active() {
            return Err(Error::RadioStopped);
        }
        if remote.port() == 0 {
            return Err(Error::NetworkError);
        }
        let endpoint = (IpAddress::Ipv4(*remote.ip()), remote.port());
        match select(self.socket.send_to(buf, endpoint), self.net.wait_draining()).await {
            Either::First(Ok(())) => Ok(()),
            Either::First(Err(_)) => Err(Error::NetworkError),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }

    /// Wait for and receive a datagram into `buf`, returning `(len, remote_addr)`.
    pub async fn recv_from(&self, buf: &mut [u8]) -> Result<(usize, SocketAddrV4)> {
        if !self.net.is_active() {
            return Err(Error::RadioStopped);
        }
        match select(self.socket.recv_from(buf), self.net.wait_draining()).await {
            Either::First(Ok((n, meta))) => Ok((n, endpoint_to_v4(meta.endpoint)?)),
            Either::First(Err(_)) => Err(Error::NetworkError),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }

    /// Wait for and receive a datagram within `timeout`.
    pub async fn recv_from_with_timeout(
        &self,
        buf: &mut [u8],
        timeout: Duration,
    ) -> Result<(usize, SocketAddrV4)> {
        if !self.net.is_active() {
            return Err(Error::RadioStopped);
        }
        match select3(
            self.socket.recv_from(buf),
            self.net.wait_draining(),
            Timer::after(timeout),
        )
        .await
        {
            Either3::First(Ok((n, meta))) => Ok((n, endpoint_to_v4(meta.endpoint)?)),
            Either3::First(Err(_)) | Either3::Third(()) => Err(Error::NetworkError),
            Either3::Second(()) => Err(Error::RadioStopped),
        }
    }

    /// Flush queued outgoing datagrams.
    pub async fn flush(&mut self) -> Result<()> {
        if !self.net.is_active() {
            return Err(Error::RadioStopped);
        }
        match select(self.socket.flush(), self.net.wait_draining()).await {
            Either::First(()) => Ok(()),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }

    /// Close the UDP socket.
    pub fn close(&mut self) {
        self.socket.close();
    }

    /// Returns `true` if the UDP socket is open.
    pub fn is_open(&self) -> bool {
        self.socket.is_open()
    }

    /// Returns `true` if the UDP socket has TX buffer capacity.
    pub fn may_send(&self) -> bool {
        self.socket.may_send()
    }

    /// Returns `true` if a received datagram is buffered.
    pub fn may_recv(&self) -> bool {
        self.socket.may_recv()
    }
}

/// Internal heap-backed `'static` TCP stream used by protocol clients (`MqttClient`) without
/// exposing self-referential lifetimes to callers.
#[cfg_attr(not(feature = "mqtt"), allow(dead_code))]
pub(crate) struct OwnedTcpStream {
    socket: ManuallyDrop<embassy_net::tcp::TcpSocket<'static>>,
    rx_ptr: *mut [u8],
    tx_ptr: *mut [u8],
    net: Net,
    // Drop order: `socket` and raw heap buffers are released in `Drop::drop` BEFORE `_lease`.
    _lease: WifiLease<'static>,
}

impl Drop for OwnedTcpStream {
    fn drop(&mut self) {
        // SAFETY:
        // 1. `socket` is dropped first so `smoltcp` removes the handle and never touches `rx_ptr`/`tx_ptr`.
        // 2. `rx_ptr` and `tx_ptr` were produced by `Box::into_raw` and have not been freed yet.
        // 3. `_lease` is still live during `drop()` and releases `WifiLease` immediately afterward.
        unsafe {
            ManuallyDrop::drop(&mut self.socket);
            drop(Box::from_raw(self.rx_ptr));
            drop(Box::from_raw(self.tx_ptr));
            self._lease.slot_static().release_socket();
        }
    }
}

#[cfg_attr(not(feature = "mqtt"), allow(dead_code))]
impl OwnedTcpStream {
    pub(crate) async fn connect(
        net: Net,
        remote: SocketAddrV4,
        rx_size: usize,
        tx_size: usize,
        timeout: Duration,
    ) -> Result<Self> {
        if rx_size == 0 || tx_size == 0 || remote.port() == 0 {
            return Err(Error::NetworkError);
        }
        let lease = overlay::acquire_wifi_lease::<'static>(net.epoch)?;
        // SAFETY: `OwnedTcpStream::drop` drops `socket` and frees buffers before `_lease` drops.
        let slot = unsafe { lease.slot_static() };
        slot.try_reserve_socket()?;
        let stack = unsafe { lease.stack_static() };

        let rx_ptr: *mut [u8] = Box::into_raw(vec![0u8; rx_size].into_boxed_slice());
        let tx_ptr: *mut [u8] = Box::into_raw(vec![0u8; tx_size].into_boxed_slice());
        // SAFETY: `rx_ptr` and `tx_ptr` are uniquely owned and live until after `socket` is dropped.
        let (rx_slice, tx_slice) = unsafe { (&mut *rx_ptr, &mut *tx_ptr) };

        let socket = embassy_net::tcp::TcpSocket::new(stack, rx_slice, tx_slice);
        let mut stream = Self {
            socket: ManuallyDrop::new(socket),
            rx_ptr,
            tx_ptr,
            net,
            _lease: lease,
        };

        let endpoint = (IpAddress::Ipv4(*remote.ip()), remote.port());
        match select3(
            stream.socket.connect(endpoint),
            net.wait_draining(),
            Timer::after(timeout),
        )
        .await
        {
            Either3::First(Ok(())) => Ok(stream),
            Either3::First(Err(_)) | Either3::Third(()) => Err(Error::NetworkError),
            Either3::Second(()) => Err(Error::RadioStopped),
        }
    }

    pub(crate) async fn close(&mut self) -> Result<()> {
        self.socket.close();
        match select3(
            self.socket.flush(),
            self.net.wait_draining(),
            Timer::after(DEFAULT_CLOSE_TIMEOUT),
        )
        .await
        {
            Either3::First(Ok(())) => Ok(()),
            Either3::First(Err(_)) => Err(Error::NetworkError),
            Either3::Second(()) => Err(Error::RadioStopped),
            Either3::Third(()) => {
                self.socket.abort();
                Ok(())
            }
        }
    }
}

impl embedded_io_async::ErrorType for OwnedTcpStream {
    type Error = Error;
}

impl embedded_io_async::Read for OwnedTcpStream {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize> {
        if !self.net.is_active() {
            return Err(Error::RadioStopped);
        }
        if buf.is_empty() {
            return Ok(0);
        }
        match select(self.socket.read(buf), self.net.wait_draining()).await {
            Either::First(Ok(n)) => Ok(n),
            Either::First(Err(_)) => Err(Error::NetworkError),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }
}

impl embedded_io_async::Write for OwnedTcpStream {
    async fn write(&mut self, buf: &[u8]) -> Result<usize> {
        if !self.net.is_active() {
            return Err(Error::RadioStopped);
        }
        if buf.is_empty() {
            return Ok(0);
        }
        match select(self.socket.write(buf), self.net.wait_draining()).await {
            Either::First(Ok(n)) => Ok(n),
            Either::First(Err(_)) => Err(Error::NetworkError),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }

    async fn flush(&mut self) -> Result<()> {
        if !self.net.is_active() {
            return Err(Error::RadioStopped);
        }
        match select(self.socket.flush(), self.net.wait_draining()).await {
            Either::First(Ok(())) => Ok(()),
            Either::First(Err(_)) => Err(Error::NetworkError),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }
}
