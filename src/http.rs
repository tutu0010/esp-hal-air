//! Bounded plain-TCP async HTTP/1.1 client wrapping [`reqwless`].
//!
//! TLS / `https://` is outside v1 scope and fails fast with [`Error::TlsNotSupported`] before
//! performing DNS resolution or opening a TCP socket.

use alloc::{boxed::Box, string::String, vec::Vec};
use core::{
    cell::{Cell, UnsafeCell},
    mem::ManuallyDrop,
    net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr},
};

use embassy_futures::select::{Either3, select3};
use embassy_net::{IpAddress, Stack, dns::DnsQueryType};
use embassy_time::{Duration, Timer};
use embedded_io_async::Read as _;
use reqwless::request::RequestBuilder as _;
pub use reqwless::request::Method as HttpMethod;

use crate::{
    Error, Result,
    overlay::WifiSlot,
    wifi::Net,
};

const MIN_TCP_TX_BUF: usize = 128;
const MIN_TCP_RX_BUF: usize = 256;
const MIN_HEADER_BUF: usize = 256;
const MAX_BUF_BYTES: usize = 16 * 1024;
const MAX_BODY_LIMIT: usize = 64 * 1024;
const HTTP_TX_COALESCE_BYTES: usize = 512;

/// Configuration for [`HttpClient`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HttpConfig {
    /// Overall request timeout (DNS + TCP connect + request write + response read).
    pub timeout: Duration,
    /// Optional TCP socket inactivity timeout.
    pub socket_timeout: Option<Duration>,
    /// Bounded TCP TX socket buffer size in bytes (`128..=16384`).
    pub tx_buf_size: usize,
    /// Bounded TCP RX socket buffer size in bytes (`256..=16384`).
    pub rx_buf_size: usize,
    /// Bounded HTTP response header scratch buffer size in bytes (`256..=16384`).
    pub header_buf_size: usize,
    /// Maximum allowed response body size in bytes (`0..=65536`).
    pub max_body_bytes: usize,
}

impl Default for HttpConfig {
    fn default() -> Self {
        Self {
            timeout: Duration::from_secs(15),
            socket_timeout: Some(Duration::from_secs(10)),
            tx_buf_size: 1024,
            rx_buf_size: 2920,
            header_buf_size: 2048,
            max_body_bytes: 8192,
        }
    }
}

impl HttpConfig {
    fn validate(&self) -> Result<()> {
        if self.tx_buf_size < MIN_TCP_TX_BUF
            || self.tx_buf_size > MAX_BUF_BYTES
            || self.rx_buf_size < MIN_TCP_RX_BUF
            || self.rx_buf_size > MAX_BUF_BYTES
            || self.header_buf_size < MIN_HEADER_BUF
            || self.header_buf_size > MAX_BUF_BYTES
            || self.max_body_bytes > MAX_BODY_LIMIT
        {
            return Err(Error::HttpError);
        }
        Ok(())
    }
}

/// Owned HTTP response returned by [`HttpClient`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HttpResponse {
    /// Numeric HTTP status code (e.g., `200`, `404`).
    pub status: u16,
    /// Parsed `Content-Type` category, if reported by `reqwless`.
    pub content_type: Option<String>,
    /// Server-declared `Content-Length`, if present.
    pub content_length: Option<usize>,
    /// Bounded response payload bytes.
    pub body: Vec<u8>,
}

impl HttpResponse {
    /// Returns `true` if `status` is in the `2xx` success range.
    pub const fn is_success(&self) -> bool {
        self.status >= 200 && self.status < 300
    }

    /// Interpret the response body as UTF-8 text.
    pub fn text(&self) -> Result<&str> {
        core::str::from_utf8(&self.body).map_err(|_| Error::HttpError)
    }
}

struct HttpScratch {
    /// Single contiguous slab partitioned into:
    /// `[tx_buf (tx_len) | rx_buf (rx_len) | header_buf (header_len) | http_tx_buf (HTTP_TX_COALESCE_BYTES)]`.
    slab: Box<[UnsafeCell<u8>]>,
    tx_len: usize,
    rx_len: usize,
    header_len: usize,
    in_use: Cell<bool>,
}

impl HttpScratch {
    fn new(config: HttpConfig) -> Self {
        let total = config.tx_buf_size
            + config.rx_buf_size
            + config.header_buf_size
            + HTTP_TX_COALESCE_BYTES;
        let mut slab = Vec::with_capacity(total);
        slab.resize_with(total, || UnsafeCell::new(0));
        Self {
            slab: slab.into_boxed_slice(),
            tx_len: config.tx_buf_size,
            rx_len: config.rx_buf_size,
            header_len: config.header_buf_size,
            in_use: Cell::new(false),
        }
    }

    /// # Safety
    /// Caller must hold `in_use == true` exclusively for the TCP socket lifetime.
    #[allow(clippy::mut_from_ref)]
    unsafe fn tcp_bufs_mut(&self) -> (&mut [u8], &mut [u8]) {
        let base = self.slab.as_ptr() as *mut u8;
        let tx = unsafe { core::slice::from_raw_parts_mut(base, self.tx_len) };
        let rx = unsafe { core::slice::from_raw_parts_mut(base.add(self.tx_len), self.rx_len) };
        (rx, tx)
    }

    /// # Safety
    /// Caller must hold `&mut HttpClient` exclusively; returns slices in `[tx_len + rx_len ..]`
    /// which are strictly disjoint from `tcp_bufs_mut()`.
    #[allow(clippy::mut_from_ref)]
    unsafe fn http_bufs_mut(&self) -> (&mut [u8], &mut [u8]) {
        let base = self.slab.as_ptr() as *mut u8;
        let http_off = self.tx_len + self.rx_len;
        let header = unsafe { core::slice::from_raw_parts_mut(base.add(http_off), self.header_len) };
        let http_tx = unsafe {
            core::slice::from_raw_parts_mut(
                base.add(http_off + self.header_len),
                HTTP_TX_COALESCE_BYTES,
            )
        };
        (header, http_tx)
    }
}

struct AirTcpConnect<'a> {
    stack: Stack<'a>,
    slot: &'a WifiSlot,
    scratch: &'a HttpScratch,
    socket_timeout: Option<Duration>,
}

struct AirTcpConnection<'a> {
    socket: ManuallyDrop<embassy_net::tcp::TcpSocket<'a>>,
    slot: &'a WifiSlot,
    in_use: &'a Cell<bool>,
}

impl Drop for AirTcpConnection<'_> {
    fn drop(&mut self) {
        self.socket.close();
        // SAFETY: `socket` is dropped once here before releasing `slot` and `in_use`.
        unsafe { ManuallyDrop::drop(&mut self.socket) };
        self.slot.release_socket();
        self.in_use.set(false);
    }
}

impl embedded_io_async::ErrorType for AirTcpConnection<'_> {
    type Error = embassy_net::tcp::Error;
}

impl embedded_io_async::Read for AirTcpConnection<'_> {
    async fn read(
        &mut self,
        buf: &mut [u8],
    ) -> core::result::Result<usize, Self::Error> {
        self.socket.read(buf).await
    }
}

impl embedded_io_async::Write for AirTcpConnection<'_> {
    async fn write(
        &mut self,
        buf: &[u8],
    ) -> core::result::Result<usize, Self::Error> {
        self.socket.write(buf).await
    }

    async fn flush(&mut self) -> core::result::Result<(), Self::Error> {
        self.socket.flush().await
    }
}

impl<'d> embedded_nal_async::TcpConnect for AirTcpConnect<'d> {
    type Error = embassy_net::tcp::Error;
    type Connection<'m>
        = AirTcpConnection<'m>
    where
        Self: 'm;

    async fn connect<'a>(
        &'a self,
        remote: SocketAddr,
    ) -> core::result::Result<Self::Connection<'a>, Self::Error> {
        let addr = match remote.ip() {
            IpAddr::V4(v4) => IpAddress::Ipv4(v4),
            IpAddr::V6(_) => return Err(embassy_net::tcp::Error::ConnectionReset),
        };
        if self.scratch.in_use.get() {
            return Err(embassy_net::tcp::Error::ConnectionReset);
        }
        if self.slot.try_reserve_socket().is_err() {
            return Err(embassy_net::tcp::Error::ConnectionReset);
        }
        self.scratch.in_use.set(true);

        // SAFETY: `in_use` guarantees exclusive access to the `rx_buf`/`tx_buf` slab regions
        // until `AirTcpConnection::drop` drops `TcpSocket` and clears `in_use`.
        let (rx_slice, tx_slice) = unsafe { self.scratch.tcp_bufs_mut() };

        let mut socket = embassy_net::tcp::TcpSocket::new(self.stack, rx_slice, tx_slice);
        socket.set_timeout(self.socket_timeout);
        let mut conn = AirTcpConnection {
            socket: ManuallyDrop::new(socket),
            slot: self.slot,
            in_use: &self.scratch.in_use,
        };

        conn.socket
            .connect((addr, remote.port()))
            .await
            .map_err(|_| embassy_net::tcp::Error::ConnectionReset)?;
        Ok(conn)
    }
}

struct AirDns<'a> {
    stack: Stack<'a>,
    slot: &'a WifiSlot,
}

impl embedded_nal_async::Dns for AirDns<'_> {
    type Error = embassy_net::dns::Error;

    async fn get_host_by_name(
        &self,
        host: &str,
        addr_type: embedded_nal_async::AddrType,
    ) -> core::result::Result<IpAddr, Self::Error> {
        use embedded_nal_async::AddrType;

        if matches!(addr_type, AddrType::IPv6)
            || host.is_empty()
            || host.parse::<Ipv6Addr>().is_ok()
        {
            return Err(embassy_net::dns::Error::Failed);
        }
        if let Ok(ip) = host.parse::<Ipv4Addr>() {
            return Ok(IpAddr::V4(ip));
        }
        if let Some(ip) = self.slot.dns_cache_get(host) {
            return Ok(IpAddr::V4(ip));
        }
        let addrs = self.stack.dns_query(host, DnsQueryType::A).await?;
        match addrs.first() {
            Some(IpAddress::Ipv4(ip)) => {
                self.slot.dns_cache_put(host, *ip);
                Ok(IpAddr::V4(*ip))
            }
            None => Err(embassy_net::dns::Error::Failed),
        }
    }

    async fn get_host_by_address(
        &self,
        _addr: IpAddr,
        _result: &mut [u8],
    ) -> core::result::Result<usize, Self::Error> {
        Err(embassy_net::dns::Error::Failed)
    }
}

fn validate_plain_http_url(url: &str) -> Result<&str> {
    let trimmed = url.trim();
    let bytes = trimmed.as_bytes();
    if bytes
        .get(..6)
        .is_some_and(|prefix| prefix.eq_ignore_ascii_case(b"https:"))
    {
        return Err(Error::TlsNotSupported);
    }
    if bytes.len() <= 7
        || !bytes
            .get(..7)
            .is_some_and(|prefix| prefix.eq_ignore_ascii_case(b"http://"))
    {
        return Err(Error::HttpError);
    }
    Ok(trimmed)
}

fn map_reqwless_error(err: reqwless::Error) -> Error {
    match err {
        reqwless::Error::Dns => Error::DnsFailed,
        reqwless::Error::Network(_) | reqwless::Error::ConnectionAborted => Error::NetworkError,
        _ => Error::HttpError,
    }
}

const INLINE_HEADERS_CAP: usize = 16;

#[allow(clippy::large_enum_variant)]
enum MergedHeaders<'a> {
    Inline(heapless::Vec<(&'a str, &'a str), INLINE_HEADERS_CAP>),
    Heap(Vec<(&'a str, &'a str)>),
}

impl<'a> MergedHeaders<'a> {
    fn as_slice(&self) -> &[(&'a str, &'a str)] {
        match self {
            Self::Inline(v) => v.as_slice(),
            Self::Heap(v) => v.as_slice(),
        }
    }
}

fn build_headers<'a>(
    user_headers: &[(&'a str, &'a str)],
    content_type: Option<&'a str>,
) -> MergedHeaders<'a> {
    let mut has_connection = false;
    let mut has_content_type = false;

    for &(k, _) in user_headers {
        if k.eq_ignore_ascii_case("connection") {
            has_connection = true;
        }
        if k.eq_ignore_ascii_case("content-type") {
            has_content_type = true;
        }
    }

    let extra = usize::from(content_type.is_some() && !has_content_type) + usize::from(!has_connection);
    let total = user_headers.len() + extra;

    if total <= INLINE_HEADERS_CAP {
        let mut out = heapless::Vec::new();
        for &h in user_headers {
            let _ = out.push(h);
        }
        if let Some(ct) = content_type
            && !has_content_type
        {
            let _ = out.push(("Content-Type", ct));
        }
        if !has_connection {
            let _ = out.push(("Connection", "close"));
        }
        MergedHeaders::Inline(out)
    } else {
        let mut out = Vec::with_capacity(total);
        out.extend_from_slice(user_headers);
        if let Some(ct) = content_type
            && !has_content_type
        {
            out.push(("Content-Type", ct));
        }
        if !has_connection {
            out.push(("Connection", "close"));
        }
        MergedHeaders::Heap(out)
    }
}

/// Bounded, plain-TCP async HTTP/1.1 client wrapping `reqwless` and bound to a [`Net`] handle.
///
/// Requests to `https://` URLs fail fast with [`Error::TlsNotSupported`].
pub struct HttpClient {
    net: Net,
    config: HttpConfig,
    scratch: HttpScratch,
}

impl HttpClient {
    /// Create a new bounded plain-TCP [`HttpClient`] with default [`HttpConfig`].
    pub fn new(net: Net) -> Self {
        let config = HttpConfig::default();
        Self {
            net,
            config,
            scratch: HttpScratch::new(config),
        }
    }

    /// Create a new [`HttpClient`] with explicit buffer and body bounds.
    pub fn with_config(net: Net, config: HttpConfig) -> Result<Self> {
        config.validate()?;
        Ok(Self {
            net,
            config,
            scratch: HttpScratch::new(config),
        })
    }

    /// Returns the configured bounds and timeouts.
    pub const fn config(&self) -> HttpConfig {
        self.config
    }

    /// Perform an HTTP `GET` request.
    pub async fn get(&mut self, url: &str) -> Result<HttpResponse> {
        self.request(HttpMethod::GET, url, &[], None, None).await
    }

    /// Perform an HTTP `GET` request with custom request headers.
    pub async fn get_with_headers(
        &mut self,
        url: &str,
        headers: &[(&str, &str)],
    ) -> Result<HttpResponse> {
        self.request(HttpMethod::GET, url, headers, None, None).await
    }

    /// Perform an HTTP `POST` request with an optional `Content-Type` header and body slice.
    pub async fn post(
        &mut self,
        url: &str,
        content_type: Option<&str>,
        body: &[u8],
    ) -> Result<HttpResponse> {
        self.request(HttpMethod::POST, url, &[], content_type, Some(body))
            .await
    }

    /// Perform an HTTP `PUT` request with an optional `Content-Type` header and body slice.
    pub async fn put(
        &mut self,
        url: &str,
        content_type: Option<&str>,
        body: &[u8],
    ) -> Result<HttpResponse> {
        self.request(HttpMethod::PUT, url, &[], content_type, Some(body))
            .await
    }

    /// Perform an HTTP `DELETE` request.
    pub async fn delete(&mut self, url: &str) -> Result<HttpResponse> {
        self.request(HttpMethod::DELETE, url, &[], None, None).await
    }

    /// Perform a general plain-TCP HTTP request returning a bounded [`HttpResponse`].
    pub async fn request(
        &mut self,
        method: HttpMethod,
        url: &str,
        headers: &[(&str, &str)],
        content_type: Option<&str>,
        body: Option<&[u8]>,
    ) -> Result<HttpResponse> {
        let url = validate_plain_http_url(url)?;
        let merged_headers = build_headers(headers, content_type);

        let lease = self.net.lease()?;
        let stack = lease.stack();
        let slot = lease.slot();

        let tcp = AirTcpConnect {
            stack,
            slot,
            scratch: &self.scratch,
            socket_timeout: self.config.socket_timeout,
        };
        let dns = AirDns { stack, slot };
        let max_body = self.config.max_body_bytes;
        // SAFETY: `&mut self` guarantees exclusive access to the `header_buf`/`http_tx_buf`
        // regions of the slab, which are strictly disjoint from `tcp_bufs_mut()`.
        let (header_buf, http_tx_buf) = unsafe { self.scratch.http_bufs_mut() };

        let fut = async {
            let mut client = reqwless::client::HttpClient::new(&tcp, &dns);
            let req = client
                .request(method, url)
                .await
                .map_err(map_reqwless_error)?
                .headers(merged_headers.as_slice())
                .into_buffered(http_tx_buf);

            let (status, content_type, content_length, out_body) = if let Some(payload) = body {
                let mut req = req.body(payload);
                let resp = req.send(header_buf).await.map_err(map_reqwless_error)?;
                read_bounded_response(resp, method, max_body).await?
            } else {
                let mut req = req;
                let resp = req.send(header_buf).await.map_err(map_reqwless_error)?;
                read_bounded_response(resp, method, max_body).await?
            };

            Ok(HttpResponse {
                status,
                content_type,
                content_length,
                body: out_body,
            })
        };

        match select3(fut, self.net.wait_draining(), Timer::after(self.config.timeout)).await {
            Either3::First(res) => res,
            Either3::Second(()) => Err(Error::RadioStopped),
            Either3::Third(()) => Err(Error::HttpError),
        }
    }

    /// Perform a plain-TCP HTTP request writing the response body directly into `out_body`
    /// with zero heap allocation for the response body.
    ///
    /// Returns `(status_code, bytes_written)`. Fails with [`Error::HttpError`] if the response
    /// body exceeds `out_body.len()`.
    pub async fn request_into(
        &mut self,
        method: HttpMethod,
        url: &str,
        headers: &[(&str, &str)],
        content_type: Option<&str>,
        body: Option<&[u8]>,
        out_body: &mut [u8],
    ) -> Result<(u16, usize)> {
        let url = validate_plain_http_url(url)?;
        let merged_headers = build_headers(headers, content_type);

        let lease = self.net.lease()?;
        let stack = lease.stack();
        let slot = lease.slot();

        let tcp = AirTcpConnect {
            stack,
            slot,
            scratch: &self.scratch,
            socket_timeout: self.config.socket_timeout,
        };
        let dns = AirDns { stack, slot };
        // SAFETY: `&mut self` guarantees exclusive access to the `header_buf`/`http_tx_buf`
        // regions of the slab, which are strictly disjoint from `tcp_bufs_mut()`.
        let (header_buf, http_tx_buf) = unsafe { self.scratch.http_bufs_mut() };

        let fut = async {
            let mut client = reqwless::client::HttpClient::new(&tcp, &dns);
            let req = client
                .request(method, url)
                .await
                .map_err(map_reqwless_error)?
                .headers(merged_headers.as_slice())
                .into_buffered(http_tx_buf);

            if let Some(payload) = body {
                let mut req = req.body(payload);
                let resp = req.send(header_buf).await.map_err(map_reqwless_error)?;
                read_response_into(resp, method, out_body).await
            } else {
                let mut req = req;
                let resp = req.send(header_buf).await.map_err(map_reqwless_error)?;
                read_response_into(resp, method, out_body).await
            }
        };

        match select3(fut, self.net.wait_draining(), Timer::after(self.config.timeout)).await {
            Either3::First(res) => res,
            Either3::Second(()) => Err(Error::RadioStopped),
            Either3::Third(()) => Err(Error::HttpError),
        }
    }
}

async fn read_bounded_response<'resp, 'buf, C: embedded_io_async::Read>(
    resp: reqwless::response::Response<'resp, 'buf, C>,
    method: HttpMethod,
    max_body: usize,
) -> Result<(u16, Option<String>, Option<usize>, Vec<u8>)> {
    let status = resp.status.0;
    let content_type = resp
        .content_type
        .as_ref()
        .map(|ct| String::from(ct.as_str()));
    let content_length = resp.content_length;
    let has_body = method != HttpMethod::HEAD;

    if has_body
        && let Some(len) = content_length
        && len > max_body
    {
        return Err(Error::HttpError);
    }

    let initial_cap = if has_body {
        content_length.unwrap_or(0).min(max_body)
    } else {
        0
    };
    let mut out = Vec::with_capacity(initial_cap);
    let mut reader = resp.body().reader();
    let mut chunk = [0u8; 256];

    loop {
        let n = reader.read(&mut chunk).await.map_err(map_reqwless_error)?;
        if n == 0 {
            break;
        }
        if out.len().saturating_add(n) > max_body {
            return Err(Error::HttpError);
        }
        out.extend_from_slice(&chunk[..n]);
    }

    Ok((status, content_type, content_length, out))
}

async fn read_response_into<'resp, 'buf, C: embedded_io_async::Read>(
    resp: reqwless::response::Response<'resp, 'buf, C>,
    method: HttpMethod,
    out_body: &mut [u8],
) -> Result<(u16, usize)> {
    let status = resp.status.0;
    if method != HttpMethod::HEAD
        && let Some(len) = resp.content_length
        && len > out_body.len()
    {
        return Err(Error::HttpError);
    }

    let mut written = 0usize;
    let mut reader = resp.body().reader();
    let mut chunk = [0u8; 256];

    loop {
        let n = reader.read(&mut chunk).await.map_err(map_reqwless_error)?;
        if n == 0 {
            break;
        }
        if written.saturating_add(n) > out_body.len() {
            return Err(Error::HttpError);
        }
        out_body[written..written + n].copy_from_slice(&chunk[..n]);
        written += n;
    }

    Ok((status, written))
}
