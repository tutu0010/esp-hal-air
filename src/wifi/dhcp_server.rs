//! SoftAP DHCPv4 server backed by `edge-dhcp` and `edge-nal`.

use core::net::{Ipv4Addr, SocketAddr, SocketAddrV4};

use alloc::boxed::Box;
use edge_dhcp::{
    io::DEFAULT_SERVER_PORT,
    server::{Server, ServerOptions},
};
use edge_nal::{UdpReceive, UdpSend};
use embassy_futures::select::{Either, select};
use embassy_net::{IpAddress, Stack};
use embassy_time::{Duration, Timer};

use crate::{
    Error, Result,
    wifi::{Net, UdpBuffers},
};

const MAX_DHCP_LEASES: usize = 16;
const DHCP_BUF_LEN: usize = 1024;

/// Configuration for the SoftAP DHCPv4 server (`edge-dhcp`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DhcpServerConfig {
    /// First IPv4 address in the dynamic lease pool (`None` derives `.50` in `/24` or subnet start).
    pub range_start: Option<Ipv4Addr>,
    /// Last IPv4 address in the dynamic lease pool (`None` derives `.200` in `/24` or subnet end).
    pub range_end: Option<Ipv4Addr>,
    /// Lease duration advertised to clients in seconds (default: `7200` = 2 hours).
    pub lease_duration_secs: u32,
    /// Optional explicit default gateway (`None` advertises the SoftAP IPv4 address).
    pub gateway: Option<Ipv4Addr>,
    /// Whether to advertise DNS servers to DHCP clients (default: `true`).
    pub advertise_dns: bool,
    /// Up to 2 DNS servers advertised when `advertise_dns == true` (`[None, None]` defaults to `[SoftAP IP]`).
    pub dns_servers: [Option<Ipv4Addr>; 2],
    /// Optional RFC 8910 Captive Portal URI (DHCP Option 114, e.g. `"http://192.168.4.1/"`).
    ///
    /// `https://` URLs fail fast with [`Error::TlsNotSupported`].
    pub captive_url: Option<heapless::String<128>>,
}

impl Default for DhcpServerConfig {
    fn default() -> Self {
        Self::new()
    }
}

impl DhcpServerConfig {
    /// Create a default [`DhcpServerConfig`] (2-hour leases, gateway & DNS = SoftAP IP).
    pub const fn new() -> Self {
        Self {
            range_start: None,
            range_end: None,
            lease_duration_secs: 7200,
            gateway: None,
            advertise_dns: true,
            dns_servers: [None; 2],
            captive_url: None,
        }
    }

    /// Set an explicit inclusive IPv4 lease pool `[start, end]`.
    pub const fn with_range(mut self, start: Ipv4Addr, end: Ipv4Addr) -> Self {
        self.range_start = Some(start);
        self.range_end = Some(end);
        self
    }

    /// Set the DHCP lease duration in seconds (must be `> 0`).
    pub const fn with_lease_duration_secs(mut self, secs: u32) -> Self {
        self.lease_duration_secs = secs;
        self
    }

    /// Override the advertised default gateway (`Router` option 3).
    pub const fn with_gateway(mut self, gateway: Ipv4Addr) -> Self {
        self.gateway = Some(gateway);
        self
    }

    /// Advertise custom DNS server(s) (up to 2).
    pub fn with_dns_servers(mut self, servers: &[Ipv4Addr]) -> Self {
        self.advertise_dns = true;
        self.dns_servers = [None; 2];
        for (slot, addr) in self.dns_servers.iter_mut().zip(servers.iter().copied()) {
            *slot = Some(addr);
        }
        self
    }

    /// Disable advertising any DNS servers in DHCP replies.
    pub const fn without_dns(mut self) -> Self {
        self.advertise_dns = false;
        self.dns_servers = [None; 2];
        self
    }

    /// Set the RFC 8910 Captive Portal URI (DHCP Option 114, plain `http://` only in v1).
    ///
    /// Returns `Err(Error::TlsNotSupported)` immediately if `url` uses `https://`.
    pub fn with_captive_url(mut self, url: &str) -> Result<Self> {
        validate_captive_url(url)?;
        let mut s = heapless::String::new();
        s.push_str(url).map_err(|_| Error::DhcpFailed)?;
        self.captive_url = Some(s);
        Ok(self)
    }

    pub(crate) fn validate(&self, ap_ip: Ipv4Addr, prefix_len: u8) -> Result<(Ipv4Addr, Ipv4Addr)> {
        if self.lease_duration_secs == 0 {
            return Err(Error::DhcpFailed);
        }
        if let Some(ref url) = self.captive_url {
            validate_captive_url(url.as_str())?;
        }
        compute_dhcp_pool(ap_ip, prefix_len, self.range_start, self.range_end)
    }
}

fn validate_captive_url(url: &str) -> Result<()> {
    let trimmed = url.trim();
    let bytes = trimmed.as_bytes();
    if bytes
        .get(..6)
        .is_some_and(|prefix| prefix.eq_ignore_ascii_case(b"https:"))
    {
        return Err(Error::TlsNotSupported);
    }
    if bytes.len() <= 7
        || bytes.len() > 128
        || !bytes
            .get(..7)
            .is_some_and(|prefix| prefix.eq_ignore_ascii_case(b"http://"))
    {
        return Err(Error::DhcpFailed);
    }
    Ok(())
}

#[inline]
const fn subnet_mask_u32(prefix_len: u8) -> u32 {
    if prefix_len == 0 {
        0
    } else {
        !0u32 << (32 - prefix_len)
    }
}

pub(crate) fn compute_dhcp_pool(
    ap_ip: Ipv4Addr,
    prefix_len: u8,
    range_start: Option<Ipv4Addr>,
    range_end: Option<Ipv4Addr>,
) -> Result<(Ipv4Addr, Ipv4Addr)> {
    if prefix_len == 0 || prefix_len > 30 {
        return Err(Error::DhcpFailed);
    }
    let mask = subnet_mask_u32(prefix_len);
    let ap_u = u32::from(ap_ip);
    let net = ap_u & mask;
    let bcast = net | !mask;
    let first_host = net.saturating_add(1);
    let last_host = bcast.saturating_sub(1);
    if first_host > last_host {
        return Err(Error::DhcpFailed);
    }

    match (range_start, range_end) {
        (Some(start), Some(end)) => {
            let s = u32::from(start);
            let e = u32::from(end);
            if s > e || s < first_host || e > last_host || (s..=e).contains(&ap_u) {
                return Err(Error::DhcpFailed);
            }
            Ok((start, end))
        }
        (Some(_), None) | (None, Some(_)) => Err(Error::DhcpFailed),
        (None, None) => {
            // Prefer `<subnet>.50..=.200` when the subnet is `/24` or wider and doesn't overlap `ap_ip`.
            let oct = ap_ip.octets();
            let def_s = u32::from(Ipv4Addr::new(oct[0], oct[1], oct[2], 50));
            let def_e = u32::from(Ipv4Addr::new(oct[0], oct[1], oct[2], 200));
            if def_s >= first_host && def_e <= last_host && !(def_s..=def_e).contains(&ap_u) {
                return Ok((Ipv4Addr::from(def_s), Ipv4Addr::from(def_e)));
            }

            // Otherwise pick the largest contiguous host sub-range on either side of `ap_ip`.
            let below = (ap_u > first_host).then_some((first_host, ap_u - 1));
            let above = (ap_u < last_host).then_some((ap_u + 1, last_host));
            let chosen = match (below, above) {
                (Some((bs, be)), Some((as_, ae))) => {
                    if (ae - as_) >= (be - bs) {
                        (as_, ae)
                    } else {
                        (bs, be)
                    }
                }
                (Some(r), None) | (None, Some(r)) => r,
                (None, None) => return Err(Error::DhcpFailed),
            };
            let capped_end = chosen.0.saturating_add(150).min(chosen.1);
            Ok((Ipv4Addr::from(chosen.0), Ipv4Addr::from(capped_end)))
        }
    }
}

struct EmbassyUdpAdapter<'a> {
    socket: embassy_net::udp::UdpSocket<'a>,
}

impl embedded_io_async::ErrorType for EmbassyUdpAdapter<'_> {
    type Error = Error;
}

impl UdpReceive for EmbassyUdpAdapter<'_> {
    async fn receive(
        &mut self,
        buffer: &mut [u8],
    ) -> core::result::Result<(usize, SocketAddr), Self::Error> {
        loop {
            match self.socket.recv_from(buffer).await {
                Ok((len, meta)) => {
                    let IpAddress::Ipv4(ip) = meta.endpoint.addr;
                    return Ok((len, SocketAddr::V4(SocketAddrV4::new(ip, meta.endpoint.port))));
                }
                Err(embassy_net::udp::RecvError::Truncated) => {
                    // Drop oversized non-DHCP datagrams and keep serving.
                    continue;
                }
            }
        }
    }
}

impl UdpSend for EmbassyUdpAdapter<'_> {
    async fn send(
        &mut self,
        remote: SocketAddr,
        data: &[u8],
    ) -> core::result::Result<(), Self::Error> {
        let SocketAddr::V4(v4) = remote else {
            return Err(Error::NetworkError);
        };
        let endpoint = (IpAddress::Ipv4(*v4.ip()), v4.port());
        match select(
            self.socket.send_to(data, endpoint),
            Timer::after(Duration::from_millis(250)),
        )
        .await
        {
            Either::First(Ok(())) => Ok(()),
            Either::First(Err(_)) | Either::Second(()) => Err(Error::NetworkError),
        }
    }
}

/// Standalone SoftAP DHCPv4 server wrapping [`edge_dhcp::server::Server`].
///
/// Note that [`ApConfig`](crate::wifi::ApConfig) runs an integrated DHCPv4 server automatically
/// when `dhcp_server` is `Some(...)`; [`DhcpServer`] is also exposed directly for custom
/// topologies or standalone lease inspection.
pub struct DhcpServer {
    ap_ip: Ipv4Addr,
    prefix_len: u8,
    config: DhcpServerConfig,
    inner: Server<fn() -> u64, MAX_DHCP_LEASES>,
}

impl DhcpServer {
    /// Create a new [`DhcpServer`] serving `ap_ip/prefix_len` with `config`.
    pub fn new(ap_ip: Ipv4Addr, prefix_len: u8, config: DhcpServerConfig) -> Result<Self> {
        let (range_start, range_end) = config.validate(ap_ip, prefix_len)?;
        let mut inner = Server::<fn() -> u64, MAX_DHCP_LEASES>::new_with_et(ap_ip);
        inner.range_start = range_start;
        inner.range_end = range_end;
        Ok(Self {
            ap_ip,
            prefix_len,
            config,
            inner,
        })
    }

    /// Returns the inclusive IPv4 lease pool `(start, end)`.
    pub const fn range(&self) -> (Ipv4Addr, Ipv4Addr) {
        (self.inner.range_start, self.inner.range_end)
    }

    /// Returns the number of currently tracked leases.
    pub fn active_leases(&self) -> usize {
        self.inner.leases.len()
    }

    /// Run the DHCPv4 server on `net` (UDP port 67) until the Wi-Fi session stops/drains.
    ///
    /// Uses 1 UDP socket slot from [`Net`] and cancels cleanly with `Err(Error::RadioStopped)`
    /// when the parent session stops.
    pub async fn serve(&mut self, net: Net) -> Result<()> {
        let lease = net.lease()?;
        // SAFETY: `socket` and `buffers` are dropped before `lease` at the end of `serve`.
        let slot = unsafe { lease.slot_static() };
        slot.try_reserve_socket()?;
        struct SocketGuard<'a>(&'a crate::overlay::WifiSlot);
        impl Drop for SocketGuard<'_> {
            fn drop(&mut self) {
                self.0.release_socket();
            }
        }
        let _sock_guard = SocketGuard(slot);

        let stack = lease.stack();
        match select(self.run_loop(stack), net.wait_draining()).await {
            Either::First(never) => match never {},
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }

    async fn run_loop(&mut self, stack: Stack<'_>) -> ! {
        let gw_ip = self.config.gateway.unwrap_or(self.ap_ip);
        let gateways = [gw_ip];
        let mut dns_buf = [Ipv4Addr::UNSPECIFIED; 2];
        let dns_slice: &[Ipv4Addr] = if !self.config.advertise_dns {
            &[]
        } else {
            let mut count = 0usize;
            for ip in self.config.dns_servers.into_iter().flatten() {
                dns_buf[count] = ip;
                count += 1;
            }
            if count == 0 {
                dns_buf[0] = self.ap_ip;
                &dns_buf[..1]
            } else {
                &dns_buf[..count]
            }
        };

        let mut server_options = ServerOptions::new(self.ap_ip, None);
        server_options.gateways = &gateways;
        server_options.subnet = Some(Ipv4Addr::from(subnet_mask_u32(self.prefix_len)));
        server_options.dns = dns_slice;
        server_options.lease_duration_secs = self.config.lease_duration_secs;
        server_options.captive_url = self.config.captive_url.as_deref();

        let mut udp_bufs = Box::new(UdpBuffers::<1536, 1536, 4, 4>::new());
        let mut pkt_buf = Box::new([0u8; DHCP_BUF_LEN]);

        loop {
            let mut raw_sock = embassy_net::udp::UdpSocket::new(
                stack,
                &mut udp_bufs.rx_meta,
                &mut udp_bufs.rx_buf,
                &mut udp_bufs.tx_meta,
                &mut udp_bufs.tx_buf,
            );
            if let Err(err) = raw_sock.bind(DEFAULT_SERVER_PORT) {
                log::warn!("DHCP server bind(67) failed: {:?}", err);
                Timer::after(Duration::from_millis(200)).await;
                continue;
            }

            let mut adapter = EmbassyUdpAdapter { socket: raw_sock };
            if let Err(err) = edge_dhcp::io::server::run(
                &mut self.inner,
                &server_options,
                &mut adapter,
                &mut *pkt_buf,
            )
            .await
            {
                log::warn!("DHCP server loop error (restarting): {:?}", err);
                Timer::after(Duration::from_millis(50)).await;
            }
        }
    }
}

/// Internal SoftAP DHCPv4 server runner driven by `radio_supervisor` inside `run_ap_session`.
pub(crate) async fn run_dhcp_server_on_stack(
    stack: Stack<'_>,
    ap_ip: Ipv4Addr,
    prefix_len: u8,
    config: DhcpServerConfig,
) -> ! {
    match DhcpServer::new(ap_ip, prefix_len, config) {
        Ok(mut server) => server.run_loop(stack).await,
        Err(err) => {
            log::error!("Invalid SoftAP DHCP server config: {:?}", err);
            core::future::pending().await
        }
    }
}
