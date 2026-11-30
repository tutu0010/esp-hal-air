//! Lightweight captive portal DNS responder (`UDP/53`) for SoftAP provisioning flows.

use core::net::Ipv4Addr;

use alloc::boxed::Box;
use embassy_futures::select::select;
use embassy_net::Stack;
use embassy_time::{Duration, Timer};

use crate::{
    Error, Result,
    wifi::{Net, UdpBuffers},
};

const DNS_HEADER_LEN: usize = 12;
const DNS_MAX_PACKET_LEN: usize = 512;
const DNS_TYPE_A: u16 = 1;
const DNS_TYPE_ANY: u16 = 255;
const DNS_CLASS_IN: u16 = 1;
const DNS_CLASS_ANY: u16 = 255;
const DNS_A_ANSWER_LEN: usize = 16;

/// Configuration for [`CaptiveDnsServer`] and SoftAP integrated captive DNS.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CaptiveDnsConfig {
    /// UDP port to listen on (default: `53`).
    pub port: u16,
    /// Time-To-Live (seconds) advertised in synthesized `A` records (default: `60`).
    ///
    /// Keeping TTL short prevents clients from caching the captive portal IP after switching
    /// back to an upstream Wi-Fi network.
    pub ttl_secs: u32,
    /// Optional explicit IPv4 address returned for `A` queries (`None` uses the active interface IPv4).
    pub answer_ip: Option<Ipv4Addr>,
}

impl Default for CaptiveDnsConfig {
    fn default() -> Self {
        Self {
            port: 53,
            ttl_secs: 60,
            answer_ip: None,
        }
    }
}

impl CaptiveDnsConfig {
    /// Create a default [`CaptiveDnsConfig`] (`UDP/53`, `TTL = 60s`).
    pub const fn new() -> Self {
        Self {
            port: 53,
            ttl_secs: 60,
            answer_ip: None,
        }
    }

    /// Override the UDP port (default: `53`).
    pub const fn with_port(mut self, port: u16) -> Self {
        self.port = port;
        self
    }

    /// Override the DNS `A` record TTL in seconds (default: `60`).
    pub const fn with_ttl_secs(mut self, ttl_secs: u32) -> Self {
        self.ttl_secs = ttl_secs;
        self
    }

    /// Override the IPv4 address returned in DNS `A` answers (`None` uses the SoftAP IP).
    pub const fn with_answer_ip(mut self, ip: Ipv4Addr) -> Self {
        self.answer_ip = Some(ip);
        self
    }

    pub(crate) fn validate(&self) -> Result<()> {
        if self.port == 0 {
            return Err(Error::DnsFailed);
        }
        if let Some(ip) = self.answer_ip
            && (ip.is_unspecified() || ip.is_broadcast() || ip.is_multicast())
        {
            return Err(Error::DnsFailed);
        }
        Ok(())
    }
}

/// Captive portal DNS server that resolves all `A` queries to the device's SoftAP IPv4 address.
pub struct CaptiveDnsServer {
    config: CaptiveDnsConfig,
}

impl CaptiveDnsServer {
    /// Create a new [`CaptiveDnsServer`] with the given [`CaptiveDnsConfig`].
    pub fn new(config: CaptiveDnsConfig) -> Result<Self> {
        config.validate()?;
        Ok(Self { config })
    }

    /// Returns the active [`CaptiveDnsConfig`].
    pub const fn config(&self) -> CaptiveDnsConfig {
        self.config
    }

    /// Serve captive portal DNS responses on `net` until the Wi-Fi session stops/drains.
    ///
    /// Uses 1 UDP socket slot from [`Net`] while running and cancels cleanly with
    /// `Err(Error::RadioStopped)` when the session stops.
    pub async fn serve(&self, net: Net) -> Result<()> {
        let answer_ip = match self.config.answer_ip {
            Some(ip) => ip,
            None => net
                .ip_config()?
                .map(|cfg| cfg.address.address())
                .ok_or(Error::InvalidState)?,
        };

        let mut buffers = Box::new(UdpBuffers::<1024, 1024, 4, 4>::new());
        let udp = net.udp_bind(self.config.port, &mut buffers)?;
        let mut rx_buf = [0u8; DNS_MAX_PACKET_LEN];
        let mut tx_buf = [0u8; DNS_MAX_PACKET_LEN];

        loop {
            let (len, remote) = udp.recv_from(&mut rx_buf).await?;
            if remote.port() == 0 {
                continue;
            }
            if let Some(resp_len) =
                encode_dns_response(&rx_buf[..len], answer_ip, self.config.ttl_secs, &mut tx_buf)
            {
                // Ignore transient send failures (e.g. neighbor ARP resolution still pending).
                let _ = udp.send_to_v4(&tx_buf[..resp_len], remote).await;
            }
        }
    }
}

/// Internal runner used by `radio_supervisor` inside `run_ap_session` without holding an
/// external `WifiLease` so SoftAP teardown never blocks on internal services.
pub(crate) async fn run_captive_dns_on_stack(
    stack: Stack<'_>,
    ap_ip: Ipv4Addr,
    config: CaptiveDnsConfig,
) -> ! {
    let answer_ip = config.answer_ip.unwrap_or(ap_ip);
    let mut udp_bufs = Box::new(UdpBuffers::<1024, 1024, 4, 4>::new());
    let mut rx_buf = Box::new([0u8; DNS_MAX_PACKET_LEN]);
    let mut tx_buf = Box::new([0u8; DNS_MAX_PACKET_LEN]);

    loop {
        let mut socket = embassy_net::udp::UdpSocket::new(
            stack,
            &mut udp_bufs.rx_meta,
            &mut udp_bufs.rx_buf,
            &mut udp_bufs.tx_meta,
            &mut udp_bufs.tx_buf,
        );
        if let Err(err) = socket.bind(config.port) {
            log::warn!("captive DNS bind({}) failed: {:?}", config.port, err);
            Timer::after(Duration::from_millis(200)).await;
            continue;
        }

        loop {
            match socket.recv_from(&mut *rx_buf).await {
                Ok((len, meta)) => {
                    if meta.endpoint.port == 0 {
                        continue;
                    }
                    if let Some(resp_len) = encode_dns_response(
                        &rx_buf[..len],
                        answer_ip,
                        config.ttl_secs,
                        &mut *tx_buf,
                    ) {
                        // Bound send wait so a stalled peer never blocks the DNS loop.
                        let _ = select(
                            socket.send_to(&tx_buf[..resp_len], meta.endpoint),
                            Timer::after(Duration::from_millis(250)),
                        )
                        .await;
                    }
                }
                Err(err) => {
                    log::debug!("captive DNS recv_from error: {:?}", err);
                }
            }
        }
    }
}

/// Parse a raw RFC 1035 DNS query and encode a captive portal response into `out`.
///
/// - `A` (and `ANY`) IN queries receive a single `A` record pointing to `answer_ip` with `ttl_secs`.
/// - Other IN record types (such as `AAAA` or `HTTPS`) receive a valid `NOERROR` NODATA response
///   (`ANCOUNT = 0`) so dual-stack clients immediately fall back to IPv4 `A` records instead of
///   aborting with `NXDOMAIN`.
/// - Malformed packets or non-standard-query packets return `None`.
pub(crate) fn encode_dns_response(
    query: &[u8],
    answer_ip: Ipv4Addr,
    ttl_secs: u32,
    out: &mut [u8],
) -> Option<usize> {
    if query.len() < DNS_HEADER_LEN || out.len() < DNS_HEADER_LEN {
        return None;
    }

    let flags = u16::from_be_bytes([query[2], query[3]]);
    // Must be a query (QR == 0) with standard opcode (OPCODE == 0).
    if (flags & 0x8000) != 0 || (flags & 0x7800) != 0 {
        return None;
    }

    let qdcount = u16::from_be_bytes([query[4], query[5]]);
    if qdcount == 0 {
        return None;
    }

    // Walk the first QNAME safely according to RFC 1035 label bounds.
    let mut pos = DNS_HEADER_LEN;
    let mut name_bytes = 0usize;
    loop {
        let len = *query.get(pos)? as usize;
        if len == 0 {
            pos += 1;
            break;
        }
        if (len & 0xC0) != 0 || len > 63 {
            return None;
        }
        pos = pos.checked_add(1)?;
        query.get(pos..pos.checked_add(len)?)?;
        name_bytes = name_bytes.checked_add(len + 1)?;
        if name_bytes > 255 {
            return None;
        }
        pos += len;
    }

    let q_end = pos.checked_add(4)?;
    if q_end > query.len() {
        return None;
    }

    let qtype = u16::from_be_bytes([query[pos], query[pos + 1]]);
    let qclass = u16::from_be_bytes([query[pos + 2], query[pos + 3]]);

    let send_a_record = (qclass == DNS_CLASS_IN || qclass == DNS_CLASS_ANY)
        && (qtype == DNS_TYPE_A || qtype == DNS_TYPE_ANY);

    let total_len = if send_a_record {
        q_end.checked_add(DNS_A_ANSWER_LEN)?
    } else {
        q_end
    };
    if total_len > out.len() {
        return None;
    }

    // Header: echo ID, QR=1, OPCODE=0, AA=1, TC=0, echo RD, RA=0, RCODE=0.
    out[0] = query[0];
    out[1] = query[1];
    let rd = flags & 0x0100;
    let resp_flags = 0x8000 | 0x0400 | rd;
    out[2..4].copy_from_slice(&resp_flags.to_be_bytes());
    out[4..6].copy_from_slice(&1u16.to_be_bytes()); // QDCOUNT = 1
    out[6..8].copy_from_slice(&(if send_a_record { 1u16 } else { 0u16 }).to_be_bytes());
    out[8..10].copy_from_slice(&0u16.to_be_bytes()); // NSCOUNT = 0
    out[10..12].copy_from_slice(&0u16.to_be_bytes()); // ARCOUNT = 0

    // Copy original first Question verbatim.
    out[DNS_HEADER_LEN..q_end].copy_from_slice(&query[DNS_HEADER_LEN..q_end]);

    if send_a_record {
        // Answer RR: pointer to QNAME at offset 12 (0xC00C), TYPE A, CLASS IN, TTL, RDLENGTH=4, IP.
        let ans = &mut out[q_end..total_len];
        ans[0..2].copy_from_slice(&[0xC0, 0x0C]);
        ans[2..4].copy_from_slice(&DNS_TYPE_A.to_be_bytes());
        ans[4..6].copy_from_slice(&DNS_CLASS_IN.to_be_bytes());
        ans[6..10].copy_from_slice(&ttl_secs.to_be_bytes());
        ans[10..12].copy_from_slice(&4u16.to_be_bytes());
        ans[12..16].copy_from_slice(&answer_ip.octets());
    }

    Some(total_len)
}
