//! SoftAP configuration and session handle backed by `esp-radio` and `embassy-net`.

use alloc::string::String;
use core::{marker::PhantomData, net::Ipv4Addr};

use embassy_executor::Spawner;
use embassy_time::Duration;
use esp_radio::wifi::{AuthenticationMethod, ap::AccessPointConfig};

use crate::{
    Error, Result,
    overlay::{self, WIFI_SOCKETS},
    system::Radio,
    wifi::{CaptiveDnsConfig, Net, PowerSaveMode, StaticIpv4Config},
};

#[cfg(feature = "dhcp-server")]
use crate::wifi::DhcpServerConfig;

/// Security mode for SoftAP (`ApConfig`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum ApAuth {
    /// Open access point (no passphrase; `password` must be empty).
    #[default]
    Open,
    /// WPA2-Personal PSK (requires an 8..=64 byte passphrase).
    Wpa2Personal,
    /// WPA/WPA2-Personal mixed mode (requires an 8..=64 byte passphrase).
    WpaWpa2Personal,
}

impl ApAuth {
    pub(crate) fn into_esp(self) -> AuthenticationMethod {
        match self {
            Self::Open => AuthenticationMethod::None,
            Self::Wpa2Personal => AuthenticationMethod::Wpa2Personal,
            Self::WpaWpa2Personal => AuthenticationMethod::WpaWpa2Personal,
        }
    }
}

/// Configuration for starting an ESP32 Wi-Fi SoftAP via [`Radio::start_ap`] or [`Radio::with_ap`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ApConfig {
    /// Access point SSID (`1..=32` UTF-8 bytes).
    pub ssid: heapless::String<32>,
    /// Access point passphrase (empty for [`ApAuth::Open`], or `8..=64` bytes for WPA2).
    pub password: heapless::String<64>,
    /// Authentication mode (`Open` by default).
    pub auth: ApAuth,
    /// Hide the SSID from beacon frames (`false` by default).
    pub ssid_hidden: bool,
    /// 2.4 GHz Wi-Fi channel (`1..=13`, default `1`).
    pub channel: u8,
    /// Maximum simultaneous associated stations (`1..=10`, default `4`).
    pub max_connections: u8,
    /// Modem power-saving mode (default `PowerSaveMode::None`).
    pub power_save: PowerSaveMode,
    /// ISO 3166-1 alpha-2 regulatory country code (default: `*b"CN"`).
    pub country_code: [u8; 2],
    /// Static IPv4 address/subnet/gateway/DNS for the SoftAP interface (default `192.168.4.1/24`).
    pub ip_config: StaticIpv4Config,
    /// Integrated `edge-dhcp` DHCPv4 server configuration (`Some(default)` by default).
    #[cfg(feature = "dhcp-server")]
    pub dhcp_server: Option<DhcpServerConfig>,
    /// Optional captive portal DNS responder (`None` by default; `Some(default)` enables UDP/53).
    pub captive_dns: Option<CaptiveDnsConfig>,
    /// Grace period waiting for active [`WifiLease`](crate::wifi::WifiLease) handles to drop during stop.
    pub drain_timeout: Duration,
}

impl Default for ApConfig {
    fn default() -> Self {
        let mut ssid = heapless::String::new();
        let _ = ssid.push_str("esp-hal-air");
        let default_ip = Ipv4Addr::new(192, 168, 4, 1);
        let ip_config = StaticIpv4Config::from_cidr(embassy_net::Ipv4Cidr::new(default_ip, 24))
            .with_gateway(default_ip)
            .with_dns(default_ip);

        Self {
            ssid,
            password: heapless::String::new(),
            auth: ApAuth::Open,
            ssid_hidden: false,
            channel: 1,
            max_connections: 4,
            power_save: PowerSaveMode::None,
            country_code: *b"CN",
            ip_config,
            #[cfg(feature = "dhcp-server")]
            dhcp_server: Some(DhcpServerConfig::default()),
            captive_dns: None,
            drain_timeout: Duration::from_millis(250),
        }
    }
}

impl ApConfig {
    /// Create a SoftAP configuration with the given SSID (open by default, `192.168.4.1/24`,
    /// integrated DHCPv4 server enabled when `dhcp-server` feature is active).
    pub fn new(ssid: &str) -> Result<Self> {
        Self::default().with_ssid(ssid)
    }

    /// Create an open SoftAP configuration with `ssid`.
    pub fn open(ssid: &str) -> Result<Self> {
        Self::new(ssid)
    }

    /// Create a WPA2-Personal SoftAP configuration with `ssid` and `password` (`8..=64` bytes).
    pub fn wpa2(ssid: &str, password: &str) -> Result<Self> {
        if password.len() < 8 || password.len() > 64 {
            return Err(Error::InvalidCredentials);
        }
        Self::new(ssid)?.with_password(password)
    }

    /// Set the SoftAP SSID (`1..=32` bytes).
    pub fn with_ssid(mut self, ssid: &str) -> Result<Self> {
        if ssid.is_empty() || ssid.len() > 32 {
            return Err(Error::InvalidCredentials);
        }
        let mut s = heapless::String::new();
        s.push_str(ssid).map_err(|_| Error::InvalidCredentials)?;
        self.ssid = s;
        Ok(self)
    }

    /// Set the SoftAP passphrase (`""` sets [`ApAuth::Open`]; `8..=64` bytes sets WPA2-Personal
    /// if currently [`ApAuth::Open`]).
    pub fn with_password(mut self, password: &str) -> Result<Self> {
        if password.is_empty() {
            self.password.clear();
            self.auth = ApAuth::Open;
            return Ok(self);
        }
        if password.len() < 8 || password.len() > 64 {
            return Err(Error::InvalidCredentials);
        }
        let mut p = heapless::String::new();
        p.push_str(password)
            .map_err(|_| Error::InvalidCredentials)?;
        self.password = p;
        if self.auth == ApAuth::Open {
            self.auth = ApAuth::Wpa2Personal;
        }
        Ok(self)
    }

    /// Explicitly set the SoftAP authentication mode.
    pub const fn with_auth(mut self, auth: ApAuth) -> Self {
        self.auth = auth;
        self
    }

    /// Hide or show the SoftAP SSID in 802.11 beacons.
    pub const fn with_ssid_hidden(mut self, hidden: bool) -> Self {
        self.ssid_hidden = hidden;
        self
    }

    /// Set the 2.4 GHz channel (`1..=13`).
    pub const fn with_channel(mut self, channel: u8) -> Self {
        self.channel = channel;
        self
    }

    /// Set the maximum number of simultaneous associated stations (`1..=10`).
    pub const fn with_max_connections(mut self, max_connections: u8) -> Self {
        self.max_connections = max_connections;
        self
    }

    /// Set the static IPv4 configuration for the SoftAP interface.
    pub const fn with_ip_config(mut self, ip_config: StaticIpv4Config) -> Self {
        self.ip_config = ip_config;
        self
    }

    /// Set the modem power-saving mode.
    pub const fn with_power_save(mut self, power_save: PowerSaveMode) -> Self {
        self.power_save = power_save;
        self
    }

    /// Set the regulatory country code (default `*b"CN"`).
    pub const fn with_country_code(mut self, country_code: [u8; 2]) -> Self {
        self.country_code = country_code;
        self
    }

    /// Configure the integrated `edge-dhcp` DHCPv4 server (`None` disables it).
    #[cfg(feature = "dhcp-server")]
    pub fn with_dhcp_server(mut self, dhcp_server: Option<DhcpServerConfig>) -> Self {
        self.dhcp_server = dhcp_server;
        self
    }

    /// Disable the integrated SoftAP DHCPv4 server.
    #[cfg(feature = "dhcp-server")]
    pub fn without_dhcp_server(mut self) -> Self {
        self.dhcp_server = None;
        self
    }

    /// Configure the optional captive portal DNS responder (`UDP/53`).
    pub const fn with_captive_dns(mut self, captive_dns: Option<CaptiveDnsConfig>) -> Self {
        self.captive_dns = captive_dns;
        self
    }

    /// Set the drain timeout used during [`ApSession::stop`].
    pub const fn with_drain_timeout(mut self, drain_timeout: Duration) -> Self {
        self.drain_timeout = drain_timeout;
        self
    }

    pub(crate) fn extra_reserved_sockets(&self) -> usize {
        let mut extra = 0usize;
        #[cfg(feature = "dhcp-server")]
        if self.dhcp_server.is_some() {
            extra += 1;
        }
        if self.captive_dns.is_some() {
            extra += 1;
        }
        extra
    }

    pub(crate) fn validate(&self) -> Result<()> {
        if self.ssid.is_empty() || self.ssid.len() > 32 {
            return Err(Error::InvalidCredentials);
        }
        match self.auth {
            ApAuth::Open => {
                if !self.password.is_empty() {
                    return Err(Error::InvalidCredentials);
                }
            }
            ApAuth::Wpa2Personal | ApAuth::WpaWpa2Personal => {
                if self.password.len() < 8 || self.password.len() > 64 {
                    return Err(Error::InvalidCredentials);
                }
            }
        }
        if !(1..=13).contains(&self.channel) || !(1..=10).contains(&self.max_connections) {
            return Err(Error::SoftApFailed);
        }
        let ip = self.ip_config.address.address();
        let prefix_len = self.ip_config.address.prefix_len();
        if prefix_len == 0
            || prefix_len > 30
            || ip.is_unspecified()
            || ip.is_broadcast()
            || ip.is_multicast()
            || ip.is_loopback()
        {
            return Err(Error::SoftApFailed);
        }
        let mask = !0u32 << (32 - prefix_len);
        let ap_u = u32::from(ip);
        let net = ap_u & mask;
        let bcast = net | !mask;
        if ap_u <= net || ap_u >= bcast {
            return Err(Error::SoftApFailed);
        }

        #[cfg(feature = "dhcp-server")]
        if let Some(ref dhcp) = self.dhcp_server {
            dhcp.validate(ip, prefix_len)?;
        }

        if let Some(ref dns) = self.captive_dns {
            dns.validate()?;
        }

        let reserved = 1 + self.extra_reserved_sockets();
        if reserved > WIFI_SOCKETS {
            return Err(Error::SoftApFailed);
        }

        Ok(())
    }

    pub(crate) fn to_esp_ap_config(&self) -> AccessPointConfig {
        let mut cfg = AccessPointConfig::default()
            .with_ssid(self.ssid.as_str())
            .with_auth_method(self.auth.into_esp())
            .with_ssid_hidden(self.ssid_hidden)
            .with_channel(self.channel)
            .with_max_connections(self.max_connections as u16);

        if !self.password.is_empty() {
            cfg = cfg.with_password(String::from(self.password.as_str()));
        }
        cfg
    }
}

/// Active Wi-Fi SoftAP session owning the ESP32 radio mode.
///
/// Exposes the same epoch-checked [`Net`] handle as [`WifiSession`](crate::wifi::WifiSession),
/// so TCP listeners, UDP sockets, [`CaptiveDnsServer`](crate::wifi::CaptiveDnsServer), and
/// [`HttpServer`](crate::http_server::HttpServer) work identically in SoftAP mode.
///
/// Dropping `ApSession` synchronously without calling `.stop().await` triggers safe background
/// teardown via the persistent `radio_supervisor` task without undefined behavior.
pub struct ApSession {
    spawner: Spawner,
    epoch: u32,
    drain_timeout: Duration,
    ip: Ipv4Addr,
    ssid: heapless::String<32>,
    stopped: bool,
    scoped: bool,
    _not_send: PhantomData<*const ()>,
}

impl Drop for ApSession {
    fn drop(&mut self) {
        if !self.stopped {
            overlay::trigger_async_teardown(self.epoch);
            if !self.scoped {
                overlay::set_radio_token_active(false);
            }
        }
    }
}

impl ApSession {
    pub(crate) fn from_active(
        spawner: Spawner,
        epoch: u32,
        config: &ApConfig,
        scoped: bool,
    ) -> Self {
        Self {
            spawner,
            epoch,
            drain_timeout: config.drain_timeout,
            ip: config.ip_config.address.address(),
            ssid: config.ssid.clone(),
            stopped: false,
            scoped,
            _not_send: PhantomData,
        }
    }

    /// Returns a `Copy + 'static` [`Net`] handle bound to this SoftAP session epoch.
    pub fn net(&self) -> Net {
        Net::new(self.epoch)
    }

    /// Returns the monotonic epoch of this SoftAP session.
    pub const fn epoch(&self) -> u32 {
        self.epoch
    }

    /// Returns the configured SoftAP IPv4 address (e.g. `192.168.4.1`).
    pub const fn ip(&self) -> Ipv4Addr {
        self.ip
    }

    /// Returns the SoftAP SSID.
    pub fn ssid(&self) -> &str {
        self.ssid.as_str()
    }

    /// Returns the SoftAP interface's 6-byte Ethernet MAC address.
    pub fn mac_address(&self) -> Result<[u8; 6]> {
        let net = self.net();
        let lease = net.lease()?;
        Ok(lease.slot().mac_address)
    }

    /// Stop the SoftAP cleanly, reset Zone B, and return [`Radio`].
    pub async fn stop(mut self) -> Result<Radio> {
        self.stopped = true;
        let res = overlay::stop_active_mode(self.epoch, self.drain_timeout).await;
        if let Err(err) = res {
            if !self.scoped {
                overlay::set_radio_token_active(false);
            }
            return Err(err);
        }
        Ok(Radio::new_token(self.spawner, self.drain_timeout))
    }

    pub(crate) async fn stop_scoped(mut self) -> Result<()> {
        self.stopped = true;
        overlay::stop_active_mode(self.epoch, self.drain_timeout).await
    }
}
