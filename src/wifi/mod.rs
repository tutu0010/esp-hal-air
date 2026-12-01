//! Arduino-simple async Wi-Fi module backed by `esp-radio`, `embassy-net`, and the
//! Quarantined Overlay & Epoch-Lease architecture.

use alloc::{string::String, vec::Vec};
use core::{
    marker::PhantomData,
    net::Ipv4Addr,
    sync::atomic::Ordering,
};

use embassy_executor::Spawner;
use embassy_futures::select::{Either, Either3, select, select3};
use embassy_time::{Duration, Timer};
use esp_radio::wifi::{
    AuthenticationMethod, Config as EspWifiConfig, ap::AccessPointInfo, scan::ScanConfig,
    sta::StationConfig,
};

use crate::{
    Error, Result,
    overlay::{self, RadioMode},
    system::Radio,
};

pub mod ap;
pub mod captive_dns;
#[cfg(feature = "dhcp-server")]
pub mod dhcp_server;
pub mod net;

pub use crate::overlay::{WIFI_SOCKETS, WifiLease};
pub use ap::{ApAuth, ApConfig, ApSession};
pub use captive_dns::{CaptiveDnsConfig, CaptiveDnsServer};
#[cfg(feature = "dhcp-server")]
pub use dhcp_server::{DhcpServer, DhcpServerConfig};
pub use net::{
    RemoteEndpoint, TcpListener, TcpReader, TcpStream, TcpWriter, UdpBuffers, UdpPacketMetadata,
    UdpSocket,
};

/// Wi-Fi modem power-saving mode.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum PowerSaveMode {
    /// Disable modem power saving for lowest latency and highest reliability.
    #[default]
    None,
    /// Minimum modem sleep (wake every DTIM interval).
    Minimum,
    /// Maximum modem sleep (wake every listen interval).
    Maximum,
}

impl PowerSaveMode {
    pub(crate) fn into_esp(self) -> esp_radio::wifi::PowerSaveMode {
        match self {
            Self::None => esp_radio::wifi::PowerSaveMode::None,
            Self::Minimum => esp_radio::wifi::PowerSaveMode::Minimum,
            Self::Maximum => esp_radio::wifi::PowerSaveMode::Maximum,
        }
    }
}

/// Static IPv4 interface configuration (address/prefix, optional gateway, and up to 3 DNS servers).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StaticIpv4Config {
    /// Interface IPv4 CIDR address and subnet prefix length (0..=32).
    pub address: embassy_net::Ipv4Cidr,
    /// Optional default IPv4 gateway.
    pub gateway: Option<Ipv4Addr>,
    /// Up to 3 DNS server IPv4 addresses.
    pub dns_servers: [Option<Ipv4Addr>; 3],
}

impl StaticIpv4Config {
    /// Construct a static IPv4 configuration from an address and subnet prefix length (`0..=32`).
    pub fn new(address: Ipv4Addr, prefix_len: u8) -> Result<Self> {
        if prefix_len > 32 {
            return Err(Error::InvalidState);
        }
        Ok(Self {
            address: embassy_net::Ipv4Cidr::new(address, prefix_len),
            gateway: None,
            dns_servers: [None; 3],
        })
    }

    /// Construct a static IPv4 configuration directly from an [`embassy_net::Ipv4Cidr`].
    pub const fn from_cidr(address: embassy_net::Ipv4Cidr) -> Self {
        Self {
            address,
            gateway: None,
            dns_servers: [None; 3],
        }
    }

    /// Set the default IPv4 gateway.
    pub const fn with_gateway(mut self, gateway: Ipv4Addr) -> Self {
        self.gateway = Some(gateway);
        self
    }

    /// Append a DNS server address (up to 3 servers; extra calls are ignored).
    pub const fn with_dns(mut self, dns: Ipv4Addr) -> Self {
        let mut i = 0;
        while i < self.dns_servers.len() {
            if self.dns_servers[i].is_none() {
                self.dns_servers[i] = Some(dns);
                break;
            }
            i += 1;
        }
        self
    }

    /// Set up to 3 DNS server addresses.
    pub fn with_dns_servers(mut self, servers: &[Ipv4Addr]) -> Self {
        self.dns_servers = [None; 3];
        for (slot, addr) in self.dns_servers.iter_mut().zip(servers.iter().copied()) {
            *slot = Some(addr);
        }
        self
    }

    pub(crate) fn into_embassy(self) -> embassy_net::StaticConfigV4 {
        let mut dns_servers = heapless::Vec::new();
        for addr in self.dns_servers.into_iter().flatten() {
            let _ = dns_servers.push(addr);
        }
        embassy_net::StaticConfigV4 {
            address: self.address,
            gateway: self.gateway,
            dns_servers,
        }
    }
}

/// IPv4 addressing mode for a Wi-Fi session.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum IpConfig {
    /// Obtain IPv4 address, gateway, and DNS servers automatically via DHCPv4.
    #[default]
    Dhcp,
    /// Use a static IPv4 configuration.
    Static(StaticIpv4Config),
}

impl IpConfig {
    pub(crate) fn into_embassy_config(self) -> embassy_net::Config {
        match self {
            Self::Dhcp => embassy_net::Config::dhcpv4(Default::default()),
            Self::Static(cfg) => embassy_net::Config::ipv4_static(cfg.into_embassy()),
        }
    }

    pub(crate) fn into_embassy_v4(self) -> embassy_net::ConfigV4 {
        match self {
            Self::Dhcp => embassy_net::ConfigV4::Dhcp(Default::default()),
            Self::Static(cfg) => embassy_net::ConfigV4::Static(cfg.into_embassy()),
        }
    }
}

/// Configuration for starting a Wi-Fi session.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WifiConfig {
    /// Automatically attempt reconnection if STA drops (default: `true`).
    pub auto_reconnect: bool,
    /// Modem power-saving mode.
    pub power_save: PowerSaveMode,
    /// ISO 3166-1 alpha-2 regulatory country code (default: `*b"CN"`).
    pub country_code: [u8; 2],
    /// IPv4 addressing mode (DHCPv4 by default, or static IPv4).
    pub ip_config: IpConfig,
    /// Timeout when associating with an access point in [`WifiSession::connect`].
    pub connect_timeout: Duration,
    /// Timeout waiting for a DHCPv4 lease in [`WifiSession::connect`].
    pub dhcp_timeout: Duration,
    /// Grace period waiting for active [`WifiLease`] handles to drop during [`WifiSession::stop`].
    pub drain_timeout: Duration,
}

impl Default for WifiConfig {
    fn default() -> Self {
        Self {
            auto_reconnect: true,
            power_save: PowerSaveMode::None,
            country_code: *b"CN",
            ip_config: IpConfig::Dhcp,
            connect_timeout: Duration::from_secs(15),
            dhcp_timeout: Duration::from_secs(15),
            drain_timeout: Duration::from_millis(250),
        }
    }
}

/// Epoch-tagged, `Copy + 'static` handle to the active Wi-Fi network stack.
///
/// Contains **no raw pointers**. Every access acquires an epoch-checked [`WifiLease`] whose
/// lifetime bounds any borrowed `embassy_net::Stack` or socket, making stale access across
/// Wi-Fi <-> BLE switches impossible.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Net {
    epoch: u32,
}

impl Net {
    pub(crate) const fn new(epoch: u32) -> Self {
        Self { epoch }
    }

    /// Returns the monotonic radio session epoch bound to this handle.
    pub const fn epoch(self) -> u32 {
        self.epoch
    }

    /// Returns `true` if this handle's Wi-Fi epoch is still active (not draining or stopped).
    pub fn is_active(self) -> bool {
        overlay::is_epoch_active_in(self.epoch, RadioMode::Wifi)
    }

    /// Acquire a [`WifiLease`] pinning `RadioOverlay::wifi` in memory.
    ///
    /// Returns `Err(Error::RadioStopped)` if Wi-Fi has stopped, switched modes, or is draining,
    /// or `Err(Error::InvalidState)` if called from Core 1.
    pub fn lease(&self) -> Result<WifiLease<'_>> {
        overlay::acquire_wifi_lease(self.epoch)
    }

    /// Resolves as soon as this Wi-Fi epoch enters draining or stops.
    pub async fn wait_draining(&self) {
        overlay::wait_epoch_draining(self.epoch, RadioMode::Wifi).await;
    }

    /// Returns `true` if the Wi-Fi link is currently up.
    pub fn is_link_up(&self) -> Result<bool> {
        let lease = self.lease()?;
        Ok(lease.stack().is_link_up())
    }

    /// Returns `true` if the IPv4 stack has a valid IP configuration (DHCP or static).
    pub fn is_config_up(&self) -> Result<bool> {
        let lease = self.lease()?;
        Ok(lease.stack().is_config_up())
    }

    /// Returns the current IPv4 configuration, if assigned.
    pub fn ip_config(&self) -> Result<Option<embassy_net::StaticConfigV4>> {
        let lease = self.lease()?;
        Ok(lease.stack().config_v4())
    }

    /// Wait until the Wi-Fi link is up, cancelling cleanly with `Err(Error::RadioStopped)` on stop.
    pub async fn wait_link_up(&self) -> Result<()> {
        let lease = self.lease()?;
        match select(lease.stack().wait_link_up(), self.wait_draining()).await {
            Either::First(()) => Ok(()),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }

    /// Wait until an IPv4 configuration is available, cancelling cleanly on stop.
    pub async fn wait_config_up(&self) -> Result<()> {
        let lease = self.lease()?;
        match select(lease.stack().wait_config_up(), self.wait_draining()).await {
            Either::First(()) => Ok(()),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }
}

/// Active Wi-Fi session owning the ESP32 Wi-Fi radio mode.
///
/// Call [`WifiSession::stop`] to cleanly drain handles, tear down Wi-Fi, snapshot PHY calibration,
/// reset the Zone B radio heap, and reclaim [`Radio`] to switch to BLE.
///
/// Dropping `WifiSession` synchronously without calling `.stop().await` triggers safe background
/// teardown via the persistent `radio_supervisor` task without undefined behavior.
pub struct WifiSession {
    spawner: Spawner,
    epoch: u32,
    drain_timeout: Duration,
    stopped: bool,
    scoped: bool,
    _not_send: PhantomData<*const ()>,
}

impl Drop for WifiSession {
    fn drop(&mut self) {
        if !self.stopped {
            overlay::trigger_async_teardown(self.epoch);
            if !self.scoped {
                overlay::set_radio_token_active(false);
            }
        }
    }
}

impl WifiSession {
    pub(crate) fn from_active(
        spawner: Spawner,
        epoch: u32,
        drain_timeout: Duration,
        scoped: bool,
    ) -> Self {
        Self {
            spawner,
            epoch,
            drain_timeout,
            stopped: false,
            scoped,
            _not_send: PhantomData,
        }
    }

    /// Returns a `Copy + 'static` [`Net`] handle for this Wi-Fi session.
    pub fn net(&self) -> Net {
        Net::new(self.epoch)
    }

    /// Returns the monotonic epoch of this Wi-Fi session.
    pub fn epoch(&self) -> u32 {
        self.epoch
    }

    /// Update the IPv4 addressing mode (DHCPv4 or static IPv4) on the active Wi-Fi stack.
    pub fn set_ip_config(&mut self, ip_config: IpConfig) -> Result<()> {
        self.net().set_ip_config(ip_config)
    }

    /// Returns the currently configured IPv4 addressing mode (DHCPv4 or static IPv4).
    pub fn ip_config_mode(&self) -> Result<IpConfig> {
        self.net().ip_config_mode()
    }

    /// Dynamically update the Wi-Fi modem power-saving mode at runtime.
    pub async fn set_power_save(&mut self, mode: PowerSaveMode) -> Result<()> {
        let net = self.net();
        let lease = net.lease()?;
        let ctrl_mutex = lease.slot().controller.as_ref().ok_or(Error::RadioStopped)?;
        let mut controller = match select(ctrl_mutex.lock(), net.wait_draining()).await {
            Either::First(guard) => guard,
            Either::Second(()) => return Err(Error::RadioStopped),
        };
        controller
            .set_power_saving(mode.into_esp())
            .map_err(|err| {
                log::warn!("failed to set Wi-Fi power saving mode: {:?}", err);
                Error::WifiConnectFailed
            })
    }

    /// Scan nearby 2.4 GHz Wi-Fi access points, returning up to `max_aps` entries.
    pub async fn scan(&mut self, max_aps: usize) -> Result<Vec<AccessPointInfo>> {
        let net = self.net();
        let lease = net.lease()?;
        let ctrl_mutex = lease.slot().controller.as_ref().ok_or(Error::RadioStopped)?;
        let mut controller = match select(ctrl_mutex.lock(), net.wait_draining()).await {
            Either::First(guard) => guard,
            Either::Second(()) => return Err(Error::RadioStopped),
        };
        let scan_cfg = ScanConfig::default().with_max(max_aps);
        match select3(
            controller.scan_async(&scan_cfg),
            net.wait_draining(),
            Timer::after(Duration::from_secs(10)),
        )
        .await
        {
            Either3::First(Ok(aps)) => Ok(aps),
            Either3::First(Err(err)) => {
                log::warn!("wifi scan_async failed: {:?}", err);
                Err(Error::WifiConnectFailed)
            }
            Either3::Second(()) => Err(Error::RadioStopped),
            Either3::Third(()) => Err(Error::WifiConnectFailed),
        }
    }

    /// Connect to a Wi-Fi access point (STA mode) and wait for a DHCP IPv4 lease.
    pub async fn connect(&mut self, ssid: &str, password: &str) -> Result<()> {
        if ssid.is_empty() || ssid.len() > 32 || password.len() > 64 {
            return Err(Error::InvalidCredentials);
        }

        let net = self.net();
        let lease = net.lease()?;
        let slot = lease.slot();
        slot.want_connected.store(false, Ordering::Release);
        slot.dns_cache_clear();
        let ctrl_mutex = slot.controller.as_ref().ok_or(Error::RadioStopped)?;

        let mut controller = match select(ctrl_mutex.lock(), net.wait_draining()).await {
            Either::First(guard) => guard,
            Either::Second(()) => return Err(Error::RadioStopped),
        };

        if controller.is_connected() {
            match select(controller.disconnect_async(), net.wait_draining()).await {
                Either::First(_) => {}
                Either::Second(()) => return Err(Error::RadioStopped),
            }
        }

        let ip_config = slot.ip_config();
        slot.dns_cache_clear();
        // Reset DHCPv4 lease before connecting (or re-apply static IPv4) so `wait_config_up()`
        // cannot observe stale DHCP state.
        lease.stack().set_config_v4(ip_config.into_embassy_v4());

        let auth = if password.is_empty() {
            AuthenticationMethod::None
        } else {
            AuthenticationMethod::Wpa2Personal
        };

        let sta_cfg = StationConfig::default()
            .with_ssid(ssid)
            .with_password(String::from(password))
            .with_auth_method(auth);

        controller
            .set_config(&EspWifiConfig::Station(sta_cfg))
            .map_err(|err| {
                log::warn!("wifi set_config failed: {:?}", err);
                Error::WifiConnectFailed
            })?;

        let connect_deadline = embassy_time::Instant::now() + slot.config.connect_timeout;
        const RETRY_DELAYS_MS: [u64; 3] = [150, 350, 700];
        let mut transient_retries = 0usize;
        loop {
            match select3(
                controller.connect_async(),
                net.wait_draining(),
                Timer::at(connect_deadline),
            )
            .await
            {
                Either3::First(Ok(_info)) => break,
                Either3::First(Err(err)) => {
                    let is_disconnected =
                        matches!(err, esp_radio::wifi::WifiError::Disconnected(_));
                    let remaining =
                        connect_deadline.saturating_duration_since(embassy_time::Instant::now());
                    if is_disconnected && transient_retries < RETRY_DELAYS_MS.len() {
                        let delay_ms = RETRY_DELAYS_MS[transient_retries];
                        if remaining > Duration::from_millis(delay_ms + 500) {
                            transient_retries += 1;
                            log::warn!(
                                "wifi connect_async transient disconnect (retry {}/{} after {} ms): {:?}",
                                transient_retries,
                                RETRY_DELAYS_MS.len(),
                                delay_ms,
                                err
                            );
                            match select3(
                                Timer::after(Duration::from_millis(delay_ms)),
                                net.wait_draining(),
                                Timer::at(connect_deadline),
                            )
                            .await
                            {
                                Either3::First(()) => continue,
                                Either3::Second(()) => return Err(Error::RadioStopped),
                                Either3::Third(()) => {
                                    return Err(Error::WifiConnectFailed);
                                }
                            }
                        }
                    }
                    log::warn!("wifi connect_async failed: {:?}", err);
                    return Err(Error::WifiConnectFailed);
                }
                Either3::Second(()) => return Err(Error::RadioStopped),
                Either3::Third(()) => {
                    log::warn!("wifi connect timed out after {:?}", slot.config.connect_timeout);
                    if controller.is_connected() {
                        let _ = select3(
                            controller.disconnect_async(),
                            net.wait_draining(),
                            Timer::after(Duration::from_secs(2)),
                        )
                        .await;
                    }
                    return Err(Error::WifiConnectFailed);
                }
            }
        }

        drop(controller);

        match ip_config {
            IpConfig::Dhcp => {
                match select3(
                    lease.stack().wait_config_up(),
                    net.wait_draining(),
                    Timer::after(slot.config.dhcp_timeout),
                )
                .await
                {
                    Either3::First(()) => {
                        slot.want_connected.store(true, Ordering::Release);
                        slot.reconnect_waker.wake();
                        Ok(())
                    }
                    Either3::Second(()) => Err(Error::RadioStopped),
                    Either3::Third(()) => {
                        // Clean up the 802.11 association so failed DHCP doesn't leave STA connected.
                        if let Either::First(mut controller) =
                            select(ctrl_mutex.lock(), net.wait_draining()).await
                        {
                            if controller.is_connected() {
                                let _ = select3(
                                    controller.disconnect_async(),
                                    net.wait_draining(),
                                    Timer::after(Duration::from_secs(2)),
                                )
                                .await;
                            }
                        } else {
                            return Err(Error::RadioStopped);
                        }
                        Err(Error::DhcpFailed)
                    }
                }
            }
            IpConfig::Static(_) => {
                let wait_ready = async {
                    lease.stack().wait_link_up().await;
                    lease.stack().wait_config_up().await;
                };
                match select3(
                    wait_ready,
                    net.wait_draining(),
                    Timer::after(slot.config.connect_timeout),
                )
                .await
                {
                    Either3::First(()) => {
                        slot.want_connected.store(true, Ordering::Release);
                        slot.reconnect_waker.wake();
                        Ok(())
                    }
                    Either3::Second(()) => Err(Error::RadioStopped),
                    Either3::Third(()) => {
                        if let Either::First(mut controller) =
                            select(ctrl_mutex.lock(), net.wait_draining()).await
                        {
                            if controller.is_connected() {
                                let _ = select3(
                                    controller.disconnect_async(),
                                    net.wait_draining(),
                                    Timer::after(Duration::from_secs(2)),
                                )
                                .await;
                            }
                        } else {
                            return Err(Error::RadioStopped);
                        }
                        Err(Error::WifiConnectFailed)
                    }
                }
            }
        }
    }

    /// Disconnect from the currently associated access point.
    pub async fn disconnect(&mut self) -> Result<()> {
        let net = self.net();
        let lease = net.lease()?;
        let slot = lease.slot();
        slot.want_connected.store(false, Ordering::Release);
        slot.dns_cache_clear();
        let ctrl_mutex = slot.controller.as_ref().ok_or(Error::RadioStopped)?;
        let mut controller = match select(ctrl_mutex.lock(), net.wait_draining()).await {
            Either::First(guard) => guard,
            Either::Second(()) => return Err(Error::RadioStopped),
        };

        let ip_config = slot.ip_config();
        if !controller.is_connected() {
            if matches!(ip_config, IpConfig::Dhcp) {
                lease
                    .stack()
                    .set_config_v4(embassy_net::ConfigV4::Dhcp(Default::default()));
            }
            return Ok(());
        }

        let res = match select(controller.disconnect_async(), net.wait_draining()).await {
            Either::First(Ok(_))
            | Either::First(Err(esp_radio::wifi::WifiError::NotConnected)) => Ok(()),
            Either::First(Err(_)) => Err(Error::WifiConnectFailed),
            Either::Second(()) => Err(Error::RadioStopped),
        };
        if res.is_ok() && matches!(ip_config, IpConfig::Dhcp) {
            lease
                .stack()
                .set_config_v4(embassy_net::ConfigV4::Dhcp(Default::default()));
        }
        res
    }

    /// Returns `true` if the Wi-Fi station is currently associated with an access point.
    pub async fn is_connected(&self) -> Result<bool> {
        let net = self.net();
        let lease = net.lease()?;
        let ctrl_mutex = lease.slot().controller.as_ref().ok_or(Error::RadioStopped)?;
        let controller = match select(ctrl_mutex.lock(), net.wait_draining()).await {
            Either::First(guard) => guard,
            Either::Second(()) => return Err(Error::RadioStopped),
        };
        Ok(controller.is_connected())
    }

    /// Returns the current RSSI (dBm) of the associated access point.
    pub async fn rssi(&self) -> Result<i32> {
        let net = self.net();
        let lease = net.lease()?;
        let ctrl_mutex = lease.slot().controller.as_ref().ok_or(Error::RadioStopped)?;
        let controller = match select(ctrl_mutex.lock(), net.wait_draining()).await {
            Either::First(guard) => guard,
            Either::Second(()) => return Err(Error::RadioStopped),
        };
        controller.rssi().map_err(|_| Error::WifiConnectFailed)
    }

    /// Stop the Wi-Fi driver cleanly and return [`Radio`].
    ///
    /// Returns `Err(Error::LeakedHandles(n))` if active [`WifiLease`] guards fail to drop within
    /// `drain_timeout` (avoiding UB; once leaked leases drop, [`Radio::reclaim`] can recover [`Radio`]).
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
