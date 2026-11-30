//! Arduino-simple async BLE module backed by `esp-radio`, `trouble-host`, and the
//! Quarantined Overlay & Epoch-Lease architecture.
//!
//! Supports both:
//! - **BLE Peripheral**: custom advertising (`BleAdvConfig`), full GATT server (`GattTable`,
//!   `GattServer`, `BleGattConnection`) with read, write, notify, and indicate.
//! - **BLE Central**: active/passive scanning (`BleScanConfig`, `BleScanReport`, `BleScanStream`),
//!   outgoing connections (`BleConnection`), and GATT client (`BleGattClient`, service/characteristic
//!   discovery, read, write, notifications, and indications).

use core::{
    fmt,
    marker::PhantomData,
    sync::atomic::{AtomicBool, Ordering},
};

use bt_hci::param::{AddrKind, BdAddr, LeAdvEventKind, LeAdvReport};
use embassy_executor::Spawner;
use embassy_futures::select::{Either, Either3, select, select3};
use embassy_time::{Duration, Instant, Timer};
use heapless::Vec;
use trouble_host::{
    Address as TroubleAddress,
    advertise::{
        AdStructure, Advertisement, AdvertisementParameters, BR_EDR_NOT_SUPPORTED,
        LE_GENERAL_DISCOVERABLE,
    },
    attribute::Uuid as TroubleUuid,
    connection::{Connection, PhySet, RequestedConnParams, ScanConfig},
    gatt::GattClient,
    prelude::{ConnectConfig, DefaultPacketPool},
    scan::{ScanSession, Scanner},
};

use crate::{
    Error, Result,
    overlay::{self, BleCentral, BleController, BleLease, RadioMode},
    system::Radio,
};

pub mod gatt_client;
pub mod gatt_server;

pub use gatt_client::{
    BleGattClient, BleNotification, BleNotificationStream, BleRemoteChar, BleService,
};
pub use gatt_server::{
    AttErrorCode, BleGattConnection, GattBuffer, GattChar, GattProps, GattRead, GattServer,
    GattServerEvent, GattServiceBuilder, GattTable, GattWrite,
};

/// Configuration for starting a BLE session.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BleConfig {
    /// Advertised device name when acting as a BLE peripheral.
    pub device_name: &'static str,
    /// Optional static random BLE address; if `None`, the ESP32 public eFuse address is used.
    pub random_address: Option<[u8; 6]>,
    /// Grace period waiting for active BLE leases to drop during [`BleSession::stop`].
    pub drain_timeout: Duration,
}

impl Default for BleConfig {
    fn default() -> Self {
        Self {
            device_name: "esp-hal-air",
            random_address: None,
            drain_timeout: Duration::from_millis(250),
        }
    }
}

impl BleConfig {
    /// Create a [`BleConfig`] with the given peripheral `device_name`.
    pub const fn new(device_name: &'static str) -> Self {
        Self {
            device_name,
            random_address: None,
            drain_timeout: Duration::from_millis(250),
        }
    }

    /// Set a static random BLE address.
    pub const fn with_random_address(mut self, addr: [u8; 6]) -> Self {
        self.random_address = Some(addr);
        self
    }

    /// Set the grace period waiting for active BLE leases to drop on [`BleSession::stop`].
    pub const fn with_drain_timeout(mut self, timeout: Duration) -> Self {
        self.drain_timeout = timeout;
        self
    }
}

/// 16-bit or 128-bit Bluetooth UUID.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BleUuid {
    /// Standard 16-bit Bluetooth SIG UUID (e.g. `0x181A` Environmental Sensing).
    Uuid16(u16),
    /// Custom 128-bit UUID in standard numeric order (e.g. `0x12345678_1234_5678_1234_56789abcdef0`).
    Uuid128(u128),
}

impl BleUuid {
    /// Construct a 16-bit UUID.
    pub const fn from_u16(uuid: u16) -> Self {
        Self::Uuid16(uuid)
    }

    /// Construct a 128-bit UUID.
    pub const fn from_u128(uuid: u128) -> Self {
        Self::Uuid128(uuid)
    }

    /// Parse a 4-hex-digit 16-bit UUID (`"180D"`) or hyphenated/plain 128-bit UUID string.
    pub fn parse(s: &str) -> Result<Self> {
        let s = s.trim();
        if s.len() == 4 {
            let val = u16::from_str_radix(s, 16).map_err(|_| Error::BleError)?;
            return Ok(Self::Uuid16(val));
        }
        let mut nibbles = [0u8; 32];
        let mut count = 0usize;
        for b in s.bytes() {
            if b == b'-' {
                continue;
            }
            if count >= 32 {
                return Err(Error::BleError);
            }
            let v = match b {
                b'0'..=b'9' => b - b'0',
                b'a'..=b'f' => b - b'a' + 10,
                b'A'..=b'F' => b - b'A' + 10,
                _ => return Err(Error::BleError),
            };
            nibbles[count] = v;
            count += 1;
        }
        if count != 32 {
            return Err(Error::BleError);
        }
        let mut val = 0u128;
        for n in nibbles {
            val = (val << 4) | (n as u128);
        }
        Ok(Self::Uuid128(val))
    }
}

impl fmt::Display for BleUuid {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Uuid16(u) => write!(f, "{u:04X}"),
            Self::Uuid128(u) => {
                let b = u.to_be_bytes();
                write!(
                    f,
                    "{:02x}{:02x}{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}-{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}",
                    b[0],
                    b[1],
                    b[2],
                    b[3],
                    b[4],
                    b[5],
                    b[6],
                    b[7],
                    b[8],
                    b[9],
                    b[10],
                    b[11],
                    b[12],
                    b[13],
                    b[14],
                    b[15]
                )
            }
        }
    }
}

impl From<u16> for BleUuid {
    fn from(value: u16) -> Self {
        Self::Uuid16(value)
    }
}

impl From<u128> for BleUuid {
    fn from(value: u128) -> Self {
        Self::Uuid128(value)
    }
}

impl From<BleUuid> for TroubleUuid {
    fn from(value: BleUuid) -> Self {
        match value {
            BleUuid::Uuid16(u) => TroubleUuid::new_short(u),
            BleUuid::Uuid128(u) => TroubleUuid::new_long(u.to_le_bytes()),
        }
    }
}

impl From<&TroubleUuid> for BleUuid {
    fn from(value: &TroubleUuid) -> Self {
        match value {
            TroubleUuid::Uuid16(bytes) => Self::Uuid16(u16::from_le_bytes(*bytes)),
            TroubleUuid::Uuid128(bytes) => Self::Uuid128(u128::from_le_bytes(*bytes)),
        }
    }
}

/// BLE device address kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BleAddrKind {
    /// Public IEEE MAC address.
    Public,
    /// Static or private random address.
    Random,
    /// Resolvable private or public identity address.
    ResolvablePrivateOrPublic,
    /// Resolvable private or random identity address.
    ResolvablePrivateOrRandom,
    /// Other HCI address kind byte.
    Other(u8),
}

impl From<AddrKind> for BleAddrKind {
    fn from(value: AddrKind) -> Self {
        match value.as_raw() {
            0 => Self::Public,
            1 => Self::Random,
            2 => Self::ResolvablePrivateOrPublic,
            3 => Self::ResolvablePrivateOrRandom,
            raw => Self::Other(raw),
        }
    }
}

impl From<BleAddrKind> for AddrKind {
    fn from(value: BleAddrKind) -> Self {
        match value {
            BleAddrKind::Public => AddrKind::PUBLIC,
            BleAddrKind::Random => AddrKind::RANDOM,
            BleAddrKind::ResolvablePrivateOrPublic => AddrKind::RESOLVABLE_PRIVATE_OR_PUBLIC,
            BleAddrKind::ResolvablePrivateOrRandom => AddrKind::RESOLVABLE_PRIVATE_OR_RANDOM,
            BleAddrKind::Other(raw) => AddrKind::new(raw),
        }
    }
}

/// 48-bit BLE device address paired with its [`BleAddrKind`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BleAddress {
    /// Address kind (public vs random).
    pub kind: BleAddrKind,
    /// Raw little-endian HCI address bytes (`bytes[5]` is MSB).
    pub bytes: [u8; 6],
}

impl BleAddress {
    /// Construct a public BLE address from raw little-endian HCI bytes.
    pub const fn public(bytes: [u8; 6]) -> Self {
        Self {
            kind: BleAddrKind::Public,
            bytes,
        }
    }

    /// Construct a random BLE address from raw little-endian HCI bytes.
    pub const fn random(bytes: [u8; 6]) -> Self {
        Self {
            kind: BleAddrKind::Random,
            bytes,
        }
    }

    /// Parse a colon-separated MAC string (`"AA:BB:CC:DD:EE:FF"`) with `kind`.
    pub fn parse_mac(kind: BleAddrKind, mac: &str) -> Result<Self> {
        let mut out = [0u8; 6];
        let mut idx = 0usize;
        for part in mac.split(':') {
            if idx >= 6 || part.len() != 2 {
                return Err(Error::BleError);
            }
            let byte = u8::from_str_radix(part, 16).map_err(|_| Error::BleError)?;
            out[5 - idx] = byte;
            idx += 1;
        }
        if idx != 6 {
            return Err(Error::BleError);
        }
        Ok(Self { kind, bytes: out })
    }

    pub(crate) fn from_parts(kind: AddrKind, addr: BdAddr) -> Self {
        Self {
            kind: BleAddrKind::from(kind),
            bytes: addr.into_inner(),
        }
    }

    pub(crate) fn into_trouble(self) -> TroubleAddress {
        TroubleAddress {
            kind: AddrKind::from(self.kind),
            addr: BdAddr::new(self.bytes),
        }
    }
}

impl fmt::Display for BleAddress {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let a = self.bytes;
        write!(
            f,
            "{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
            a[5], a[4], a[3], a[2], a[1], a[0]
        )
    }
}

/// Configuration for BLE peripheral advertising via [`BleSession::advertise_with`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BleAdvConfig<'a> {
    /// Optional advertised local name (`None` falls back to [`BleConfig::device_name`]).
    pub device_name: Option<&'a str>,
    /// Optional 16-bit service UUIDs advertised in the primary packet or scan response.
    pub service_uuids_16: &'a [u16],
    /// Optional 128-bit service UUID advertised in the primary packet.
    pub service_uuid_128: Option<BleUuid>,
    /// Optional manufacturer-specific data `(company_id, payload)`.
    pub manufacturer_data: Option<(u16, &'a [u8])>,
    /// Whether the peripheral accepts incoming connections (`true` by default).
    pub connectable: bool,
    /// Advertising interval (`160 ms` by default).
    pub interval: Duration,
}

impl Default for BleAdvConfig<'_> {
    fn default() -> Self {
        Self {
            device_name: None,
            service_uuids_16: &[],
            service_uuid_128: None,
            manufacturer_data: None,
            connectable: true,
            interval: Duration::from_millis(160),
        }
    }
}

/// Configuration for BLE central scanning via [`BleSession::scan_with`] / [`BleSession::scan_for`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BleScanConfig {
    /// Send Scan Requests to receive Scan Response packets (active scanning, `true` by default).
    pub active: bool,
    /// Scan interval (`100 ms` by default).
    pub interval: Duration,
    /// Scan window (`50 ms` by default).
    pub window: Duration,
}

impl Default for BleScanConfig {
    fn default() -> Self {
        Self {
            active: true,
            interval: Duration::from_millis(100),
            window: Duration::from_millis(50),
        }
    }
}

/// Configuration for outgoing BLE central connections via [`BleSession::connect_with`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BleConnectConfig {
    /// Initiating scan interval (`100 ms` by default).
    pub scan_interval: Duration,
    /// Initiating scan window (`50 ms` by default).
    pub scan_window: Duration,
    /// Minimum requested connection interval (`30 ms` by default).
    pub min_conn_interval: Duration,
    /// Maximum requested connection interval (`50 ms` by default).
    pub max_conn_interval: Duration,
    /// Link supervision timeout (`4 s` by default).
    pub supervision_timeout: Duration,
    /// Overall connection establishment timeout (`10 s` by default).
    pub timeout: Duration,
}

impl Default for BleConnectConfig {
    fn default() -> Self {
        Self {
            scan_interval: Duration::from_millis(100),
            scan_window: Duration::from_millis(50),
            min_conn_interval: Duration::from_millis(30),
            max_conn_interval: Duration::from_millis(50),
            supervision_timeout: Duration::from_secs(4),
            timeout: Duration::from_secs(10),
        }
    }
}

/// Decoded BLE advertising report emitted during central scanning.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct BleScanReport {
    /// Advertiser BLE address.
    pub address: BleAddress,
    /// Received signal strength in dBm.
    pub rssi: i8,
    /// `true` if the advertisement is connectable (`ADV_IND` or `ADV_DIRECT_IND`).
    pub connectable: bool,
    /// `true` if this packet is a Scan Response (`SCAN_RSP`).
    pub is_scan_response: bool,
    data: [u8; 31],
    data_len: u8,
}

impl fmt::Debug for BleScanReport {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("BleScanReport")
            .field("address", &self.address)
            .field("rssi", &self.rssi)
            .field("name", &self.name())
            .field("connectable", &self.connectable)
            .field("is_scan_response", &self.is_scan_response)
            .finish()
    }
}

impl BleScanReport {
    pub(crate) fn from_hci(report: &LeAdvReport<'_>) -> Self {
        let mut data = [0u8; 31];
        let copy_len = report.data.len().min(31);
        data[..copy_len].copy_from_slice(&report.data[..copy_len]);
        Self {
            address: BleAddress::from_parts(report.addr_kind, report.addr),
            rssi: report.rssi,
            connectable: matches!(
                report.event_kind,
                LeAdvEventKind::AdvInd | LeAdvEventKind::AdvDirectInd
            ),
            is_scan_response: matches!(report.event_kind, LeAdvEventKind::ScanRsp),
            data,
            data_len: copy_len as u8,
        }
    }

    /// Raw advertising / scan-response payload bytes (up to 31 bytes).
    pub fn raw_data(&self) -> &[u8] {
        &self.data[..usize::from(self.data_len)]
    }

    fn iter_ad_structures(&self) -> impl Iterator<Item = (u8, &[u8])> {
        let raw = self.raw_data();
        let mut pos = 0usize;
        core::iter::from_fn(move || {
            if pos >= raw.len() {
                return None;
            }
            let len = usize::from(raw[pos]);
            if len == 0 || pos + 1 + len > raw.len() {
                pos = raw.len();
                return None;
            }
            let ad_type = raw[pos + 1];
            let payload = &raw[pos + 2..pos + 1 + len];
            pos += 1 + len;
            Some((ad_type, payload))
        })
    }

    /// Complete or shortened UTF-8 local device name, if present in this report.
    pub fn name(&self) -> Option<&str> {
        let mut shortened: Option<&str> = None;
        for (ad_type, payload) in self.iter_ad_structures() {
            if ad_type == 0x09 {
                if let Ok(s) = core::str::from_utf8(payload) {
                    return Some(s);
                }
            } else if ad_type == 0x08
                && shortened.is_none()
                && let Ok(s) = core::str::from_utf8(payload)
            {
                shortened = Some(s);
            }
        }
        shortened
    }

    /// Returns `true` if the advertising payload advertises the 16-bit service UUID `uuid`.
    pub fn has_service_uuid_16(&self, uuid: u16) -> bool {
        let target = uuid.to_le_bytes();
        for (ad_type, payload) in self.iter_ad_structures() {
            if (ad_type == 0x02 || ad_type == 0x03)
                && payload.chunks_exact(2).any(|chunk| chunk == target)
            {
                return true;
            }
        }
        false
    }

    /// Returns `true` if the advertising payload advertises the 128-bit service UUID `uuid`.
    pub fn has_service_uuid_128(&self, uuid: u128) -> bool {
        let target = uuid.to_le_bytes();
        for (ad_type, payload) in self.iter_ad_structures() {
            if (ad_type == 0x06 || ad_type == 0x07)
                && payload.chunks_exact(16).any(|chunk| chunk == target)
            {
                return true;
            }
        }
        false
    }

    /// Returns `true` if the advertising payload advertises `uuid`.
    pub fn has_service_uuid(&self, uuid: BleUuid) -> bool {
        match uuid {
            BleUuid::Uuid16(u) => self.has_service_uuid_16(u),
            BleUuid::Uuid128(u) => self.has_service_uuid_128(u),
        }
    }

    /// Returns Service Data (AD type `0x16`) associated with a 16-bit UUID, if present.
    pub fn service_data_16(&self, uuid: u16) -> Option<&[u8]> {
        let target = uuid.to_le_bytes();
        for (ad_type, payload) in self.iter_ad_structures() {
            if ad_type == 0x16 && payload.len() >= 2 && payload[..2] == target {
                return Some(&payload[2..]);
            }
        }
        None
    }

    /// Returns Manufacturer Specific Data (AD type `0xFF`) matching `company_id`, if present.
    pub fn manufacturer_data(&self, company_id: u16) -> Option<&[u8]> {
        let target = company_id.to_le_bytes();
        for (ad_type, payload) in self.iter_ad_structures() {
            if ad_type == 0xFF && payload.len() >= 2 && payload[..2] == target {
                return Some(&payload[2..]);
            }
        }
        None
    }
}

/// Active BLE connection (either Peripheral or Central role) pinned by an epoch-checked `BleLease`.
///
/// Dropping `BleConnection` disconnects the link (if no other clones remain) before dropping
/// `BleLease`.
pub struct BleConnection {
    conn: Option<Connection<'static, DefaultPacketPool>>,
    epoch: u32,
    _lease: Option<BleLease<'static>>,
}

impl Drop for BleConnection {
    fn drop(&mut self) {
        // SAFETY/Invariant: Always drop `Connection` strictly before `_lease`.
        let _ = self.conn.take();
        let _ = self._lease.take();
    }
}

impl BleConnection {
    fn from_raw(
        conn: Connection<'static, DefaultPacketPool>,
        epoch: u32,
        lease: BleLease<'static>,
    ) -> Self {
        Self {
            conn: Some(conn),
            epoch,
            _lease: Some(lease),
        }
    }

    /// Returns the monotonic BLE session epoch bound to this connection.
    pub const fn epoch(&self) -> u32 {
        self.epoch
    }

    /// Returns `true` if the BLE link is still connected.
    pub fn is_connected(&self) -> bool {
        self.conn.as_ref().is_some_and(Connection::is_connected)
    }

    /// Returns the negotiated ATT MTU for this connection.
    pub fn att_mtu(&self) -> u16 {
        self.conn.as_ref().map_or(23, Connection::att_mtu)
    }

    /// Returns the peer's BLE address.
    pub fn peer_address(&self) -> BleAddress {
        let conn = self.conn.as_ref().expect("BleConnection active");
        BleAddress::from_parts(conn.peer_addr_kind(), conn.peer_address())
    }

    /// Request disconnection from the peer.
    pub fn disconnect(&self) {
        if let Some(conn) = self.conn.as_ref() {
            conn.disconnect();
        }
    }

    /// Read current connection RSSI in dBm.
    pub async fn rssi(&self) -> Result<i8> {
        if !overlay::is_epoch_active_in(self.epoch, RadioMode::Ble) {
            return Err(Error::RadioStopped);
        }
        let conn = self.conn.as_ref().ok_or(Error::InvalidState)?;
        let lease = self._lease.as_ref().ok_or(Error::InvalidState)?;
        // SAFETY: `lease` pins `RadioOverlay::ble`.
        let stack = unsafe { lease.stack_ref() };
        match select(
            conn.rssi(stack),
            overlay::wait_epoch_draining(self.epoch, RadioMode::Ble),
        )
        .await
        {
            Either::First(Ok(rssi)) => Ok(rssi),
            Either::First(Err(_)) => Err(Error::BleError),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }

    /// Bind this connection to a Peripheral [`GattServer`] while keeping `self` alive.
    pub fn gatt<'server, const MAX_ATTRS: usize, const MAX_CCCD: usize>(
        &self,
        server: &'server GattServer<'_, MAX_ATTRS, MAX_CCCD>,
    ) -> Result<BleGattConnection<'server>> {
        let lease = overlay::acquire_ble_lease::<'static>(self.epoch)?;
        let conn = self.conn.as_ref().ok_or(Error::InvalidState)?.clone();
        let gatt = conn
            .with_attribute_server(server.as_raw_server())
            .map_err(|_| Error::BleError)?;
        Ok(BleGattConnection::new(gatt, self.epoch, lease))
    }

    /// Consume this connection and bind it to a Peripheral [`GattServer`].
    pub fn into_gatt<'server, const MAX_ATTRS: usize, const MAX_CCCD: usize>(
        mut self,
        server: &'server GattServer<'_, MAX_ATTRS, MAX_CCCD>,
    ) -> Result<BleGattConnection<'server>> {
        let conn = self.conn.take().ok_or(Error::InvalidState)?;
        let lease = self._lease.take().ok_or(Error::InvalidState)?;
        let gatt = conn
            .with_attribute_server(server.as_raw_server())
            .map_err(|_| Error::BleError)?;
        Ok(BleGattConnection::new(gatt, self.epoch, lease))
    }

    /// Perform ATT MTU exchange and create a Central [`BleGattClient`] over this connection.
    pub async fn gatt_client<const MAX_SERVICES: usize>(&self) -> Result<BleGattClient<MAX_SERVICES>> {
        let lease = overlay::acquire_ble_lease::<'static>(self.epoch)?;
        let conn = self.conn.as_ref().ok_or(Error::InvalidState)?;
        if !conn.is_connected() {
            return Err(Error::BleError);
        }
        // SAFETY: `lease` pins `RadioOverlay::ble`.
        let stack = unsafe { lease.stack_ref() };
        let disconnect_watch = async {
            while conn.is_connected() {
                Timer::after_millis(100).await;
            }
        };
        let client = match select3(
            GattClient::<_, _, MAX_SERVICES>::new(stack, conn),
            disconnect_watch,
            overlay::wait_epoch_draining(self.epoch, RadioMode::Ble),
        )
        .await
        {
            Either3::First(Ok(client)) => client,
            Either3::First(Err(_)) | Either3::Second(()) => return Err(Error::BleError),
            Either3::Third(()) => return Err(Error::RadioStopped),
        };
        Ok(BleGattClient::new(client, conn.clone(), self.epoch, lease))
    }

    /// Create a [`BleGattClient`] and automatically run its background RX task while executing `f`.
    ///
    /// Recommended whenever running concurrent GATT client operations (e.g., receiving
    /// notifications while writing characteristics).
    pub async fn with_gatt_client<const MAX_SERVICES: usize, R>(
        &self,
        f: impl AsyncFnOnce(&BleGattClient<MAX_SERVICES>) -> Result<R>,
    ) -> Result<R> {
        let client = self.gatt_client::<MAX_SERVICES>().await?;
        match select(client.run(), f(&client)).await {
            Either::First(Err(err)) => Err(err),
            Either::First(Ok(())) => Err(Error::BleError),
            Either::Second(res) => res,
        }
    }

    /// Escape hatch returning a reference to the underlying `trouble_host::connection::Connection`.
    pub fn raw(&self) -> &Connection<'static, DefaultPacketPool> {
        self.conn.as_ref().expect("BleConnection active")
    }
}

/// Streaming handle to an active BLE Central scan session inside [`BleSession::scan_with`].
pub struct BleScanStream<'a> {
    slot: &'a overlay::BleSlot,
    epoch: u32,
}

impl BleScanStream<'_> {
    /// Wait for the next received [`BleScanReport`].
    ///
    /// Cancels immediately with `Err(Error::RadioStopped)` if the BLE session drains or stops.
    pub async fn next(&mut self) -> Result<BleScanReport> {
        match select(
            self.slot.scan_reports.receive(),
            overlay::wait_epoch_draining(self.epoch, RadioMode::Ble),
        )
        .await
        {
            Either::First(report) => Ok(report),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }

    /// Wait up to `timeout` for the next [`BleScanReport`], returning `Ok(None)` on timeout.
    pub async fn next_with_timeout(&mut self, timeout: Duration) -> Result<Option<BleScanReport>> {
        match select3(
            self.slot.scan_reports.receive(),
            overlay::wait_epoch_draining(self.epoch, RadioMode::Ble),
            Timer::after(timeout),
        )
        .await
        {
            Either3::First(report) => Ok(Some(report)),
            Either3::Second(()) => Err(Error::RadioStopped),
            Either3::Third(()) => Ok(None),
        }
    }
}

struct AcceptGuard<'a>(&'a AtomicBool);

impl Drop for AcceptGuard<'_> {
    fn drop(&mut self) {
        self.0.store(false, Ordering::Release);
    }
}

struct ScannerGuard<'a, 'g> {
    slot_central: &'a mut Option<BleCentral>,
    scanner: Option<Scanner<'static, BleController, DefaultPacketPool>>,
    scan_active: &'g AtomicBool,
}

impl Drop for ScannerGuard<'_, '_> {
    fn drop(&mut self) {
        self.scan_active.store(false, Ordering::Release);
        if let Some(scanner) = self.scanner.take() {
            *self.slot_central = Some(scanner.into_inner());
        }
    }
}

fn encode_advertising_payloads(
    default_name: &str,
    adv: &BleAdvConfig<'_>,
    adv_buf: &mut [u8; 31],
    scan_buf: &mut [u8; 31],
) -> Result<(usize, usize)> {
    let mut adv_len = 0usize;
    let mut scan_len = 0usize;

    let append_ad = |buf: &mut [u8; 31], len: &mut usize, ad: AdStructure<'_>| -> bool {
        let mut tmp = [0u8; 31];
        if let Ok(encoded) = AdStructure::encode_slice(&[ad], &mut tmp)
            && *len + encoded <= buf.len()
        {
            buf[*len..*len + encoded].copy_from_slice(&tmp[..encoded]);
            *len += encoded;
            true
        } else {
            false
        }
    };

    if adv.connectable {
        if !append_ad(
            adv_buf,
            &mut adv_len,
            AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED),
        ) {
            return Err(Error::BleError);
        }
    } else {
        let _ = append_ad(
            adv_buf,
            &mut adv_len,
            AdStructure::Flags(BR_EDR_NOT_SUPPORTED),
        );
    }

    if let Some(uuid) = adv.service_uuid_128 {
        match uuid {
            BleUuid::Uuid128(u) => {
                let raw = [u.to_le_bytes()];
                if !append_ad(adv_buf, &mut adv_len, AdStructure::ServiceUuids128(&raw))
                    && !append_ad(scan_buf, &mut scan_len, AdStructure::ServiceUuids128(&raw))
                {
                    return Err(Error::BleError);
                }
            }
            BleUuid::Uuid16(u) => {
                let raw = [u.to_le_bytes()];
                if !append_ad(adv_buf, &mut adv_len, AdStructure::ServiceUuids16(&raw))
                    && !append_ad(scan_buf, &mut scan_len, AdStructure::ServiceUuids16(&raw))
                {
                    return Err(Error::BleError);
                }
            }
        }
    }

    if !adv.service_uuids_16.is_empty() {
        let mut uuids16 = Vec::<[u8; 2], 14>::new();
        for &u in adv.service_uuids_16 {
            uuids16.push(u.to_le_bytes()).map_err(|_| Error::BleError)?;
        }
        if !append_ad(adv_buf, &mut adv_len, AdStructure::ServiceUuids16(&uuids16))
            && !append_ad(scan_buf, &mut scan_len, AdStructure::ServiceUuids16(&uuids16))
        {
            return Err(Error::BleError);
        }
    }

    let name = adv.device_name.unwrap_or(default_name);
    if !name.is_empty() {
        let name_bytes = name.as_bytes();
        let placed_in_adv =
            append_ad(adv_buf, &mut adv_len, AdStructure::CompleteLocalName(name_bytes));
        if !placed_in_adv {
            let max_scan_name = scan_buf.len().saturating_sub(scan_len + 2);
            if max_scan_name == 0 {
                return Err(Error::BleError);
            }
            let ad = if name_bytes.len() <= max_scan_name {
                AdStructure::CompleteLocalName(name_bytes)
            } else {
                let mut trunc = max_scan_name;
                while trunc > 0 && !name.is_char_boundary(trunc) {
                    trunc -= 1;
                }
                if trunc == 0 {
                    return Err(Error::BleError);
                }
                AdStructure::ShortenedLocalName(&name_bytes[..trunc])
            };
            if !append_ad(scan_buf, &mut scan_len, ad) {
                return Err(Error::BleError);
            }
        }
    }

    if let Some((company_identifier, payload)) = adv.manufacturer_data {
        let mfg = AdStructure::ManufacturerSpecificData {
            company_identifier,
            payload,
        };
        if !append_ad(adv_buf, &mut adv_len, mfg)
            && !append_ad(scan_buf, &mut scan_len, mfg)
        {
            return Err(Error::BleError);
        }
    }

    Ok((adv_len, scan_len))
}

/// Epoch-tagged, `Copy + 'static` handle to the active BLE stack.
///
/// Analogous to [`crate::wifi::Net`]: contains **no raw pointers**, and every operation acquires an
/// epoch-checked `BleLease` while cancelling cleanly on `wait_draining()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ble {
    epoch: u32,
}

impl Ble {
    pub(crate) const fn new(epoch: u32) -> Self {
        Self { epoch }
    }

    /// Returns the monotonic BLE session epoch bound to this handle.
    pub const fn epoch(self) -> u32 {
        self.epoch
    }

    /// Returns `true` if this BLE epoch is still active (not draining or stopped).
    pub fn is_active(self) -> bool {
        overlay::is_epoch_active_in(self.epoch, RadioMode::Ble)
    }

    /// Resolves as soon as this BLE epoch enters draining or stops.
    pub async fn wait_draining(self) {
        overlay::wait_epoch_draining(self.epoch, RadioMode::Ble).await;
    }

    /// Start connectable, scannable BLE peripheral advertising using `BleConfig::device_name`.
    pub async fn advertise(self) -> Result<()> {
        self.advertise_with(&BleAdvConfig::default()).await
    }

    /// Start BLE peripheral advertising with custom [`BleAdvConfig`] (service UUIDs, name, interval).
    pub async fn advertise_with(self, adv_cfg: &BleAdvConfig<'_>) -> Result<()> {
        let lease = overlay::acquire_ble_lease(self.epoch)?;
        let slot = lease.slot();
        let periph_mutex = slot.peripheral.as_ref().ok_or(Error::RadioStopped)?;

        let mut state = match select(periph_mutex.lock(), self.wait_draining()).await {
            Either::First(guard) => guard,
            Either::Second(()) => return Err(Error::RadioStopped),
        };

        state.advertiser = None;
        state.adv_connectable = false;

        let mut adv_buf = [0u8; 31];
        let mut scan_buf = [0u8; 31];
        let (adv_len, scan_len) = encode_advertising_payloads(
            slot.config.device_name,
            adv_cfg,
            &mut adv_buf,
            &mut scan_buf,
        )?;

        let params = AdvertisementParameters {
            interval_min: adv_cfg.interval,
            interval_max: adv_cfg.interval,
            ..AdvertisementParameters::default()
        };

        let adv = if adv_cfg.connectable {
            Advertisement::ConnectableScannableUndirected {
                adv_data: &adv_buf[..adv_len],
                scan_data: &scan_buf[..scan_len],
            }
        } else if scan_len > 0 {
            Advertisement::NonconnectableScannableUndirected {
                adv_data: &adv_buf[..adv_len],
                scan_data: &scan_buf[..scan_len],
            }
        } else {
            Advertisement::NonconnectableNonscannableUndirected {
                adv_data: &adv_buf[..adv_len],
            }
        };

        let advertiser = match select(state.peripheral.advertise(&params, adv), self.wait_draining()).await
        {
            Either::First(Ok(adv)) => adv,
            Either::First(Err(_)) => return Err(Error::BleError),
            Either::Second(()) => return Err(Error::RadioStopped),
        };

        state.advertiser = Some(advertiser);
        state.adv_connectable = adv_cfg.connectable;
        Ok(())
    }

    /// Stop active BLE peripheral advertising.
    pub async fn stop_advertising(self) -> Result<()> {
        let lease = overlay::acquire_ble_lease(self.epoch)?;
        let periph_mutex = lease.slot().peripheral.as_ref().ok_or(Error::RadioStopped)?;
        let mut state = match select(periph_mutex.lock(), self.wait_draining()).await {
            Either::First(guard) => guard,
            Either::Second(()) => return Err(Error::RadioStopped),
        };
        state.advertiser = None;
        state.adv_connectable = false;
        Ok(())
    }

    /// Returns `true` if peripheral advertising is currently active.
    pub async fn is_advertising(self) -> Result<bool> {
        let lease = overlay::acquire_ble_lease(self.epoch)?;
        let slot = lease.slot();
        let periph_mutex = slot.peripheral.as_ref().ok_or(Error::RadioStopped)?;
        let state = match select(periph_mutex.lock(), self.wait_draining()).await {
            Either::First(guard) => guard,
            Either::Second(()) => return Err(Error::RadioStopped),
        };
        Ok(state.advertiser.is_some() || slot.accept_active.load(Ordering::Acquire))
    }

    /// Returns the active BLE device address (configured random address or ESP32 public BD_ADDR).
    pub async fn address(self) -> Result<BleAddress> {
        let lease = overlay::acquire_ble_lease::<'static>(self.epoch)?;
        if let Some(addr) = lease.slot().config.random_address {
            return Ok(BleAddress::random(addr));
        }
        // Derive the ESP32 Bluetooth public BD_ADDR directly from eFuse instead of issuing
        // `ReadBdAddr` over HCI, avoiding a `bt-hci` 0.8.1 slot-waker deadlock while
        // `trouble-host`'s `ControlRunner` executes its own startup `ReadBdAddr`.
        let mac = esp_hal::efuse::interface_mac_address(
            esp_hal::efuse::InterfaceMacAddress::Bluetooth,
        );
        let mut bytes = [0u8; 6];
        bytes.copy_from_slice(&mac.as_bytes()[..6]);
        bytes.reverse();
        Ok(BleAddress::public(bytes))
    }

    /// Wait for and accept an incoming BLE peripheral connection.
    ///
    /// If advertising is not yet active, starts default connectable advertising automatically.
    pub async fn accept(self) -> Result<BleConnection> {
        self.accept_with(&BleAdvConfig::default()).await
    }

    /// Wait for and accept an incoming BLE peripheral connection, starting advertising with
    /// `adv_cfg` if advertising is not already active.
    pub async fn accept_with(self, adv_cfg: &BleAdvConfig<'_>) -> Result<BleConnection> {
        let lease = overlay::acquire_ble_lease::<'static>(self.epoch)?;
        let slot = lease.slot();
        let advertiser = {
            let periph_mutex = slot.peripheral.as_ref().ok_or(Error::RadioStopped)?;
            let mut state = match select(periph_mutex.lock(), self.wait_draining()).await {
                Either::First(guard) => guard,
                Either::Second(()) => return Err(Error::RadioStopped),
            };
            if state.advertiser.is_some() && !state.adv_connectable {
                state.advertiser = None;
                state.adv_connectable = false;
            }
            if state.advertiser.is_none() {
                let mut adv_buf = [0u8; 31];
                let mut scan_buf = [0u8; 31];
                let mut effective_cfg = *adv_cfg;
                effective_cfg.connectable = true;
                let (adv_len, scan_len) = encode_advertising_payloads(
                    slot.config.device_name,
                    &effective_cfg,
                    &mut adv_buf,
                    &mut scan_buf,
                )?;
                let params = AdvertisementParameters {
                    interval_min: effective_cfg.interval,
                    interval_max: effective_cfg.interval,
                    ..AdvertisementParameters::default()
                };
                let adv = Advertisement::ConnectableScannableUndirected {
                    adv_data: &adv_buf[..adv_len],
                    scan_data: &scan_buf[..scan_len],
                };
                let advertiser =
                    match select(state.peripheral.advertise(&params, adv), self.wait_draining())
                        .await
                    {
                        Either::First(Ok(a)) => a,
                        Either::First(Err(_)) => return Err(Error::BleError),
                        Either::Second(()) => return Err(Error::RadioStopped),
                    };
                state.advertiser = Some(advertiser);
                state.adv_connectable = true;
            }
            state.adv_connectable = false;
            state.advertiser.take().ok_or(Error::BleError)?
        };

        slot.accept_active.store(true, Ordering::Release);
        let _accept_guard = AcceptGuard(&slot.accept_active);

        let conn = match select(advertiser.accept(), self.wait_draining()).await {
            Either::First(Ok(conn)) => conn,
            Either::First(Err(_)) => return Err(Error::BleError),
            Either::Second(()) => return Err(Error::RadioStopped),
        };

        Ok(BleConnection::from_raw(conn, self.epoch, lease))
    }

    /// Wait up to `timeout` to accept an incoming BLE peripheral connection.
    pub async fn accept_with_timeout(self, timeout: Duration) -> Result<BleConnection> {
        match select(self.accept(), Timer::after(timeout)).await {
            Either::First(res) => res,
            Either::Second(()) => Err(Error::BleError),
        }
    }

    /// Accept an incoming BLE peripheral connection and immediately bind it to `server`.
    pub async fn accept_gatt<'server, const MAX_ATTRS: usize, const MAX_CCCD: usize>(
        self,
        server: &'server GattServer<'_, MAX_ATTRS, MAX_CCCD>,
    ) -> Result<BleGattConnection<'server>> {
        let conn = self.accept().await?;
        conn.into_gatt(server)
    }

    /// Accept an incoming BLE peripheral connection (advertising with `adv_cfg` if idle) and
    /// immediately bind it to `server`.
    pub async fn accept_gatt_with<'server, const MAX_ATTRS: usize, const MAX_CCCD: usize>(
        self,
        adv_cfg: &BleAdvConfig<'_>,
        server: &'server GattServer<'_, MAX_ATTRS, MAX_CCCD>,
    ) -> Result<BleGattConnection<'server>> {
        let conn = self.accept_with(adv_cfg).await?;
        conn.into_gatt(server)
    }

    /// Run a scoped BLE Central scan, automatically stopping HCI scanning when `f` returns
    /// or when the BLE session drains.
    pub async fn scan_with<R>(
        self,
        config: &BleScanConfig,
        f: impl AsyncFnOnce(&mut BleScanStream<'_>) -> Result<R>,
    ) -> Result<R> {
        let lease = overlay::acquire_ble_lease(self.epoch)?;
        let slot = lease.slot();
        let central_mutex = slot.central.as_ref().ok_or(Error::RadioStopped)?;

        let mut central_guard = match select(central_mutex.lock(), self.wait_draining()).await {
            Either::First(guard) => guard,
            Either::Second(()) => return Err(Error::RadioStopped),
        };

        let central = central_guard.central.take().ok_or(Error::Busy)?;
        while slot.scan_reports.try_receive().is_ok() {}
        slot.scan_active.store(true, Ordering::Release);

        let mut scanner_guard = ScannerGuard {
            slot_central: &mut central_guard.central,
            scanner: Some(Scanner::new(central)),
            scan_active: &slot.scan_active,
        };

        let scan_cfg = ScanConfig {
            active: config.active,
            filter_accept_list: &[],
            phys: PhySet::M1,
            interval: config.interval,
            window: config.window,
            timeout: Duration::from_secs(0),
        };

        let scan_session: ScanSession<'_, false> = match select(
            scanner_guard
                .scanner
                .as_mut()
                .expect("scanner initialized")
                .scan(&scan_cfg),
            self.wait_draining(),
        )
        .await
        {
            Either::First(Ok(session)) => session,
            Either::First(Err(_)) => return Err(Error::BleError),
            Either::Second(()) => return Err(Error::RadioStopped),
        };

        let mut stream = BleScanStream {
            slot,
            epoch: self.epoch,
        };
        let res = f(&mut stream).await;
        drop(scan_session);
        // Yield briefly so `radio_supervisor`'s `ControlRunner` can send `LeSetScanEnable(false)`
        // before a subsequent `ble.connect()` executes `LeCreateConn`.
        let _ = select(Timer::after_millis(5), self.wait_draining()).await;
        res
    }

    /// Scan for `duration` and collect up to `N` advertising reports.
    pub async fn scan_for<const N: usize>(
        self,
        duration: Duration,
        config: &BleScanConfig,
    ) -> Result<Vec<BleScanReport, N>> {
        let mut out = Vec::new();
        self.scan_with(config, async |stream| {
            let deadline = Instant::now() + duration;
            while out.len() < N {
                let now = Instant::now();
                if now >= deadline {
                    break;
                }
                match stream.next_with_timeout(deadline - now).await? {
                    Some(report) => {
                        let _ = out.push(report);
                    }
                    None => break,
                }
            }
            Ok(())
        })
        .await?;
        Ok(out)
    }

    /// Scan up to `timeout` until `predicate` matches an advertising report, returning that report.
    pub async fn scan_until(
        self,
        timeout: Duration,
        config: &BleScanConfig,
        mut predicate: impl FnMut(&BleScanReport) -> bool,
    ) -> Result<Option<BleScanReport>> {
        self.scan_with(config, async |stream| {
            let deadline = Instant::now() + timeout;
            loop {
                let now = Instant::now();
                if now >= deadline {
                    return Ok(None);
                }
                match stream.next_with_timeout(deadline - now).await? {
                    Some(report) if predicate(&report) => return Ok(Some(report)),
                    Some(_) => {}
                    None => return Ok(None),
                }
            }
        })
        .await
    }

    /// Connect as a BLE Central to `address` using default [`BleConnectConfig`].
    pub async fn connect(self, address: BleAddress) -> Result<BleConnection> {
        self.connect_with(address, &BleConnectConfig::default()).await
    }

    /// Connect as a BLE Central to `address` using custom [`BleConnectConfig`].
    pub async fn connect_with(
        self,
        address: BleAddress,
        config: &BleConnectConfig,
    ) -> Result<BleConnection> {
        let lease = overlay::acquire_ble_lease::<'static>(self.epoch)?;
        let slot = lease.slot();
        let central_mutex = slot.central.as_ref().ok_or(Error::RadioStopped)?;

        let mut central_guard = match select(central_mutex.lock(), self.wait_draining()).await {
            Either::First(guard) => guard,
            Either::Second(()) => return Err(Error::RadioStopped),
        };
        let central = central_guard.central.as_mut().ok_or(Error::Busy)?;

        let trouble_addr = address.into_trouble();
        let accept = [(trouble_addr.kind, &trouble_addr.addr)];
        let connect_cfg = ConnectConfig {
            scan_config: ScanConfig {
                active: true,
                filter_accept_list: &accept,
                phys: PhySet::M1,
                interval: config.scan_interval,
                window: config.scan_window,
                timeout: Duration::from_secs(0),
            },
            connect_params: RequestedConnParams {
                min_connection_interval: config.min_conn_interval,
                max_connection_interval: config.max_conn_interval,
                max_latency: 0,
                min_event_length: Duration::from_secs(0),
                max_event_length: Duration::from_secs(0),
                supervision_timeout: config.supervision_timeout,
            },
        };

        let conn = match select3(
            central.connect(&connect_cfg),
            self.wait_draining(),
            Timer::after(config.timeout),
        )
        .await
        {
            Either3::First(Ok(conn)) => conn,
            Either3::First(Err(_)) | Either3::Third(()) => return Err(Error::BleError),
            Either3::Second(()) => return Err(Error::RadioStopped),
        };

        drop(central_guard);
        Ok(BleConnection::from_raw(conn, self.epoch, lease))
    }
}

/// Active BLE session owning the ESP32 Bluetooth controller and `trouble-host` stack.
///
/// Call [`BleSession::stop`] to tear down BLE, snapshot PHY calibration, reset the Zone B
/// radio heap, and reclaim [`Radio`] so you can switch to Wi-Fi with full internal SRAM.
///
/// Dropping `BleSession` synchronously without calling `.stop().await` triggers safe background
/// teardown via the persistent `radio_supervisor` task without undefined behavior.
pub struct BleSession {
    spawner: Spawner,
    epoch: u32,
    drain_timeout: Duration,
    stopped: bool,
    scoped: bool,
    _not_send: PhantomData<*const ()>,
}

impl Drop for BleSession {
    fn drop(&mut self) {
        if !self.stopped {
            overlay::trigger_async_teardown(self.epoch);
            if !self.scoped {
                overlay::set_radio_token_active(false);
            }
        }
    }
}

impl BleSession {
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

    /// Returns the monotonic epoch of this BLE session.
    pub fn epoch(&self) -> u32 {
        self.epoch
    }

    /// Returns `true` if this BLE session's epoch is still active.
    pub fn is_active(&self) -> bool {
        overlay::is_epoch_active_in(self.epoch, RadioMode::Ble)
    }

    /// Returns a `Copy + 'static`, epoch-tagged [`Ble`] handle for spawning or sharing across Core 0 tasks.
    pub fn handle(&self) -> Ble {
        Ble::new(self.epoch)
    }

    /// Start connectable, scannable BLE peripheral advertising using `BleConfig::device_name`.
    pub async fn advertise(&mut self) -> Result<()> {
        self.handle().advertise().await
    }

    /// Start BLE peripheral advertising with custom [`BleAdvConfig`].
    pub async fn advertise_with(&mut self, adv: &BleAdvConfig<'_>) -> Result<()> {
        self.handle().advertise_with(adv).await
    }

    /// Stop active BLE peripheral advertising.
    pub async fn stop_advertising(&mut self) -> Result<()> {
        self.handle().stop_advertising().await
    }

    /// Returns `true` if peripheral advertising is currently active.
    pub async fn is_advertising(&self) -> Result<bool> {
        self.handle().is_advertising().await
    }

    /// Returns the active BLE device address (configured random address or ESP32 public BD_ADDR).
    pub async fn address(&self) -> Result<BleAddress> {
        self.handle().address().await
    }

    /// Wait for and accept an incoming BLE peripheral connection.
    pub async fn accept(&mut self) -> Result<BleConnection> {
        self.handle().accept().await
    }

    /// Wait for and accept an incoming BLE peripheral connection using `adv_cfg` if idle.
    pub async fn accept_with(&mut self, adv_cfg: &BleAdvConfig<'_>) -> Result<BleConnection> {
        self.handle().accept_with(adv_cfg).await
    }

    /// Wait up to `timeout` to accept an incoming BLE peripheral connection.
    pub async fn accept_with_timeout(&mut self, timeout: Duration) -> Result<BleConnection> {
        self.handle().accept_with_timeout(timeout).await
    }

    /// Accept an incoming BLE peripheral connection and bind it to `server`.
    pub async fn accept_gatt<'server, const MAX_ATTRS: usize, const MAX_CCCD: usize>(
        &mut self,
        server: &'server GattServer<'_, MAX_ATTRS, MAX_CCCD>,
    ) -> Result<BleGattConnection<'server>> {
        self.handle().accept_gatt(server).await
    }

    /// Accept an incoming BLE peripheral connection (advertising with `adv_cfg` if idle) and
    /// bind it to `server`.
    pub async fn accept_gatt_with<'server, const MAX_ATTRS: usize, const MAX_CCCD: usize>(
        &mut self,
        adv_cfg: &BleAdvConfig<'_>,
        server: &'server GattServer<'_, MAX_ATTRS, MAX_CCCD>,
    ) -> Result<BleGattConnection<'server>> {
        self.handle().accept_gatt_with(adv_cfg, server).await
    }

    /// Run a scoped BLE Central scan, automatically stopping HCI scanning when `f` returns.
    pub async fn scan_with<R>(
        &mut self,
        config: &BleScanConfig,
        f: impl AsyncFnOnce(&mut BleScanStream<'_>) -> Result<R>,
    ) -> Result<R> {
        self.handle().scan_with(config, f).await
    }

    /// Scan for `duration` and collect up to `N` advertising reports.
    pub async fn scan_for<const N: usize>(
        &mut self,
        duration: Duration,
        config: &BleScanConfig,
    ) -> Result<Vec<BleScanReport, N>> {
        self.handle().scan_for::<N>(duration, config).await
    }

    /// Scan up to `timeout` until `predicate` matches an advertising report.
    pub async fn scan_until(
        &mut self,
        timeout: Duration,
        config: &BleScanConfig,
        predicate: impl FnMut(&BleScanReport) -> bool,
    ) -> Result<Option<BleScanReport>> {
        self.handle().scan_until(timeout, config, predicate).await
    }

    /// Connect as a BLE Central to `address` using default [`BleConnectConfig`].
    pub async fn connect(&mut self, address: BleAddress) -> Result<BleConnection> {
        self.handle().connect(address).await
    }

    /// Connect as a BLE Central to `address` using custom [`BleConnectConfig`].
    pub async fn connect_with(
        &mut self,
        address: BleAddress,
        config: &BleConnectConfig,
    ) -> Result<BleConnection> {
        self.handle().connect_with(address, config).await
    }

    /// Stop the BLE stack cleanly and return [`Radio`].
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
