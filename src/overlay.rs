//! Layer 1 (`RadioOverlay` + `radio_supervisor`) and Layer 3 (packed `AtomicU32` mode/lease
//! state + monotonic epoch + drain cancellation) of the Quarantined Overlay & Epoch-Lease
//! architecture.

#![cfg_attr(
    not(any(feature = "wifi", feature = "ble")),
    allow(unused, dead_code)
)]

#[cfg(feature = "wifi")]
use core::sync::atomic::AtomicUsize;
use core::{
    cell::{RefCell, UnsafeCell},
    future::poll_fn,
    marker::PhantomData,
    mem::ManuallyDrop,
    sync::atomic::{AtomicBool, AtomicU32, Ordering},
    task::{Poll, Waker},
};

use embassy_futures::select::{Either, Either3, select, select3};
#[cfg(feature = "wifi")]
use embassy_futures::select::{Either4, select4};
use embassy_sync::{
    blocking_mutex::{Mutex as BlockingMutex, raw::CriticalSectionRawMutex},
    mutex::Mutex as AsyncMutex,
    signal::Signal,
    waitqueue::{AtomicWaker, MultiWakerRegistration},
};
#[cfg(feature = "ble")]
use embassy_time::Instant;
use embassy_time::{Duration, Timer};
use esp_hal::system::Cpu;

use crate::{Error, Result, radio_heap};

const MODE_SHIFT: u32 = 30;
const LEASE_MASK: u32 = (1 << MODE_SHIFT) - 1;

/// Current operational mode of the radio subsystem (2-bit tag in `RADIO_STATE`).
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RadioMode {
    /// No radio driver is active; `RadioOverlay` is uninitialized.
    Off = 0,
    /// Wi-Fi driver and `embassy-net` stack are active.
    Wifi = 1,
    /// BLE controller and `trouble-host` stack are active.
    Ble = 2,
    /// Session is draining active handle leases prior to tearing down `RadioOverlay`.
    Draining = 3,
}

impl RadioMode {
    #[inline]
    const fn from_bits(bits: u32) -> Self {
        match bits & 0b11 {
            0 => Self::Off,
            1 => Self::Wifi,
            2 => Self::Ble,
            _ => Self::Draining,
        }
    }
}

#[inline]
const fn pack_state(mode: RadioMode, leases: u32) -> u32 {
    ((mode as u32) << MODE_SHIFT) | (leases & LEASE_MASK)
}

#[inline]
const fn unpack_state(raw: u32) -> (RadioMode, u32) {
    (RadioMode::from_bits(raw >> MODE_SHIFT), raw & LEASE_MASK)
}

/// Packed `[mode: 2 bits | leases: 30 bits]` atomic state word.
static RADIO_STATE: AtomicU32 = AtomicU32::new(pack_state(RadioMode::Off, 0));

/// Monotonically increasing radio session epoch (never 0).
static RADIO_EPOCH: AtomicU32 = AtomicU32::new(1);

/// Tracks whether a live `Radio` / `WifiSession` / `BleSession` token exists in user space.
static RADIO_TOKEN_ACTIVE: AtomicBool = AtomicBool::new(false);

/// Synchronous-drop teardown flag polled by `radio_supervisor`.
static FORCE_TEARDOWN: AtomicBool = AtomicBool::new(false);

/// Wakes `radio_supervisor` when `FORCE_TEARDOWN` is raised from synchronous `Drop`.
static SUPERVISOR_WAKER: AtomicWaker = AtomicWaker::new();

/// Wakes `radio_supervisor` when the active lease count drops to zero.
static LEASE_ZERO_WAKER: AtomicWaker = AtomicWaker::new();

/// Wakes all tasks awaiting an active `Net` or BLE handle when entering [`RadioMode::Draining`].
static DRAIN_WAKERS: BlockingMutex<CriticalSectionRawMutex, RefCell<MultiWakerRegistration<32>>> =
    BlockingMutex::new(RefCell::new(MultiWakerRegistration::new()));

/// Serializes lifecycle RPCs (`start_*`, `stop_*`, `reclaim`).
static OP_MUTEX: AsyncMutex<CriticalSectionRawMutex, ()> = AsyncMutex::new(());

/// Request IDs for cancel-safe RPCs with `radio_supervisor`.
static NEXT_REQ_ID: AtomicU32 = AtomicU32::new(1);
static INFLIGHT_REQ_ID: AtomicU32 = AtomicU32::new(0);

/// Command signal to the persistent `radio_supervisor` task.
static CMD_SIGNAL: Signal<CriticalSectionRawMutex, (u32, SupervisorCmd)> = Signal::new();

/// Tagged completion signal for `CMD_SIGNAL` requests.
static REPLY_SIGNAL: Signal<CriticalSectionRawMutex, (u32, Result<()>)> = Signal::new();

#[cfg(any(feature = "wifi", feature = "ble"))]
struct PhyCalCell(UnsafeCell<[u8; esp_phy::PHY_CALIBRATION_DATA_LENGTH]>);

#[cfg(any(feature = "wifi", feature = "ble"))]
// SAFETY: Accessed exclusively by the single persistent `radio_supervisor` task on Core 0.
unsafe impl Sync for PhyCalCell {}

/// Static PHY calibration snapshot buffer shared across BLE <-> Wi-Fi mode switches.
#[cfg(any(feature = "wifi", feature = "ble"))]
static PHY_CAL_BACKUP: PhyCalCell =
    PhyCalCell(UnsafeCell::new([0u8; esp_phy::PHY_CALIBRATION_DATA_LENGTH]));

#[derive(Debug, Clone)]
enum SupervisorCmd {
    #[cfg(feature = "wifi")]
    StartWifi(crate::wifi::WifiConfig),
    #[cfg(feature = "wifi")]
    StartAp(alloc::boxed::Box<crate::wifi::ApConfig>),
    #[cfg(feature = "ble")]
    StartBle(crate::ble::BleConfig),
    Stop {
        drain_timeout: Duration,
    },
}

// --- Layer 1: Single polymorphic #[repr(C)] union RadioOverlay ---

#[cfg(feature = "wifi")]
const fn parse_usize(s: &str) -> usize {
    let bytes = s.as_bytes();
    assert!(!bytes.is_empty(), "ESP_HAL_AIR_WIFI_SOCKETS cannot be empty");
    let mut i = 0;
    let mut val = 0usize;
    while i < bytes.len() {
        let b = bytes[i];
        assert!(
            b >= b'0' && b <= b'9',
            "invalid digit in ESP_HAL_AIR_WIFI_SOCKETS"
        );
        val = val * 10 + (b - b'0') as usize;
        i += 1;
    }
    assert!(val >= 2, "ESP_HAL_AIR_WIFI_SOCKETS must be at least 2");
    val
}

/// Total `smoltcp` socket slots compiled into `RadioOverlay::wifi` (default `8`, minimum `2`).
///
/// Includes 1 slot reserved for DNS and 1 slot reserved for DHCPv4 when DHCP is active.
/// Tunable at compile time via the `ESP_HAL_AIR_WIFI_SOCKETS` environment variable.
#[cfg(feature = "wifi")]
pub const WIFI_SOCKETS: usize = parse_usize(env!("ESP_HAL_AIR_WIFI_SOCKETS"));

#[cfg(feature = "wifi")]
pub(crate) struct WifiSlot {
    resources: embassy_net::StackResources<WIFI_SOCKETS>,
    pub(crate) controller: Option<
        AsyncMutex<CriticalSectionRawMutex, esp_radio::wifi::WifiController<'static>>,
    >,
    pub(crate) stack: Option<embassy_net::Stack<'static>>,
    pub(crate) want_connected: AtomicBool,
    pub(crate) config: crate::wifi::WifiConfig,
    pub(crate) ip_config: BlockingMutex<CriticalSectionRawMutex, RefCell<crate::wifi::IpConfig>>,
    pub(crate) active_sockets: AtomicUsize,
    pub(crate) extra_reserved_sockets: usize,
    pub(crate) is_ap: bool,
    pub(crate) mac_address: [u8; 6],
}

#[cfg(feature = "wifi")]
impl WifiSlot {
    pub(crate) fn ip_config(&self) -> crate::wifi::IpConfig {
        self.ip_config.lock(|c| *c.borrow())
    }

    pub(crate) fn set_ip_config(&self, ip_config: crate::wifi::IpConfig) {
        self.ip_config.lock(|c| *c.borrow_mut() = ip_config);
    }

    pub(crate) fn reserved_sockets(&self) -> usize {
        let base = match self.ip_config() {
            crate::wifi::IpConfig::Dhcp => 2,
            crate::wifi::IpConfig::Static(_) => 1,
        };
        base + self.extra_reserved_sockets
    }

    pub(crate) fn available_sockets(&self) -> usize {
        let used = self.reserved_sockets() + self.active_sockets.load(Ordering::Acquire);
        WIFI_SOCKETS.saturating_sub(used)
    }

    pub(crate) fn try_reserve_socket(&self) -> Result<()> {
        let reserved = self.reserved_sockets();
        self.active_sockets
            .fetch_update(Ordering::AcqRel, Ordering::Acquire, |cur| {
                if cur.saturating_add(reserved) < WIFI_SOCKETS {
                    Some(cur + 1)
                } else {
                    None
                }
            })
            .map(|_| ())
            .map_err(|_| Error::NetworkError)
    }

    pub(crate) fn release_socket(&self) {
        let prev = self.active_sockets.fetch_sub(1, Ordering::AcqRel);
        debug_assert!(prev > 0, "wifi user socket counter underflow");
    }
}

#[cfg(feature = "ble")]
pub(crate) const BLE_CONNS: usize = 2;
#[cfg(feature = "ble")]
pub(crate) const BLE_CHANNELS: usize = 2;
#[cfg(feature = "ble")]
pub(crate) const BLE_ADV_SETS: usize = 1;
#[cfg(feature = "ble")]
pub(crate) const BLE_HCI_SLOTS: usize = 10;
#[cfg(feature = "ble")]
pub(crate) const BLE_SCAN_QUEUE_CAP: usize = 12;

#[cfg(feature = "ble")]
pub(crate) type BleController = bt_hci::controller::ExternalController<
    esp_radio::ble::controller::BleConnector<'static>,
    BLE_HCI_SLOTS,
>;
#[cfg(feature = "ble")]
pub(crate) type BleStack =
    trouble_host::Stack<'static, BleController, trouble_host::prelude::DefaultPacketPool>;
#[cfg(feature = "ble")]
pub(crate) type BlePeripheral = trouble_host::peripheral::Peripheral<
    'static,
    BleController,
    trouble_host::prelude::DefaultPacketPool,
>;
#[cfg(feature = "ble")]
pub(crate) type BleCentral = trouble_host::central::Central<
    'static,
    BleController,
    trouble_host::prelude::DefaultPacketPool,
>;
#[cfg(feature = "ble")]
pub(crate) type BleAdvertiser = trouble_host::peripheral::Advertiser<
    'static,
    BleController,
    trouble_host::prelude::DefaultPacketPool,
>;

#[cfg(feature = "ble")]
pub(crate) struct BlePeripheralState {
    pub(crate) peripheral: BlePeripheral,
    pub(crate) advertiser: Option<BleAdvertiser>,
    pub(crate) adv_connectable: bool,
}

#[cfg(feature = "ble")]
pub(crate) struct BleCentralState {
    pub(crate) central: Option<BleCentral>,
}

#[cfg(feature = "ble")]
pub(crate) struct BleSlot {
    resources: trouble_host::HostResources<
        trouble_host::prelude::DefaultPacketPool,
        BLE_CONNS,
        BLE_CHANNELS,
        BLE_ADV_SETS,
    >,
    stack: core::mem::MaybeUninit<BleStack>,
    pub(crate) peripheral: Option<AsyncMutex<CriticalSectionRawMutex, BlePeripheralState>>,
    pub(crate) central: Option<AsyncMutex<CriticalSectionRawMutex, BleCentralState>>,
    pub(crate) accept_active: AtomicBool,
    pub(crate) scan_active: AtomicBool,
    pub(crate) scan_reports: embassy_sync::channel::Channel<
        CriticalSectionRawMutex,
        crate::ble::BleScanReport,
        BLE_SCAN_QUEUE_CAP,
    >,
    pub(crate) config: crate::ble::BleConfig,
}

#[repr(C)]
pub(crate) union RadioOverlay {
    uninit: (),
    #[cfg(feature = "wifi")]
    wifi: ManuallyDrop<WifiSlot>,
    #[cfg(feature = "ble")]
    ble: ManuallyDrop<BleSlot>,
}

struct OverlayCell(UnsafeCell<RadioOverlay>);

// SAFETY: `RadioOverlay` is initialized/dropped exclusively by `radio_supervisor` on Core 0.
// Shared access to initialized slot fields is strictly gated by Core-0 epoch-checked lease guards.
unsafe impl Sync for OverlayCell {}

static RADIO_OVERLAY: OverlayCell = OverlayCell(UnsafeCell::new(RadioOverlay { uninit: () }));

// --- Atomic state & lease helpers ---

#[inline]
pub(crate) fn radio_mode() -> RadioMode {
    unpack_state(RADIO_STATE.load(Ordering::Acquire)).0
}

#[inline]
pub(crate) fn radio_leases() -> u32 {
    unpack_state(RADIO_STATE.load(Ordering::Acquire)).1
}

#[inline]
pub(crate) fn radio_epoch() -> u32 {
    RADIO_EPOCH.load(Ordering::Acquire)
}

#[inline]
pub(crate) fn is_radio_token_active() -> bool {
    RADIO_TOKEN_ACTIVE.load(Ordering::Acquire)
}

#[inline]
pub(crate) fn set_radio_token_active(active: bool) {
    RADIO_TOKEN_ACTIVE.store(active, Ordering::Release);
}

fn bump_epoch() -> u32 {
    let prev = RADIO_EPOCH
        .fetch_update(Ordering::AcqRel, Ordering::Acquire, |cur| {
            Some(if cur == u32::MAX { 1 } else { cur + 1 })
        })
        .unwrap_or(1);
    if prev == u32::MAX { 1 } else { prev + 1 }
}

fn wake_drain_waiters() {
    DRAIN_WAKERS.lock(|w| w.borrow_mut().wake());
}

fn register_drain_waker(waker: &Waker) {
    DRAIN_WAKERS.lock(|w| w.borrow_mut().register(waker));
}

fn transition_to_draining_if_active() {
    let updated = RADIO_STATE.fetch_update(Ordering::AcqRel, Ordering::Acquire, |raw| {
        let (mode, leases) = unpack_state(raw);
        match mode {
            RadioMode::Wifi | RadioMode::Ble => Some(pack_state(RadioMode::Draining, leases)),
            RadioMode::Off | RadioMode::Draining => None,
        }
    });
    if updated.is_ok() {
        wake_drain_waiters();
    }
}

fn release_lease() {
    let prev = RADIO_STATE.fetch_sub(1, Ordering::AcqRel);
    let (_, prev_leases) = unpack_state(prev);
    debug_assert!(prev_leases > 0, "radio lease counter underflow");
    if prev_leases == 1 {
        LEASE_ZERO_WAKER.wake();
    }
}

/// Lease guard pinning `RadioOverlay::wifi` in memory for the duration of an operation.
#[cfg(feature = "wifi")]
pub struct WifiLease<'a> {
    _marker: PhantomData<&'a ()>,
    _not_send: PhantomData<*const ()>,
}

#[cfg(feature = "wifi")]
impl Drop for WifiLease<'_> {
    fn drop(&mut self) {
        release_lease();
    }
}

#[cfg(feature = "wifi")]
impl<'a> WifiLease<'a> {
    /// Returns the active `embassy-net` [`embassy_net::Stack`] bound to this lease's lifetime.
    ///
    /// Because the returned stack borrows from `self`, sockets created from it cannot outlive
    /// the lease, preventing use-after-free across Wi-Fi <-> BLE switches.
    pub fn stack(&self) -> embassy_net::Stack<'_> {
        // SAFETY: `WifiLease` guarantees `Cpu::ProCpu`, `mode == RadioMode::Wifi`, and `leases >= 1`,
        // so `RADIO_OVERLAY.wifi` is initialized and immovable for `'a`.
        let slot = unsafe { wifi_slot_ref() };
        slot.stack
            .expect("wifi stack initialized while WifiLease active")
    }

    pub(crate) fn slot(&self) -> &'a WifiSlot {
        // SAFETY: Same invariants as `stack()`.
        unsafe { wifi_slot_ref() }
    }

    /// Returns the active `embassy-net` [`embassy_net::Stack`] with `'static` lifetime.
    ///
    /// # Safety
    /// The caller must ensure that the returned `Stack` and every socket or query created from it
    /// are dropped strictly before `self` (`WifiLease`) is dropped (for example via Rust struct
    /// field declaration drop order or explicit `ManuallyDrop::drop` inside `Drop`).
    pub(crate) unsafe fn stack_static(&self) -> embassy_net::Stack<'static> {
        let slot = unsafe { wifi_slot_ref() };
        slot.stack
            .expect("wifi stack initialized while WifiLease active")
    }

    /// Returns a `'static` reference to [`WifiSlot`].
    ///
    /// # Safety
    /// Same invariants as [`Self::stack_static`].
    pub(crate) unsafe fn slot_static(&self) -> &'static WifiSlot {
        unsafe { wifi_slot_ref() }
    }
}

/// Lease guard pinning `RadioOverlay::ble` in memory for the duration of a BLE operation.
#[cfg(feature = "ble")]
pub(crate) struct BleLease<'a> {
    _marker: PhantomData<&'a ()>,
    _not_send: PhantomData<*const ()>,
}

#[cfg(feature = "ble")]
impl Drop for BleLease<'_> {
    fn drop(&mut self) {
        release_lease();
    }
}

#[cfg(feature = "ble")]
impl<'a> BleLease<'a> {
    pub(crate) fn slot(&self) -> &'a BleSlot {
        // SAFETY: `BleLease` guarantees `Cpu::ProCpu`, `mode == RadioMode::Ble`, and `leases >= 1`.
        unsafe { ble_slot_ref() }
    }

    /// # Safety
    /// Same invariants as [`BleLease::slot`]; the returned reference must not outlive `self`.
    pub(crate) unsafe fn stack_ref(&self) -> &'static BleStack {
        // SAFETY: `RADIO_OVERLAY.ble.stack` is initialized and pinned until Phase C (`leases == 0`).
        unsafe { (&*RADIO_OVERLAY.0.get()).ble.stack.assume_init_ref() }
    }
}

/// Acquire a `WifiLease` if `expected_epoch` is still the active Wi-Fi epoch on Core 0.
#[cfg(feature = "wifi")]
pub(crate) fn acquire_wifi_lease<'a>(expected_epoch: u32) -> Result<WifiLease<'a>> {
    if Cpu::current() != Cpu::ProCpu {
        return Err(Error::InvalidState);
    }
    if radio_epoch() != expected_epoch {
        return Err(Error::RadioStopped);
    }

    let res = RADIO_STATE.fetch_update(Ordering::AcqRel, Ordering::Acquire, |raw| {
        let (mode, leases) = unpack_state(raw);
        if mode != RadioMode::Wifi || leases >= LEASE_MASK {
            None
        } else {
            Some(pack_state(mode, leases + 1))
        }
    });

    if res.is_err() {
        return Err(Error::RadioStopped);
    }

    // Linearizability / ABA guard: re-verify epoch after incrementing lease count.
    if radio_epoch() != expected_epoch {
        release_lease();
        return Err(Error::RadioStopped);
    }

    Ok(WifiLease {
        _marker: PhantomData,
        _not_send: PhantomData,
    })
}

/// Acquire a `BleLease` if `expected_epoch` is still the active BLE epoch on Core 0.
#[cfg(feature = "ble")]
pub(crate) fn acquire_ble_lease<'a>(expected_epoch: u32) -> Result<BleLease<'a>> {
    if Cpu::current() != Cpu::ProCpu {
        return Err(Error::InvalidState);
    }
    if radio_epoch() != expected_epoch {
        return Err(Error::RadioStopped);
    }

    let res = RADIO_STATE.fetch_update(Ordering::AcqRel, Ordering::Acquire, |raw| {
        let (mode, leases) = unpack_state(raw);
        if mode != RadioMode::Ble || leases >= LEASE_MASK {
            None
        } else {
            Some(pack_state(mode, leases + 1))
        }
    });

    if res.is_err() {
        return Err(Error::RadioStopped);
    }

    if radio_epoch() != expected_epoch {
        release_lease();
        return Err(Error::RadioStopped);
    }

    Ok(BleLease {
        _marker: PhantomData,
        _not_send: PhantomData,
    })
}

/// Returns `true` iff `expected_epoch` is currently active in `required_mode`.
#[inline]
pub(crate) fn is_epoch_active_in(expected_epoch: u32, required_mode: RadioMode) -> bool {
    radio_mode() == required_mode && radio_epoch() == expected_epoch
}

/// Resolves as soon as `expected_epoch` is no longer active in `required_mode` (draining or stopped).
pub(crate) async fn wait_epoch_draining(expected_epoch: u32, required_mode: RadioMode) {
    poll_fn(|cx| {
        if !is_epoch_active_in(expected_epoch, required_mode) {
            return Poll::Ready(());
        }
        register_drain_waker(cx.waker());
        if !is_epoch_active_in(expected_epoch, required_mode) {
            Poll::Ready(())
        } else {
            Poll::Pending
        }
    })
    .await;
}

/// # Safety
/// Caller must hold an active [`WifiLease`] on Core 0 guaranteeing `RADIO_OVERLAY.wifi` is live.
#[cfg(feature = "wifi")]
unsafe fn wifi_slot_ref() -> &'static WifiSlot {
    unsafe { &(&*RADIO_OVERLAY.0.get()).wifi }
}

/// # Safety
/// Caller must hold an active [`BleLease`] on Core 0 guaranteeing `RADIO_OVERLAY.ble` is live.
#[cfg(feature = "ble")]
unsafe fn ble_slot_ref() -> &'static BleSlot {
    unsafe { &(&*RADIO_OVERLAY.0.get()).ble }
}

// --- Supervisor RPC & Drop Teardown Entrypoints ---

/// Trigger non-blocking background teardown when a session is dropped synchronously without `.stop().await`.
pub(crate) fn trigger_async_teardown(expected_epoch: u32) {
    if radio_epoch() != expected_epoch {
        return;
    }
    transition_to_draining_if_active();
    FORCE_TEARDOWN.store(true, Ordering::Release);
    SUPERVISOR_WAKER.wake();
}

fn signal_reply(req_id: u32, res: Result<()>) {
    INFLIGHT_REQ_ID.compare_exchange(req_id, 0, Ordering::AcqRel, Ordering::Acquire).ok();
    REPLY_SIGNAL.signal((req_id, res));
}

async fn settle_previous_inflight() {
    let inflight = INFLIGHT_REQ_ID.load(Ordering::Acquire);
    if inflight == 0 {
        return;
    }
    // If the cancelled command wasn't picked up by `radio_supervisor` yet, cancel it in place.
    if let Some((pending_id, _)) = CMD_SIGNAL.try_take()
        && pending_id == inflight
    {
        INFLIGHT_REQ_ID.store(0, Ordering::Release);
        return;
    }
    // Otherwise `radio_supervisor` already started executing `inflight`; await its completion.
    loop {
        let (done_id, _) = REPLY_SIGNAL.wait().await;
        if done_id == inflight {
            break;
        }
    }
}

async fn rpc_call(cmd: SupervisorCmd) -> Result<()> {
    settle_previous_inflight().await;

    let req_id = NEXT_REQ_ID
        .fetch_update(Ordering::AcqRel, Ordering::Acquire, |v| {
            Some(if v == u32::MAX { 1 } else { v + 1 })
        })
        .unwrap_or(1);

    REPLY_SIGNAL.reset();
    INFLIGHT_REQ_ID.store(req_id, Ordering::Release);
    CMD_SIGNAL.signal((req_id, cmd));

    loop {
        let (done_id, res) = REPLY_SIGNAL.wait().await;
        if done_id == req_id {
            return res;
        }
    }
}

async fn wait_supervisor_idle_inner(drain_timeout: Duration) -> Result<()> {
    settle_previous_inflight().await;
    if radio_mode() == RadioMode::Off && !FORCE_TEARDOWN.load(Ordering::Acquire) {
        return Ok(());
    }
    rpc_call(SupervisorCmd::Stop { drain_timeout }).await
}

pub(crate) async fn wait_for_idle(drain_timeout: Duration) -> Result<()> {
    let _op_guard = OP_MUTEX.lock().await;
    wait_supervisor_idle_inner(drain_timeout).await
}

#[cfg(feature = "wifi")]
pub(crate) async fn start_wifi_mode(
    config: crate::wifi::WifiConfig,
    pre_drain_timeout: Duration,
) -> Result<u32> {
    let _op_guard = OP_MUTEX.lock().await;
    wait_supervisor_idle_inner(pre_drain_timeout).await?;
    rpc_call(SupervisorCmd::StartWifi(config)).await?;
    Ok(radio_epoch())
}

#[cfg(feature = "wifi")]
pub(crate) async fn start_ap_mode(
    config: crate::wifi::ApConfig,
    pre_drain_timeout: Duration,
) -> Result<u32> {
    config.validate()?;
    let _op_guard = OP_MUTEX.lock().await;
    wait_supervisor_idle_inner(pre_drain_timeout).await?;
    rpc_call(SupervisorCmd::StartAp(alloc::boxed::Box::new(config))).await?;
    Ok(radio_epoch())
}

#[cfg(feature = "ble")]
pub(crate) async fn start_ble_mode(
    config: crate::ble::BleConfig,
    pre_drain_timeout: Duration,
) -> Result<u32> {
    let _op_guard = OP_MUTEX.lock().await;
    wait_supervisor_idle_inner(pre_drain_timeout).await?;
    rpc_call(SupervisorCmd::StartBle(config)).await?;
    Ok(radio_epoch())
}

pub(crate) async fn stop_active_mode(expected_epoch: u32, drain_timeout: Duration) -> Result<()> {
    let _op_guard = OP_MUTEX.lock().await;
    settle_previous_inflight().await;
    if radio_epoch() != expected_epoch || radio_mode() == RadioMode::Off {
        return Ok(());
    }
    transition_to_draining_if_active();
    rpc_call(SupervisorCmd::Stop { drain_timeout }).await
}

// --- Supervisor internal async helpers ---

async fn wait_force_teardown() {
    poll_fn(|cx| {
        if FORCE_TEARDOWN.load(Ordering::Acquire) {
            return Poll::Ready(());
        }
        SUPERVISOR_WAKER.register(cx.waker());
        if FORCE_TEARDOWN.load(Ordering::Acquire) {
            Poll::Ready(())
        } else {
            Poll::Pending
        }
    })
    .await;
}

async fn wait_leases_zero() {
    poll_fn(|cx| {
        if radio_leases() == 0 {
            return Poll::Ready(());
        }
        LEASE_ZERO_WAKER.register(cx.waker());
        if radio_leases() == 0 {
            Poll::Ready(())
        } else {
            Poll::Pending
        }
    })
    .await;
}

#[cfg(any(feature = "wifi", feature = "ble"))]
fn snapshot_phy_cal(has_phy_cal: &mut bool) {
    // SAFETY: `PHY_CAL_BACKUP` is exclusively accessed by the single `radio_supervisor` task.
    let buf = unsafe { &mut *PHY_CAL_BACKUP.0.get() };
    esp_radio::phy_calibration_data(buf);
    *has_phy_cal = true;
}

#[cfg(any(feature = "wifi", feature = "ble"))]
fn restore_phy_cal(has_phy_cal: bool) {
    if has_phy_cal {
        // SAFETY: `PHY_CAL_BACKUP` is exclusively accessed by the single `radio_supervisor` task.
        let buf = unsafe { &*PHY_CAL_BACKUP.0.get() };
        esp_radio::set_phy_calibration_data(buf);
    }
}

#[cfg(feature = "wifi")]
async fn auto_reconnect_loop(
    enabled: bool,
    connect_timeout: Duration,
    want_connected: &AtomicBool,
    controller: &Option<
        AsyncMutex<CriticalSectionRawMutex, esp_radio::wifi::WifiController<'static>>,
    >,
) -> ! {
    if !enabled {
        core::future::pending().await
    }
    loop {
        Timer::after(Duration::from_secs(2)).await;
        if want_connected.load(Ordering::Acquire)
            && let Some(ctrl_mutex) = controller.as_ref()
            && let Ok(mut ctrl) = ctrl_mutex.try_lock()
            && !ctrl.is_connected()
        {
            let _ = select(ctrl.connect_async(), Timer::after(connect_timeout)).await;
        }
    }
}

#[cfg(feature = "wifi")]
async fn run_wifi_session(req_id: u32, config: crate::wifi::WifiConfig, has_phy_cal: &mut bool) {
    restore_phy_cal(*has_phy_cal);

    let mut ctrl_cfg = esp_radio::wifi::ControllerConfig::default()
        .with_country_info(esp_radio::wifi::CountryInfo::from(config.country_code));
    ctrl_cfg = ctrl_cfg.with_initial_config(esp_radio::wifi::Config::Station(
        esp_radio::wifi::sta::StationConfig::default(),
    ));

    // SAFETY: `radio_supervisor` guarantees mutual exclusion via `RadioMode::Off` and `leases == 0`.
    let wifi_peri = unsafe { esp_hal::peripherals::WIFI::steal() };
    let (mut controller, interfaces) = match esp_radio::wifi::new(wifi_peri, ctrl_cfg) {
        Ok(res) => res,
        Err(err) => {
            log::error!("esp_radio::wifi::new failed: {:?}", err);
            let _ = radio_heap::reset_if_empty();
            signal_reply(req_id, Err(Error::InitFailed));
            return;
        }
    };

    if let Err(err) = controller.set_power_saving(config.power_save.into_esp()) {
        log::warn!("failed to set Wi-Fi power saving mode: {:?}", err);
    }

    let rng = esp_hal::rng::Rng::new();
    let seed = (rng.random() as u64) | ((rng.random() as u64) << 32);

    let sta_mac = interfaces.station.mac_address();

    // SAFETY: `radio_supervisor` exclusively owns `RADIO_OVERLAY` while `mode == Off`.
    let slot = unsafe {
        let overlay = &mut *RADIO_OVERLAY.0.get();
        overlay.wifi = ManuallyDrop::new(WifiSlot {
            resources: embassy_net::StackResources::new(),
            controller: None,
            stack: None,
            want_connected: AtomicBool::new(false),
            config,
            ip_config: BlockingMutex::new(RefCell::new(config.ip_config)),
            active_sockets: AtomicUsize::new(0),
            extra_reserved_sockets: 0,
            is_ap: false,
            mac_address: sta_mac,
        });
        &mut *overlay.wifi
    };

    let (stack, mut runner) = embassy_net::new(
        interfaces.station,
        config.ip_config.into_embassy_config(),
        &mut slot.resources,
        seed,
    );
    slot.controller = Some(AsyncMutex::new(controller));
    slot.stack = Some(stack);

    let _epoch = bump_epoch();
    RADIO_STATE.store(pack_state(RadioMode::Wifi, 0), Ordering::Release);
    signal_reply(req_id, Ok(()));

    // Phase A: Run network stack until Stop command or synchronous Drop (`FORCE_TEARDOWN`).
    let mut stop_reply_id: Option<u32> = None;
    let mut drain_timeout = config.drain_timeout;

    loop {
        match select4(
            runner.run(),
            CMD_SIGNAL.wait(),
            wait_force_teardown(),
            auto_reconnect_loop(
                config.auto_reconnect,
                config.connect_timeout,
                &slot.want_connected,
                &slot.controller,
            ),
        )
        .await
        {
            Either4::First(_) => unreachable!("embassy_net::Runner::run never returns"),
            Either4::Second((cmd_id, cmd)) => match cmd {
                SupervisorCmd::Stop { drain_timeout: t } => {
                    drain_timeout = t;
                    stop_reply_id = Some(cmd_id);
                    break;
                }
                #[cfg(feature = "wifi")]
                SupervisorCmd::StartWifi(_) | SupervisorCmd::StartAp(_) => {
                    signal_reply(cmd_id, Err(Error::Busy));
                }
                #[cfg(feature = "ble")]
                SupervisorCmd::StartBle(_) => {
                    signal_reply(cmd_id, Err(Error::Busy));
                }
            },
            Either4::Third(()) => {
                break;
            }
            Either4::Fourth(never) => match never {},
        }
    }

    finish_wifi_session(runner, stop_reply_id, drain_timeout, has_phy_cal).await;
}

#[cfg(feature = "wifi")]
async fn run_ap_session(req_id: u32, config: crate::wifi::ApConfig, has_phy_cal: &mut bool) {
    if let Err(err) = config.validate() {
        signal_reply(req_id, Err(err));
        return;
    }

    restore_phy_cal(*has_phy_cal);

    let ctrl_cfg = esp_radio::wifi::ControllerConfig::default()
        .with_country_info(esp_radio::wifi::CountryInfo::from(config.country_code))
        .with_initial_config(esp_radio::wifi::Config::AccessPoint(
            config.to_esp_ap_config(),
        ));

    // SAFETY: `radio_supervisor` guarantees mutual exclusion via `RadioMode::Off` and `leases == 0`.
    let wifi_peri = unsafe { esp_hal::peripherals::WIFI::steal() };
    let (mut controller, interfaces) = match esp_radio::wifi::new(wifi_peri, ctrl_cfg) {
        Ok(res) => res,
        Err(err) => {
            log::error!("esp_radio::wifi::new (SoftAP) failed: {:?}", err);
            let _ = radio_heap::reset_if_empty();
            signal_reply(req_id, Err(Error::SoftApFailed));
            return;
        }
    };

    if let Err(err) = controller.set_power_saving(config.power_save.into_esp()) {
        log::warn!("failed to set SoftAP power saving mode: {:?}", err);
    }

    let rng = esp_hal::rng::Rng::new();
    let seed = (rng.random() as u64) | ((rng.random() as u64) << 32);
    let ap_mac = interfaces.access_point.mac_address();
    let extra_reserved = config.extra_reserved_sockets();
    let static_ip_cfg = config.ip_config;
    let ap_ip = static_ip_cfg.address.address();
    #[cfg_attr(not(feature = "dhcp-server"), allow(unused_variables))]
    let prefix_len = static_ip_cfg.address.prefix_len();
    let slot_sta_cfg = crate::wifi::WifiConfig {
        country_code: config.country_code,
        power_save: config.power_save,
        ip_config: crate::wifi::IpConfig::Static(static_ip_cfg),
        drain_timeout: config.drain_timeout,
        ..Default::default()
    };

    // SAFETY: `radio_supervisor` exclusively owns `RADIO_OVERLAY` while `mode == Off`.
    let slot = unsafe {
        let overlay = &mut *RADIO_OVERLAY.0.get();
        overlay.wifi = ManuallyDrop::new(WifiSlot {
            resources: embassy_net::StackResources::new(),
            controller: None,
            stack: None,
            want_connected: AtomicBool::new(false),
            config: slot_sta_cfg,
            ip_config: BlockingMutex::new(RefCell::new(crate::wifi::IpConfig::Static(
                static_ip_cfg,
            ))),
            active_sockets: AtomicUsize::new(0),
            extra_reserved_sockets: extra_reserved,
            is_ap: true,
            mac_address: ap_mac,
        });
        &mut *overlay.wifi
    };

    let (stack, mut runner) = embassy_net::new(
        interfaces.access_point,
        embassy_net::Config::ipv4_static(static_ip_cfg.into_embassy()),
        &mut slot.resources,
        seed,
    );
    slot.controller = Some(AsyncMutex::new(controller));
    slot.stack = Some(stack);

    let _epoch = bump_epoch();
    RADIO_STATE.store(pack_state(RadioMode::Wifi, 0), Ordering::Release);
    signal_reply(req_id, Ok(()));

    // Phase A: Run network stack + optional integrated DHCP/Captive-DNS services.
    let mut stop_reply_id: Option<u32> = None;
    let mut drain_timeout = config.drain_timeout;

    #[cfg(feature = "dhcp-server")]
    let dhcp_cfg = config.dhcp_server;
    let dns_cfg = config.captive_dns;

    let dhcp_fut = async {
        #[cfg(feature = "dhcp-server")]
        if let Some(cfg) = dhcp_cfg {
            stack.wait_config_up().await;
            crate::wifi::dhcp_server::run_dhcp_server_on_stack(stack, ap_ip, prefix_len, cfg).await
        }
        core::future::pending::<core::convert::Infallible>().await
    };

    let dns_fut = async {
        if let Some(cfg) = dns_cfg {
            stack.wait_config_up().await;
            crate::wifi::captive_dns::run_captive_dns_on_stack(stack, ap_ip, cfg).await
        }
        core::future::pending::<core::convert::Infallible>().await
    };

    let mut services_fut = core::pin::pin!(select(dhcp_fut, dns_fut));

    loop {
        match select4(
            runner.run(),
            CMD_SIGNAL.wait(),
            wait_force_teardown(),
            services_fut.as_mut(),
        )
        .await
        {
            Either4::First(_) => unreachable!("embassy_net::Runner::run never returns"),
            Either4::Second((cmd_id, cmd)) => match cmd {
                SupervisorCmd::Stop { drain_timeout: t } => {
                    drain_timeout = t;
                    stop_reply_id = Some(cmd_id);
                    break;
                }
                #[cfg(feature = "wifi")]
                SupervisorCmd::StartWifi(_) | SupervisorCmd::StartAp(_) => {
                    signal_reply(cmd_id, Err(Error::Busy));
                }
                #[cfg(feature = "ble")]
                SupervisorCmd::StartBle(_) => {
                    signal_reply(cmd_id, Err(Error::Busy));
                }
            },
            Either4::Third(()) => {
                break;
            }
            Either4::Fourth(Either::First(never) | Either::Second(never)) => match never {},
        }
    }

    // Explicitly drop internal SoftAP services (and their UDP sockets) before Phase B draining.
    #[allow(clippy::drop_non_drop)]
    drop(services_fut);

    finish_wifi_session(runner, stop_reply_id, drain_timeout, has_phy_cal).await;
}

#[cfg(feature = "wifi")]
async fn finish_wifi_session(
    mut runner: embassy_net::Runner<'static, esp_radio::wifi::Interface<'static>>,
    mut stop_reply_id: Option<u32>,
    drain_timeout: Duration,
    has_phy_cal: &mut bool,
) {
    // Phase B: Draining — wake all awaiting handles and keep `runner.run()` alive until `leases == 0`.
    transition_to_draining_if_active();

    if let Some(cmd_id) = stop_reply_id {
        match select(
            runner.run(),
            select(wait_leases_zero(), Timer::after(drain_timeout)),
        )
        .await
        {
            Either::First(_) => unreachable!(),
            Either::Second(Either::First(())) => {}
            Either::Second(Either::Second(())) => {
                let leaked = radio_leases();
                if leaked > 0 {
                    FORCE_TEARDOWN.store(true, Ordering::Release);
                    signal_reply(cmd_id, Err(Error::LeakedHandles(leaked)));
                    stop_reply_id = None;
                }
            }
        }
    }

    while radio_leases() > 0 {
        match select3(runner.run(), wait_leases_zero(), CMD_SIGNAL.wait()).await {
            Either3::First(_) => unreachable!(),
            Either3::Second(()) => break,
            Either3::Third((cmd_id, cmd)) => match cmd {
                SupervisorCmd::Stop { drain_timeout: t } => {
                    match select(runner.run(), select(wait_leases_zero(), Timer::after(t))).await {
                        Either::First(_) => unreachable!(),
                        Either::Second(Either::First(())) => {
                            stop_reply_id = Some(cmd_id);
                            break;
                        }
                        Either::Second(Either::Second(())) => {
                            let leaked = radio_leases();
                            if leaked == 0 {
                                stop_reply_id = Some(cmd_id);
                                break;
                            }
                            signal_reply(cmd_id, Err(Error::LeakedHandles(leaked)));
                        }
                    }
                }
                #[cfg(feature = "wifi")]
                SupervisorCmd::StartWifi(_) | SupervisorCmd::StartAp(_) => {
                    signal_reply(cmd_id, Err(Error::LeakedHandles(radio_leases())));
                }
                #[cfg(feature = "ble")]
                SupervisorCmd::StartBle(_) => {
                    signal_reply(cmd_id, Err(Error::LeakedHandles(radio_leases())));
                }
            },
        }
    }

    // Phase C: `leases == 0`. Tear down in strict reverse lifetime order:
    // 1) `runner` ends its borrow & drops `WifiDevice`, 2) `stack` & `controller` (`esp_wifi_deinit`), 3) `WifiSlot`.
    #[allow(clippy::drop_non_drop)]
    drop(runner);
    unsafe {
        let overlay = &mut *RADIO_OVERLAY.0.get();
        overlay.wifi.stack = None;
        overlay.wifi.controller = None;
        ManuallyDrop::drop(&mut overlay.wifi);
        overlay.uninit = ();
    }

    snapshot_phy_cal(has_phy_cal);

    // Yield briefly so `esp-rtos` can reap any self-deleting radio threads before Zone B reset.
    Timer::after_millis(2).await;

    if let Err(live) = radio_heap::reset_if_empty() {
        log::warn!(
            "Zone B radio heap not reset after Wi-Fi stop: {} live alloc(s)",
            live
        );
    }

    bump_epoch();
    FORCE_TEARDOWN.store(false, Ordering::Release);
    RADIO_STATE.store(pack_state(RadioMode::Off, 0), Ordering::Release);

    if let Some(cmd_id) = stop_reply_id {
        signal_reply(cmd_id, Ok(()));
    }
}

#[cfg(feature = "ble")]
struct BleHostEventHandler<'a> {
    scan_active: &'a AtomicBool,
    scan_reports: &'a embassy_sync::channel::Channel<
        CriticalSectionRawMutex,
        crate::ble::BleScanReport,
        BLE_SCAN_QUEUE_CAP,
    >,
}

#[cfg(feature = "ble")]
impl trouble_host::prelude::EventHandler for BleHostEventHandler<'_> {
    fn on_adv_reports(&self, reports: trouble_host::scan::LeAdvReportsIter) {
        if !self.scan_active.load(Ordering::Acquire) {
            return;
        }
        for report in reports.flatten() {
            let _ = self
                .scan_reports
                .try_send(crate::ble::BleScanReport::from_hci(&report));
        }
    }
}

#[cfg(feature = "ble")]
async fn wait_ble_drain(
    runner: &mut trouble_host::prelude::Runner<
        '_,
        BleController,
        trouble_host::prelude::DefaultPacketPool,
    >,
    event_handler: &BleHostEventHandler<'_>,
    runner_alive: &mut bool,
    timeout: Duration,
) -> bool {
    let deadline = Instant::now() + timeout;
    loop {
        if radio_leases() == 0 {
            return false;
        }
        let wait_fut = select(wait_leases_zero(), Timer::at(deadline));
        if *runner_alive {
            match select(runner.run_with_handler(event_handler), wait_fut).await {
                Either::First(res) => {
                    if let Err(err) = res {
                        log::warn!("trouble_host runner stopped during drain: {:?}", err);
                    }
                    *runner_alive = false;
                }
                Either::Second(Either::First(())) => return false,
                Either::Second(Either::Second(())) => return true,
            }
        } else {
            return matches!(wait_fut.await, Either::Second(()));
        }
    }
}

#[cfg(feature = "ble")]
async fn run_ble_session(req_id: u32, config: crate::ble::BleConfig, has_phy_cal: &mut bool) {
    restore_phy_cal(*has_phy_cal);

    // SAFETY: `radio_supervisor` guarantees mutual exclusion via `RadioMode::Off` and `leases == 0`.
    let bt_peri = unsafe { esp_hal::peripherals::BT::steal() };
    let connector = match esp_radio::ble::controller::BleConnector::new(
        bt_peri,
        esp_radio::ble::Config::default(),
    ) {
        Ok(c) => c,
        Err(err) => {
            log::error!("esp_radio::ble::BleConnector::new failed: {:?}", err);
            let _ = radio_heap::reset_if_empty();
            signal_reply(req_id, Err(Error::InitFailed));
            return;
        }
    };

    let controller: BleController = bt_hci::controller::ExternalController::new(connector);

    // SAFETY: `radio_supervisor` exclusively owns `RADIO_OVERLAY` while `mode == Off`.
    let slot = unsafe {
        let overlay = &mut *RADIO_OVERLAY.0.get();
        overlay.ble = ManuallyDrop::new(BleSlot {
            resources: trouble_host::HostResources::new(),
            stack: core::mem::MaybeUninit::uninit(),
            peripheral: None,
            central: None,
            accept_active: AtomicBool::new(false),
            scan_active: AtomicBool::new(false),
            scan_reports: embassy_sync::channel::Channel::new(),
            config,
        });
        &mut *overlay.ble
    };

    let mut stack = trouble_host::new(controller, &mut slot.resources);
    if let Some(addr) = config.random_address {
        stack = stack.set_random_address(trouble_host::Address::random(addr));
    }
    slot.stack.write(stack);
    // SAFETY: `slot.stack` was just initialized and stays pinned in `RADIO_OVERLAY` until Phase C.
    let stack_ref: &'static BleStack = unsafe { slot.stack.assume_init_ref() };
    let host = stack_ref.build();
    slot.peripheral = Some(AsyncMutex::new(BlePeripheralState {
        peripheral: host.peripheral,
        advertiser: None,
        adv_connectable: false,
    }));
    slot.central = Some(AsyncMutex::new(BleCentralState {
        central: Some(host.central),
    }));
    let mut runner = host.runner;
    let event_handler = BleHostEventHandler {
        scan_active: &slot.scan_active,
        scan_reports: &slot.scan_reports,
    };

    let _epoch = bump_epoch();
    RADIO_STATE.store(pack_state(RadioMode::Ble, 0), Ordering::Release);
    signal_reply(req_id, Ok(()));

    // Phase A: Drive `trouble_host::Runner` until Stop command, synchronous Drop, or runner exit.
    let mut stop_reply_id: Option<u32> = None;
    let mut drain_timeout = config.drain_timeout;
    let mut runner_alive = true;

    loop {
        match select3(
            runner.run_with_handler(&event_handler),
            CMD_SIGNAL.wait(),
            wait_force_teardown(),
        )
        .await
        {
            Either3::First(res) => {
                if let Err(err) = res {
                    log::error!("trouble_host runner exited with error: {:?}", err);
                }
                runner_alive = false;
                break;
            }
            Either3::Second((cmd_id, cmd)) => match cmd {
                SupervisorCmd::Stop { drain_timeout: t } => {
                    drain_timeout = t;
                    stop_reply_id = Some(cmd_id);
                    break;
                }
                #[cfg(feature = "wifi")]
                SupervisorCmd::StartWifi(_) | SupervisorCmd::StartAp(_) => {
                    signal_reply(cmd_id, Err(Error::Busy));
                }
                #[cfg(feature = "ble")]
                SupervisorCmd::StartBle(_) => {
                    signal_reply(cmd_id, Err(Error::Busy));
                }
            },
            Either3::Third(()) => {
                break;
            }
        }
    }

    // Phase B: Draining — wake all awaiting handles and wait for `leases == 0`.
    transition_to_draining_if_active();

    if let Some(cmd_id) = stop_reply_id {
        let timed_out =
            wait_ble_drain(&mut runner, &event_handler, &mut runner_alive, drain_timeout).await;
        if timed_out && radio_leases() > 0 {
            let leaked = radio_leases();
            FORCE_TEARDOWN.store(true, Ordering::Release);
            signal_reply(cmd_id, Err(Error::LeakedHandles(leaked)));
            stop_reply_id = None;
        }
    }

    while radio_leases() > 0 {
        if runner_alive {
            match select3(
                runner.run_with_handler(&event_handler),
                wait_leases_zero(),
                CMD_SIGNAL.wait(),
            )
            .await
            {
                Either3::First(_) => {
                    runner_alive = false;
                }
                Either3::Second(()) => break,
                Either3::Third((cmd_id, cmd)) => match cmd {
                    SupervisorCmd::Stop { drain_timeout: t } => {
                        let timed_out =
                            wait_ble_drain(&mut runner, &event_handler, &mut runner_alive, t).await;
                        let leaked = radio_leases();
                        if !timed_out || leaked == 0 {
                            stop_reply_id = Some(cmd_id);
                            break;
                        }
                        signal_reply(cmd_id, Err(Error::LeakedHandles(leaked)));
                    }
                    #[cfg(feature = "wifi")]
                    SupervisorCmd::StartWifi(_) | SupervisorCmd::StartAp(_) => {
                        signal_reply(cmd_id, Err(Error::LeakedHandles(radio_leases())));
                    }
                    #[cfg(feature = "ble")]
                    SupervisorCmd::StartBle(_) => {
                        signal_reply(cmd_id, Err(Error::LeakedHandles(radio_leases())));
                    }
                },
            }
        } else {
            match select(wait_leases_zero(), CMD_SIGNAL.wait()).await {
                Either::First(()) => break,
                Either::Second((cmd_id, cmd)) => match cmd {
                    SupervisorCmd::Stop { drain_timeout: t } => {
                        let timed_out =
                            wait_ble_drain(&mut runner, &event_handler, &mut runner_alive, t).await;
                        let leaked = radio_leases();
                        if !timed_out || leaked == 0 {
                            stop_reply_id = Some(cmd_id);
                            break;
                        }
                        signal_reply(cmd_id, Err(Error::LeakedHandles(leaked)));
                    }
                    #[cfg(feature = "wifi")]
                    SupervisorCmd::StartWifi(_) | SupervisorCmd::StartAp(_) => {
                        signal_reply(cmd_id, Err(Error::LeakedHandles(radio_leases())));
                    }
                    #[cfg(feature = "ble")]
                    SupervisorCmd::StartBle(_) => {
                        signal_reply(cmd_id, Err(Error::LeakedHandles(radio_leases())));
                    }
                },
            }
        }
    }

    // Phase C: `leases == 0`. Tear down in strict reverse lifetime order:
    // 1) `runner` & `event_handler` end borrows, 2) `peripheral` & `central`, 3) `stack` (`ble_deinit`), 4) `BleSlot`.
    #[allow(clippy::drop_non_drop)]
    drop(runner);
    #[allow(clippy::drop_non_drop)]
    drop(event_handler);
    unsafe {
        let overlay = &mut *RADIO_OVERLAY.0.get();
        overlay.ble.scan_active.store(false, Ordering::Release);
        overlay.ble.peripheral = None;
        overlay.ble.central = None;
        overlay.ble.stack.assume_init_drop();
        ManuallyDrop::drop(&mut overlay.ble);
        overlay.uninit = ();
    }

    // Drain any unread HCI packets left in `esp-radio`'s static RX queue so Zone A `Box<[u8]>` buffers are freed.
    let mut drain_buf = [0u8; 260];
    while esp_radio::ble::have_hci_read_data() {
        let _ = esp_radio::ble::read_hci(&mut drain_buf);
    }

    snapshot_phy_cal(has_phy_cal);

    Timer::after_millis(2).await;

    if let Err(live) = radio_heap::reset_if_empty() {
        log::warn!(
            "Zone B radio heap not reset after BLE stop: {} live alloc(s)",
            live
        );
    }

    bump_epoch();
    FORCE_TEARDOWN.store(false, Ordering::Release);
    RADIO_STATE.store(pack_state(RadioMode::Off, 0), Ordering::Release);

    if let Some(cmd_id) = stop_reply_id {
        signal_reply(cmd_id, Ok(()));
    }
}

/// Persistent radio supervisor task owning [`RADIO_OVERLAY`]. Spawned once by `esp_hal_air::init`.
#[embassy_executor::task]
pub(crate) async fn radio_supervisor() {
    #[cfg(any(feature = "wifi", feature = "ble"))]
    let mut has_phy_cal = false;

    loop {
        FORCE_TEARDOWN.store(false, Ordering::Release);
        let (req_id, cmd) = CMD_SIGNAL.wait().await;
        match cmd {
            #[cfg(feature = "wifi")]
            SupervisorCmd::StartWifi(config) => {
                run_wifi_session(req_id, config, &mut has_phy_cal).await;
            }
            #[cfg(feature = "wifi")]
            SupervisorCmd::StartAp(config) => {
                run_ap_session(req_id, *config, &mut has_phy_cal).await;
            }
            #[cfg(feature = "ble")]
            SupervisorCmd::StartBle(config) => {
                run_ble_session(req_id, config, &mut has_phy_cal).await;
            }
            SupervisorCmd::Stop { .. } => {
                signal_reply(req_id, Ok(()));
            }
        }
    }
}
