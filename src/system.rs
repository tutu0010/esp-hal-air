//! System initialization, clock & dual-zone heap setup, `esp-rtos` startup,
//! optional Core 1 management, safe [`Board`] peripheral partitioning, and [`Radio`] lifecycle APIs.

use core::{
    marker::PhantomData,
    sync::atomic::{AtomicU8, Ordering},
};
#[cfg(multi_core)]
use core::mem::ManuallyDrop;

use embassy_executor::Spawner;
use embassy_time::Duration;
#[cfg(multi_core)]
use esp_hal::system::{AppCoreGuard, CpuControl, Stack};
use esp_hal::{peripherals::Peripherals, system::Cpu, timer::timg::TimerGroup};

use crate::{
    Error, Result,
    chip::chip_info,
    overlay::{self, RadioMode},
    radio_heap,
};

const STATE_UNINIT: u8 = 0;
const STATE_INITING: u8 = 1;
const STATE_READY: u8 = 2;

static INIT_STATE: AtomicU8 = AtomicU8::new(STATE_UNINIT);

pub use esp_hal::clock::CpuClock;

/// Configuration options for [`init`] and [`init_with_peripherals`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RadioConfig {
    /// Total bytes reserved from the reclaimed internal RAM region (`dram2_seg`).
    ///
    /// When `quarantined-radio-heap` is enabled, `radio_heap_bytes` is carved from this pool for
    /// Zone B and the remainder is added to Zone A (global user heap).
    pub reclaimed_heap_bytes: usize,
    /// Size of the primary internal DRAM heap region in `dram_seg` for Zone A.
    pub primary_heap_bytes: usize,
    /// Size of the quarantined Zone B radio heap in bytes (when `quarantined-radio-heap` is enabled).
    pub radio_heap_bytes: usize,
    /// Default grace period for cooperative handle-lease draining during `stop()` / switching.
    pub stop_drain_timeout: Duration,
    /// CPU clock frequency configured by [`init`] (default: `CpuClock::max()`).
    pub cpu_clock: CpuClock,
}

impl Default for RadioConfig {
    fn default() -> Self {
        let info = chip_info();
        Self {
            reclaimed_heap_bytes: info.max_reclaimed_bytes,
            primary_heap_bytes: info.default_primary_heap_bytes,
            radio_heap_bytes: info.default_radio_heap_bytes,
            stop_drain_timeout: Duration::from_millis(250),
            cpu_clock: CpuClock::max(),
        }
    }
}

struct SystemOwned {
    timg0: esp_hal::peripherals::TIMG0<'static>,
    sw_interrupt: esp_hal::peripherals::SW_INTERRUPT<'static>,
}

macro_rules! define_board_munch {
    (@emit [$(($field:ident, $ty:ident))*]) => {
        /// Safe chip-specific board peripherals returned by [`init`] and [`init_with_peripherals`].
        ///
        /// Intentionally excludes `WIFI`, `BT`, `TIMG0`, `SW_INTERRUPT`, and (on multi-core chips)
        /// `CPU_CTRL` so user code cannot alias peripherals owned by `esp-rtos`, the radio
        /// supervisor, or `Core1`.
        #[non_exhaustive]
        pub struct Board {
            $(
                /// Board peripheral handle.
                pub $field: esp_hal::peripherals::$ty<'static>,
            )*
            /// Handle for spawning workloads onto Core 1 (available on dual-core chips).
            #[cfg(multi_core)]
            pub core1: Core1,
        }

        impl Board {
            fn partition(peripherals: Peripherals) -> (SystemOwned, Self) {
                #[allow(non_snake_case)]
                let Peripherals {
                    WIFI: _,
                    BT: _,
                    TIMG0,
                    SW_INTERRUPT,
                    #[cfg(multi_core)]
                    CPU_CTRL,
                    $( $ty, )*
                    ..
                } = peripherals;

                let owned = SystemOwned {
                    timg0: TIMG0,
                    sw_interrupt: SW_INTERRUPT,
                };
                let board = Self {
                    $( $field: $ty, )*
                    #[cfg(multi_core)]
                    core1: Core1 {
                        cpu_control: CpuControl::new(CPU_CTRL),
                    },
                };
                (owned, board)
            }
        }
    };

    // Skip system/radio-owned singletons.
    (@munch [$($acc:tt)*] WIFI, $($rest:tt)*) => {
        define_board_munch!(@munch [$($acc)*] $($rest)*);
    };
    (@munch [$($acc:tt)*] BT, $($rest:tt)*) => {
        define_board_munch!(@munch [$($acc)*] $($rest)*);
    };
    (@munch [$($acc:tt)*] TIMG0, $($rest:tt)*) => {
        define_board_munch!(@munch [$($acc)*] $($rest)*);
    };
    (@munch [$($acc:tt)*] SW_INTERRUPT, $($rest:tt)*) => {
        define_board_munch!(@munch [$($acc)*] $($rest)*);
    };
    (@munch [$($acc:tt)*] CPU_CTRL, $($rest:tt)*) => {
        define_board_munch!(@munch [$($acc)*] $($rest)*);
    };

    // Keep all remaining user-usable singletons with lowercase field names.
    (@munch [$($acc:tt)*] $name:ident, $($rest:tt)*) => {
        paste::paste! {
            define_board_munch!(@munch [$($acc)* ([<$name:lower>], $name)] $($rest)*);
        }
    };

    (@munch [$($acc:tt)*]) => {
        define_board_munch!(@emit [$($acc)*]);
    };
}

esp_metadata_generated::for_each_peripheral! {
    (singletons $( ($name:ident $(($unstable:ident))?) ),*) => {
        define_board_munch!(@munch [] $( $name, )*);
    };
}

/// Guard keeping Core 1 (APP CPU) running; dropping it parks Core 1.
#[cfg(multi_core)]
#[must_use = "Dropping Core1Guard parks Core 1; call `.detach()` if it should run indefinitely"]
pub struct Core1Guard(ManuallyDrop<AppCoreGuard<'static>>);

#[cfg(multi_core)]
impl Core1Guard {
    /// Detach Core 1 so it continues running after the guard is consumed.
    pub fn detach(self) {
        let _ = ManuallyDrop::new(self);
    }
}

#[cfg(multi_core)]
impl Drop for Core1Guard {
    fn drop(&mut self) {
        // SAFETY: `self.0` is dropped exactly once here unless detached via `ManuallyDrop::new(self)`.
        unsafe { ManuallyDrop::drop(&mut self.0) };
    }
}

/// Stack buffer type for [`Core1`] (`16`-byte aligned, default `4096` bytes).
///
/// Pair with [`static_cell::StaticCell`] and [`Core1::spawn_static`] (or [`Core1::spawn`])
/// for safe dual-core startup without `static mut` or `unsafe`.
#[cfg(multi_core)]
pub type Core1Stack<const SIZE: usize = 4096> = Stack<SIZE>;

/// Handle owning Core 1 (`CPU_CTRL`) for running secondary workloads on dual-core chips.
#[cfg(multi_core)]
pub struct Core1 {
    cpu_control: CpuControl<'static>,
}

#[cfg(multi_core)]
impl Core1 {
    /// Returns `true` if Core 1 (`AppCpu`) is currently running.
    pub fn is_running() -> bool {
        esp_hal::system::is_running(Cpu::AppCpu)
    }

    /// Start executing `entry` on Core 1 using the provided static stack.
    pub fn spawn<const STACK_SIZE: usize, F>(
        mut self,
        stack: &'static mut Core1Stack<STACK_SIZE>,
        entry: F,
    ) -> Result<Core1Guard>
    where
        F: FnOnce() + Send + 'static,
    {
        let guard = self
            .cpu_control
            .start_app_core(stack, entry)
            .map_err(|_| Error::Busy)?;
        Ok(Core1Guard(ManuallyDrop::new(guard)))
    }

    /// Start executing `entry` on Core 1 using a [`static_cell::StaticCell`]-backed [`Core1Stack`].
    ///
    /// Initializes the stack in place without `unsafe` or `static mut`, and returns
    /// `Err(Error::Busy)` if Core 1 is already running or the `StaticCell` was already used.
    pub fn spawn_static<const STACK_SIZE: usize, F>(
        self,
        stack_cell: &'static static_cell::StaticCell<Core1Stack<STACK_SIZE>>,
        entry: F,
    ) -> Result<Core1Guard>
    where
        F: FnOnce() + Send + 'static,
    {
        if Self::is_running() {
            return Err(Error::Busy);
        }
        let slot = stack_cell.try_uninit().ok_or(Error::Busy)?;
        let stack = slot.write(Core1Stack::new());
        self.spawn(stack, entry)
    }

    /// Escape hatch returning the underlying `esp_hal::system::CpuControl`.
    pub fn into_cpu_control(self) -> CpuControl<'static> {
        self.cpu_control
    }
}

/// Top-level capability handle for starting Wi-Fi or BLE sessions on Core 0.
///
/// Only one radio mode is active at a time inside the shared `RadioOverlay`. Stopping a session
/// returns [`Radio`] (or using [`Radio::with_wifi`] / [`Radio::with_ble`] scopes the session).
pub struct Radio {
    spawner: Spawner,
    #[cfg_attr(not(any(feature = "wifi", feature = "ble")), allow(dead_code))]
    drain_timeout: Duration,
    armed: bool,
    _not_send: PhantomData<*const ()>,
}

impl Drop for Radio {
    fn drop(&mut self) {
        if self.armed {
            overlay::set_radio_token_active(false);
        }
    }
}

impl Radio {
    pub(crate) fn new_token(spawner: Spawner, drain_timeout: Duration) -> Self {
        overlay::set_radio_token_active(true);
        Self {
            spawner,
            drain_timeout,
            armed: true,
            _not_send: PhantomData,
        }
    }

    #[cfg_attr(not(any(feature = "wifi", feature = "ble")), allow(dead_code))]
    pub(crate) fn disarm(mut self) -> (Spawner, Duration) {
        self.armed = false;
        (self.spawner, self.drain_timeout)
    }

    /// Returns the Embassy [`Spawner`] associated with Core 0.
    pub fn spawner(&self) -> Spawner {
        self.spawner
    }

    /// Returns the current radio mode (`Off`, `Wifi`, `Ble`, or `Draining`).
    pub fn mode(&self) -> RadioMode {
        overlay::radio_mode()
    }

    /// Returns the current monotonic radio session epoch.
    pub fn epoch(&self) -> u32 {
        overlay::radio_epoch()
    }

    /// Start Wi-Fi mode, consuming [`Radio`] until [`crate::wifi::WifiSession::stop`] is called.
    #[cfg(feature = "wifi")]
    pub async fn start_wifi(
        self,
        config: crate::wifi::WifiConfig,
    ) -> Result<crate::wifi::WifiSession> {
        if !self.armed {
            return Err(Error::RadioUnavailable);
        }
        let drain_timeout = self.drain_timeout;
        let epoch = overlay::start_wifi_mode(config, drain_timeout).await?;
        let (spawner, _) = self.disarm();
        Ok(crate::wifi::WifiSession::from_active(
            spawner,
            epoch,
            config.drain_timeout,
            false,
        ))
    }

    /// Start BLE mode, consuming [`Radio`] until [`crate::ble::BleSession::stop`] is called.
    #[cfg(feature = "ble")]
    pub async fn start_ble(
        self,
        config: crate::ble::BleConfig,
    ) -> Result<crate::ble::BleSession> {
        if !self.armed {
            return Err(Error::RadioUnavailable);
        }
        let drain_timeout = self.drain_timeout;
        let epoch = overlay::start_ble_mode(config, drain_timeout).await?;
        let (spawner, _) = self.disarm();
        Ok(crate::ble::BleSession::from_active(
            spawner,
            epoch,
            config.drain_timeout,
            false,
        ))
    }

    /// Run a scoped async Wi-Fi session, automatically draining and tearing down Wi-Fi when `f` returns.
    #[cfg(feature = "wifi")]
    pub async fn with_wifi<R>(
        &mut self,
        config: crate::wifi::WifiConfig,
        f: impl AsyncFnOnce(&mut crate::wifi::WifiSession) -> Result<R>,
    ) -> Result<R> {
        if !self.armed {
            return Err(Error::RadioUnavailable);
        }
        let epoch = overlay::start_wifi_mode(config, self.drain_timeout).await?;
        let mut session =
            crate::wifi::WifiSession::from_active(self.spawner, epoch, config.drain_timeout, true);
        let user_res = f(&mut session).await;
        let stop_res = session.stop_scoped().await;
        match (user_res, stop_res) {
            (_, Err(err)) => Err(err),
            (res, Ok(())) => res,
        }
    }

    /// Start Wi-Fi SoftAP mode, consuming [`Radio`] until [`crate::wifi::ApSession::stop`] is called.
    #[cfg(feature = "wifi")]
    pub async fn start_ap(
        self,
        config: crate::wifi::ApConfig,
    ) -> Result<crate::wifi::ApSession> {
        if !self.armed {
            return Err(Error::RadioUnavailable);
        }
        let drain_timeout = self.drain_timeout;
        let epoch = overlay::start_ap_mode(config.clone(), drain_timeout).await?;
        let (spawner, _) = self.disarm();
        Ok(crate::wifi::ApSession::from_active(
            spawner, epoch, &config, false,
        ))
    }

    /// Run a scoped async Wi-Fi SoftAP session, automatically draining and tearing down SoftAP
    /// when `f` returns.
    #[cfg(feature = "wifi")]
    pub async fn with_ap<R>(
        &mut self,
        config: crate::wifi::ApConfig,
        f: impl AsyncFnOnce(&mut crate::wifi::ApSession) -> Result<R>,
    ) -> Result<R> {
        if !self.armed {
            return Err(Error::RadioUnavailable);
        }
        let epoch = overlay::start_ap_mode(config.clone(), self.drain_timeout).await?;
        let mut session =
            crate::wifi::ApSession::from_active(self.spawner, epoch, &config, true);
        let user_res = f(&mut session).await;
        let stop_res = session.stop_scoped().await;
        match (user_res, stop_res) {
            (_, Err(err)) => Err(err),
            (res, Ok(())) => res,
        }
    }

    /// Run a scoped async BLE session, automatically draining and tearing down BLE when `f` returns.
    #[cfg(feature = "ble")]
    pub async fn with_ble<R>(
        &mut self,
        config: crate::ble::BleConfig,
        f: impl AsyncFnOnce(&mut crate::ble::BleSession) -> Result<R>,
    ) -> Result<R> {
        if !self.armed {
            return Err(Error::RadioUnavailable);
        }
        let epoch = overlay::start_ble_mode(config, self.drain_timeout).await?;
        let mut session =
            crate::ble::BleSession::from_active(self.spawner, epoch, config.drain_timeout, true);
        let user_res = f(&mut session).await;
        let stop_res = session.stop_scoped().await;
        match (user_res, stop_res) {
            (_, Err(err)) => Err(err),
            (res, Ok(())) => res,
        }
    }

    /// Reclaim [`Radio`] after an earlier session or [`Radio`] was dropped without calling `.stop().await`.
    ///
    /// Waits for any background drain to finish. Returns `Err(Error::Busy)` if a live [`Radio`] or
    /// session still exists, or `Err(Error::LeakedHandles(n))` if leases are still held after timeout.
    pub async fn reclaim(spawner: Spawner, drain_timeout: Duration) -> Result<Radio> {
        if Cpu::current() != Cpu::ProCpu {
            return Err(Error::InvalidState);
        }
        if INIT_STATE.load(Ordering::Acquire) != STATE_READY {
            return Err(Error::InitFailed);
        }
        if overlay::is_radio_token_active() {
            return Err(Error::Busy);
        }
        overlay::wait_for_idle(drain_timeout).await?;
        if overlay::is_radio_token_active() {
            return Err(Error::Busy);
        }
        Ok(Self::new_token(spawner, drain_timeout))
    }
}

/// Runtime heap, IRAM, DRAM, and radio-supervisor diagnostics.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MemoryStats {
    /// Free bytes in Zone A (global user heap), or `0` if `allocator` feature is disabled.
    pub user_heap_free: usize,
    /// Used bytes in Zone A (global user heap), or `0` if `allocator` feature is disabled.
    pub user_heap_used: usize,
    /// Total bytes in Zone A (global user heap), or `0` if `allocator` feature is disabled.
    pub user_heap_total: usize,
    /// Free bytes in Zone B (quarantined radio heap).
    pub radio_heap_free: usize,
    /// Total bytes in Zone B (quarantined radio heap).
    pub radio_heap_total: usize,
    /// Active un-freed C/radio allocations in Zone B.
    pub radio_live_allocs: usize,
    /// Number of O(1) resets performed on Zone B across mode switches.
    pub radio_heap_resets: u32,
    /// Current radio supervisor mode.
    pub radio_mode: RadioMode,
    /// Current monotonic radio session epoch.
    pub radio_epoch: u32,
    /// Active lease guards pinned into `RadioOverlay`.
    pub radio_leases: u32,
    /// Bytes used in ESP32 `iram_seg` (`_rwtext_len`).
    pub iram_used: usize,
    /// Approximate remaining free bytes in ESP32 `iram_seg` (`128 KiB - 1 KiB - iram_used`).
    pub iram_free: usize,
    /// Remaining DRAM stack headroom (`_stack_start - _stack_end`).
    pub dram_stack_headroom: usize,
}

/// Snapshot current memory, heap, IRAM, DRAM, and radio-supervisor diagnostics.
pub fn memory_stats() -> MemoryStats {
    unsafe extern "C" {
        static _init_end: u8;
        static _rwtext_len: u8;
        static _stack_start: u8;
        static _stack_end: u8;
    }

    const IRAM_SEG_BYTES: usize = crate::chip::parse_usize(env!("ESP_HAL_AIR_IRAM_SEG_BYTES"));
    let (iram_used, iram_free) = if IRAM_SEG_BYTES > 0 {
        let init_end = (&raw const _init_end) as usize;
        let raw_rwtext_len = (&raw const _rwtext_len) as usize;
        // On Xtensa GNU ld, `_rwtext_len` inside `.rwtext.wifi` is emitted relative to `.rwtext.wifi`'s
        // VMA rather than `0`, so subtract `_init_end` when `raw_rwtext_len >= init_end`.
        let used = if raw_rwtext_len >= init_end {
            raw_rwtext_len - init_end
        } else {
            raw_rwtext_len
        };
        (used, IRAM_SEG_BYTES.saturating_sub(used))
    } else {
        (0, 0)
    };
    let dram_stack_headroom =
        ((&raw const _stack_start) as usize).saturating_sub((&raw const _stack_end) as usize);

    #[cfg(feature = "allocator")]
    let (user_heap_free, user_heap_used, user_heap_total) = {
        let stats = esp_alloc::HEAP.stats();
        (
            stats.size.saturating_sub(stats.current_usage),
            stats.current_usage,
            stats.size,
        )
    };
    #[cfg(not(feature = "allocator"))]
    let (user_heap_free, user_heap_used, user_heap_total) = (0, 0, 0);

    let radio = radio_heap::radio_heap_stats();

    MemoryStats {
        user_heap_free,
        user_heap_used,
        user_heap_total,
        radio_heap_free: radio.free_bytes,
        radio_heap_total: radio.total_bytes,
        radio_live_allocs: radio.live_allocs,
        radio_heap_resets: radio.reset_count,
        radio_mode: overlay::radio_mode(),
        radio_epoch: overlay::radio_epoch(),
        radio_leases: overlay::radio_leases(),
        iram_used,
        iram_free,
        dram_stack_headroom,
    }
}

/// Initialize the target chip at `config.cpu_clock`, configure Zone A & Zone B heaps, start
/// `esp-rtos` (Embassy time driver & preemption), spawn the persistent `radio_supervisor` task,
/// and return `(Radio, Board)`.
///
/// On dual-core chips (`esp32`, `esp32s3`), Core 1 management is available via `board.core1`.
/// Must be called once from your `#[esp_rtos::main]` entrypoint.
pub fn init(spawner: Spawner, config: RadioConfig) -> Result<(Radio, Board)> {
    init_inner(
        spawner,
        || {
            let hal_config = esp_hal::Config::default().with_cpu_clock(config.cpu_clock);
            esp_hal::init(hal_config)
        },
        config,
    )
}

/// Escape-hatch initialization accepting pre-initialized `esp_hal::peripherals::Peripherals`
/// (for applications that customize `esp_hal::init(custom_config)`).
pub fn init_with_peripherals(
    spawner: Spawner,
    peripherals: Peripherals,
    config: RadioConfig,
) -> Result<(Radio, Board)> {
    init_inner(spawner, || peripherals, config)
}

fn init_inner(
    spawner: Spawner,
    acquire_peripherals: impl FnOnce() -> Peripherals,
    config: RadioConfig,
) -> Result<(Radio, Board)> {
    if Cpu::current() != Cpu::ProCpu {
        return Err(Error::InvalidState);
    }

    if INIT_STATE
        .compare_exchange(
            STATE_UNINIT,
            STATE_INITING,
            Ordering::SeqCst,
            Ordering::SeqCst,
        )
        .is_err()
    {
        return Err(Error::AlreadyInitialized);
    }

    if let Err(err) = radio_heap::validate_heap_config(config) {
        INIT_STATE.store(STATE_UNINIT, Ordering::Release);
        return Err(err);
    }

    let peripherals = acquire_peripherals();

    if esp_hal::clock::cpu_clock().as_mhz() < 80 {
        INIT_STATE.store(STATE_UNINIT, Ordering::Release);
        return Err(Error::InitFailed);
    }

    // SAFETY: `INIT_STATE` guarantees single execution before any dynamic allocations or tasks.
    if let Err(err) = unsafe { radio_heap::init_heaps(config) } {
        INIT_STATE.store(STATE_UNINIT, Ordering::Release);
        return Err(err);
    }

    let (owned, board) = Board::partition(peripherals);

    let timg0 = TimerGroup::new(owned.timg0);
    let sw_interrupt = esp_hal::interrupt::software::SoftwareInterruptControl::new(owned.sw_interrupt);
    esp_rtos::start(timg0.timer0, sw_interrupt.software_interrupt0);

    spawner.spawn(overlay::radio_supervisor().map_err(|_| Error::InitFailed)?);

    INIT_STATE.store(STATE_READY, Ordering::Release);

    let radio = Radio::new_token(spawner, config.stop_drain_timeout);
    Ok((radio, board))
}
