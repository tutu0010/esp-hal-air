//! System initialization, 240 MHz clock & dual-zone heap setup, `esp-rtos` startup,
//! Core 1 management, safe [`Board`] peripheral partitioning, and [`Radio`] lifecycle APIs.

use core::{
    marker::PhantomData,
    mem::ManuallyDrop,
    sync::atomic::{AtomicU8, Ordering},
};

use embassy_executor::Spawner;
use embassy_time::Duration;
use esp_hal::{
    peripherals::{
        ADC1, ADC2, AES, APB_CTRL, BB, DPORT, DAC1, DAC2, DMA_I2S0, DMA_I2S1, DMA_SPI2,
        DMA_SPI3, EMAC_DMA, EMAC_EXT, EMAC_MAC, FLASH, FLASH_ENCRYPTION, FRC_TIMER, GPIO, GPIO0,
        GPIO1, GPIO2, GPIO3, GPIO4, GPIO5, GPIO6, GPIO7, GPIO8, GPIO9, GPIO10, GPIO11, GPIO12,
        GPIO13, GPIO14, GPIO15, GPIO16, GPIO17, GPIO18, GPIO19, GPIO20, GPIO21, GPIO22, GPIO23,
        GPIO25, GPIO26, GPIO27, GPIO32, GPIO33, GPIO34, GPIO35, GPIO36, GPIO37, GPIO38, GPIO39,
        GPIO_SD, HINF, I2C0, I2C1, I2S0, I2S1, IO_MUX, LEDC, LPWR, MCPWM0, MCPWM1, NRX, PCNT,
        PSRAM, Peripherals, RMT, RNG, RSA, RTC_I2C, RTC_IO, SDHOST, SENS, SHA, SLC, SLCHOST,
        SPI0, SPI1, SPI2, SPI3, SYSTEM, TIMG1, TOUCH, TWAI0, UART0, UART1, UART2, UHCI0, UHCI1,
    },
    system::{AppCoreGuard, Cpu, CpuControl, Stack},
    timer::timg::TimerGroup,
};

use crate::{
    Error, Result,
    overlay::{self, RadioMode},
    radio_heap::{self, MAX_RECLAIMED_BYTES},
};

const STATE_UNINIT: u8 = 0;
const STATE_INITING: u8 = 1;
const STATE_READY: u8 = 2;

static INIT_STATE: AtomicU8 = AtomicU8::new(STATE_UNINIT);

pub use esp_hal::clock::CpuClock;

/// Configuration options for [`init`] and [`init_with_peripherals`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RadioConfig {
    /// Total bytes reserved from the reclaimed internal RAM region (`dram2_seg`, max `98_768`).
    ///
    /// When `quarantined-radio-heap` is enabled, `radio_heap_bytes` is carved from this pool for
    /// Zone B and the remainder is added to Zone A (global user heap).
    pub reclaimed_heap_bytes: usize,
    /// Size of the primary internal DRAM heap region in `dram_seg` (max `64 * 1024`) for Zone A.
    pub primary_heap_bytes: usize,
    /// Size of the quarantined Zone B radio heap in bytes (when `quarantined-radio-heap` is enabled).
    pub radio_heap_bytes: usize,
    /// Default grace period for cooperative handle-lease draining during `stop()` / switching.
    pub stop_drain_timeout: Duration,
    /// CPU clock frequency configured by [`init`] (default: `CpuClock::max()`, i.e. 240 MHz).
    pub cpu_clock: CpuClock,
}

impl Default for RadioConfig {
    fn default() -> Self {
        Self {
            reclaimed_heap_bytes: MAX_RECLAIMED_BYTES,
            primary_heap_bytes: crate::radio_heap::MAX_PRIMARY_BYTES,
            radio_heap_bytes: 76 * 1024,
            stop_drain_timeout: Duration::from_millis(250),
            cpu_clock: CpuClock::max(),
        }
    }
}

/// Safe ESP32 board peripherals returned by [`init`] and [`init_with_peripherals`].
///
/// Intentionally excludes `WIFI`, `BT`, `TIMG0`, `SW_INTERRUPT`, and `CPU_CTRL` so user code
/// cannot alias peripherals owned by `esp-rtos`, the radio supervisor, or [`Core1`].
#[non_exhaustive]
pub struct Board {
    pub gpio0: GPIO0<'static>,
    pub gpio1: GPIO1<'static>,
    pub gpio2: GPIO2<'static>,
    pub gpio3: GPIO3<'static>,
    pub gpio4: GPIO4<'static>,
    pub gpio5: GPIO5<'static>,
    pub gpio6: GPIO6<'static>,
    pub gpio7: GPIO7<'static>,
    pub gpio8: GPIO8<'static>,
    pub gpio9: GPIO9<'static>,
    pub gpio10: GPIO10<'static>,
    pub gpio11: GPIO11<'static>,
    pub gpio12: GPIO12<'static>,
    pub gpio13: GPIO13<'static>,
    pub gpio14: GPIO14<'static>,
    pub gpio15: GPIO15<'static>,
    pub gpio16: GPIO16<'static>,
    pub gpio17: GPIO17<'static>,
    pub gpio18: GPIO18<'static>,
    pub gpio19: GPIO19<'static>,
    pub gpio20: GPIO20<'static>,
    pub gpio21: GPIO21<'static>,
    pub gpio22: GPIO22<'static>,
    pub gpio23: GPIO23<'static>,
    pub gpio25: GPIO25<'static>,
    pub gpio26: GPIO26<'static>,
    pub gpio27: GPIO27<'static>,
    pub gpio32: GPIO32<'static>,
    pub gpio33: GPIO33<'static>,
    pub gpio34: GPIO34<'static>,
    pub gpio35: GPIO35<'static>,
    pub gpio36: GPIO36<'static>,
    pub gpio37: GPIO37<'static>,
    pub gpio38: GPIO38<'static>,
    pub gpio39: GPIO39<'static>,

    pub adc1: ADC1<'static>,
    pub adc2: ADC2<'static>,
    pub aes: AES<'static>,
    pub apb_ctrl: APB_CTRL<'static>,
    pub bb: BB<'static>,
    pub dac1: DAC1<'static>,
    pub dac2: DAC2<'static>,
    pub dma_i2s0: DMA_I2S0<'static>,
    pub dma_i2s1: DMA_I2S1<'static>,
    pub dma_spi2: DMA_SPI2<'static>,
    pub dma_spi3: DMA_SPI3<'static>,
    pub dport: DPORT<'static>,
    pub emac_dma: EMAC_DMA<'static>,
    pub emac_ext: EMAC_EXT<'static>,
    pub emac_mac: EMAC_MAC<'static>,
    pub flash: FLASH<'static>,
    pub flash_encryption: FLASH_ENCRYPTION<'static>,
    pub frc_timer: FRC_TIMER<'static>,
    pub gpio: GPIO<'static>,
    pub gpio_sd: GPIO_SD<'static>,
    pub hinf: HINF<'static>,
    pub i2c0: I2C0<'static>,
    pub i2c1: I2C1<'static>,
    pub i2s0: I2S0<'static>,
    pub i2s1: I2S1<'static>,
    pub io_mux: IO_MUX<'static>,
    pub ledc: LEDC<'static>,
    pub lpwr: LPWR<'static>,
    pub mcpwm0: MCPWM0<'static>,
    pub mcpwm1: MCPWM1<'static>,
    pub nrx: NRX<'static>,
    pub pcnt: PCNT<'static>,
    pub psram: PSRAM<'static>,
    pub rmt: RMT<'static>,
    pub rng: RNG<'static>,
    pub rsa: RSA<'static>,
    pub rtc_i2c: RTC_I2C<'static>,
    pub rtc_io: RTC_IO<'static>,
    pub sdhost: SDHOST<'static>,
    pub sens: SENS<'static>,
    pub sha: SHA<'static>,
    pub slc: SLC<'static>,
    pub slchost: SLCHOST<'static>,
    pub spi0: SPI0<'static>,
    pub spi1: SPI1<'static>,
    pub spi2: SPI2<'static>,
    pub spi3: SPI3<'static>,
    pub system: SYSTEM<'static>,
    pub timg1: TIMG1<'static>,
    pub touch: TOUCH<'static>,
    pub twai0: TWAI0<'static>,
    pub uart0: UART0<'static>,
    pub uart1: UART1<'static>,
    pub uart2: UART2<'static>,
    pub uhci0: UHCI0<'static>,
    pub uhci1: UHCI1<'static>,
}

/// Guard keeping Core 1 (APP CPU) running; dropping it parks Core 1.
#[must_use = "Dropping Core1Guard parks Core 1; call `.detach()` if it should run indefinitely"]
pub struct Core1Guard(ManuallyDrop<AppCoreGuard<'static>>);

impl Core1Guard {
    /// Detach Core 1 so it continues running after the guard is consumed.
    pub fn detach(self) {
        let _ = ManuallyDrop::new(self);
    }
}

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
pub type Core1Stack<const SIZE: usize = 4096> = Stack<SIZE>;

/// Handle owning ESP32 Core 1 (`CPU_CTRL`) for running secondary workloads.
pub struct Core1 {
    cpu_control: CpuControl<'static>,
}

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

    const IRAM_SEG_BYTES: usize = 128 * 1024 - 0x400;
    let init_end = (&raw const _init_end) as usize;
    let raw_rwtext_len = (&raw const _rwtext_len) as usize;
    // On Xtensa GNU ld, `_rwtext_len` inside `.rwtext.wifi` is emitted relative to `.rwtext.wifi`'s
    // VMA rather than `0`, so subtract `_init_end` when `raw_rwtext_len >= init_end`.
    let iram_used = if raw_rwtext_len >= init_end {
        raw_rwtext_len - init_end
    } else {
        raw_rwtext_len
    };
    let iram_free = IRAM_SEG_BYTES.saturating_sub(iram_used);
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

/// Initialize the ESP32 at `config.cpu_clock` (default 240 MHz), configure Zone A & Zone B heaps,
/// start `esp-rtos` (Embassy time driver & preemption), spawn the persistent `radio_supervisor`
/// task, and return `(Radio, Board, Core1)`.
///
/// Must be called once from your `#[esp_rtos::main]` entrypoint.
pub fn init(spawner: Spawner, config: RadioConfig) -> Result<(Radio, Board, Core1)> {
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
) -> Result<(Radio, Board, Core1)> {
    init_inner(spawner, || peripherals, config)
}

fn init_inner(
    spawner: Spawner,
    acquire_peripherals: impl FnOnce() -> Peripherals,
    config: RadioConfig,
) -> Result<(Radio, Board, Core1)> {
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

    #[allow(non_snake_case)]
    let Peripherals {
        WIFI: _,
        BT: _,
        TIMG0,
        SW_INTERRUPT,
        CPU_CTRL,
        GPIO0,
        GPIO1,
        GPIO2,
        GPIO3,
        GPIO4,
        GPIO5,
        GPIO6,
        GPIO7,
        GPIO8,
        GPIO9,
        GPIO10,
        GPIO11,
        GPIO12,
        GPIO13,
        GPIO14,
        GPIO15,
        GPIO16,
        GPIO17,
        GPIO18,
        GPIO19,
        GPIO20,
        GPIO21,
        GPIO22,
        GPIO23,
        GPIO25,
        GPIO26,
        GPIO27,
        GPIO32,
        GPIO33,
        GPIO34,
        GPIO35,
        GPIO36,
        GPIO37,
        GPIO38,
        GPIO39,
        ADC1,
        ADC2,
        AES,
        APB_CTRL,
        BB,
        DAC1,
        DAC2,
        DMA_I2S0,
        DMA_I2S1,
        DMA_SPI2,
        DMA_SPI3,
        DPORT,
        EMAC_DMA,
        EMAC_EXT,
        EMAC_MAC,
        FLASH,
        FLASH_ENCRYPTION,
        FRC_TIMER,
        GPIO,
        GPIO_SD,
        HINF,
        I2C0,
        I2C1,
        I2S0,
        I2S1,
        IO_MUX,
        LEDC,
        LPWR,
        MCPWM0,
        MCPWM1,
        NRX,
        PCNT,
        PSRAM,
        RMT,
        RNG,
        RSA,
        RTC_I2C,
        RTC_IO,
        SDHOST,
        SENS,
        SHA,
        SLC,
        SLCHOST,
        SPI0,
        SPI1,
        SPI2,
        SPI3,
        SYSTEM,
        TIMG1,
        TOUCH,
        TWAI0,
        UART0,
        UART1,
        UART2,
        UHCI0,
        UHCI1,
        ..
    } = peripherals;

    let timg0 = TimerGroup::new(TIMG0);
    let sw_interrupt = esp_hal::interrupt::software::SoftwareInterruptControl::new(SW_INTERRUPT);
    esp_rtos::start(timg0.timer0, sw_interrupt.software_interrupt0);

    spawner.spawn(overlay::radio_supervisor().map_err(|_| Error::InitFailed)?);

    INIT_STATE.store(STATE_READY, Ordering::Release);

    let radio = Radio::new_token(spawner, config.stop_drain_timeout);
    let board = Board {
        gpio0: GPIO0,
        gpio1: GPIO1,
        gpio2: GPIO2,
        gpio3: GPIO3,
        gpio4: GPIO4,
        gpio5: GPIO5,
        gpio6: GPIO6,
        gpio7: GPIO7,
        gpio8: GPIO8,
        gpio9: GPIO9,
        gpio10: GPIO10,
        gpio11: GPIO11,
        gpio12: GPIO12,
        gpio13: GPIO13,
        gpio14: GPIO14,
        gpio15: GPIO15,
        gpio16: GPIO16,
        gpio17: GPIO17,
        gpio18: GPIO18,
        gpio19: GPIO19,
        gpio20: GPIO20,
        gpio21: GPIO21,
        gpio22: GPIO22,
        gpio23: GPIO23,
        gpio25: GPIO25,
        gpio26: GPIO26,
        gpio27: GPIO27,
        gpio32: GPIO32,
        gpio33: GPIO33,
        gpio34: GPIO34,
        gpio35: GPIO35,
        gpio36: GPIO36,
        gpio37: GPIO37,
        gpio38: GPIO38,
        gpio39: GPIO39,
        adc1: ADC1,
        adc2: ADC2,
        aes: AES,
        apb_ctrl: APB_CTRL,
        bb: BB,
        dac1: DAC1,
        dac2: DAC2,
        dma_i2s0: DMA_I2S0,
        dma_i2s1: DMA_I2S1,
        dma_spi2: DMA_SPI2,
        dma_spi3: DMA_SPI3,
        dport: DPORT,
        emac_dma: EMAC_DMA,
        emac_ext: EMAC_EXT,
        emac_mac: EMAC_MAC,
        flash: FLASH,
        flash_encryption: FLASH_ENCRYPTION,
        frc_timer: FRC_TIMER,
        gpio: GPIO,
        gpio_sd: GPIO_SD,
        hinf: HINF,
        i2c0: I2C0,
        i2c1: I2C1,
        i2s0: I2S0,
        i2s1: I2S1,
        io_mux: IO_MUX,
        ledc: LEDC,
        lpwr: LPWR,
        mcpwm0: MCPWM0,
        mcpwm1: MCPWM1,
        nrx: NRX,
        pcnt: PCNT,
        psram: PSRAM,
        rmt: RMT,
        rng: RNG,
        rsa: RSA,
        rtc_i2c: RTC_I2C,
        rtc_io: RTC_IO,
        sdhost: SDHOST,
        sens: SENS,
        sha: SHA,
        slc: SLC,
        slchost: SLCHOST,
        spi0: SPI0,
        spi1: SPI1,
        spi2: SPI2,
        spi3: SPI3,
        system: SYSTEM,
        timg1: TIMG1,
        touch: TOUCH,
        twai0: TWAI0,
        uart0: UART0,
        uart1: UART1,
        uart2: UART2,
        uhci0: UHCI0,
        uhci1: UHCI1,
    };
    let core1 = Core1 {
        cpu_control: CpuControl::new(CPU_CTRL),
    };

    Ok((radio, board, core1))
}
