//! Dual-zone heap management for `esp-hal-air`.
//!
//! - **Zone A (Global User Heap)**: `esp_alloc::HEAP` when the `allocator` feature is enabled.
//!   Application allocations (`Vec`, `Box`, `String`, Embassy/RTOS structures) live here and are
//!   never wiped or reset across radio mode switches.
//! - **Zone B (Quarantined Radio Heap)**: Dedicated internal SRAM arena backing the C allocator
//!   hooks (`malloc`, `malloc_internal`, `free`, `realloc_internal`, `calloc`, ...) required by
//!   `esp-radio` when `quarantined-radio-heap` is enabled. On radio teardown, if `live_allocs == 0`,
//!   Zone B is reset in O(1) to completely eliminate heap fragmentation across BLE <-> Wi-Fi switches.

#[cfg(any(
    feature = "allocator",
    all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap"))
))]
use core::mem::MaybeUninit;

#[cfg(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap")))]
use core::{
    alloc::{GlobalAlloc, Layout},
    cell::RefCell,
};

#[cfg(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap")))]
use critical_section::Mutex;
#[cfg(any(
    feature = "allocator",
    all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap"))
))]
use esp_alloc::{HeapRegion, MemoryCapability};

use crate::system::RadioConfig;
use crate::{Error, Result};

/// Maximum reclaimable internal DRAM (`dram2_seg`, `#[esp_hal::ram(reclaimed)]`) on this chip.
pub(crate) const MAX_RECLAIMED_BYTES: usize =
    crate::chip::parse_usize(env!("ESP_HAL_AIR_MAX_RECLAIMED_BYTES"));

/// Maximum primary internal DRAM heap buffer reserved in `dram_seg` on this chip.
pub(crate) const MAX_PRIMARY_BYTES: usize =
    crate::chip::parse_usize(env!("ESP_HAL_AIR_MAX_PRIMARY_BYTES"));

/// Minimum usable region size accepted by `esp-alloc`'s `linked_list_allocator`.
pub(crate) const MIN_HEAP_REGION_BYTES: usize = 64;

pub(crate) fn validate_heap_config(config: RadioConfig) -> Result<()> {
    if config.reclaimed_heap_bytes > MAX_RECLAIMED_BYTES
        || config.primary_heap_bytes > MAX_PRIMARY_BYTES
    {
        return Err(Error::InitFailed);
    }
    if config.primary_heap_bytes > 0 && config.primary_heap_bytes < MIN_HEAP_REGION_BYTES {
        return Err(Error::InitFailed);
    }
    if config.reclaimed_heap_bytes > 0 && config.reclaimed_heap_bytes < MIN_HEAP_REGION_BYTES {
        return Err(Error::InitFailed);
    }
    #[cfg(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap")))]
    if config.radio_heap_bytes < MIN_HEAP_REGION_BYTES
        || config.radio_heap_bytes > config.reclaimed_heap_bytes
        || !config.radio_heap_bytes.is_multiple_of(4)
    {
        return Err(Error::InitFailed);
    }
    Ok(())
}

/// Header size (bytes) prepended to each Zone B allocation to preserve 8-byte alignment.
#[cfg(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap")))]
const HEADER_SIZE: usize = 8;

/// Alignment (bytes) guaranteed for every Zone B C-ABI allocation.
#[cfg(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap")))]
const ALLOC_ALIGN: usize = 8;

#[cfg(any(
    feature = "allocator",
    all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap"))
))]
#[esp_hal::ram(reclaimed)]
static mut RECLAIMED_ARENA: MaybeUninit<[u64; MAX_RECLAIMED_BYTES / 8]> = MaybeUninit::uninit();

#[cfg(feature = "allocator")]
static mut PRIMARY_ARENA: MaybeUninit<[u32; MAX_PRIMARY_BYTES / 4]> = MaybeUninit::uninit();

/// Snapshot of Zone B quarantined radio heap statistics.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RadioHeapStats {
    /// Total bytes configured for Zone B.
    pub total_bytes: usize,
    /// Currently free bytes in Zone B.
    pub free_bytes: usize,
    /// Number of active (un-freed) C/radio allocations in Zone B.
    pub live_allocs: usize,
    /// Peak used bytes observed in Zone B.
    pub peak_used_bytes: usize,
    /// Number of failed allocations in Zone B.
    pub failed_allocs: u32,
    /// Number of successful O(1) resets performed on Zone B.
    pub reset_count: u32,
}

#[cfg(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap")))]
struct RadioHeapInner {
    heap: esp_alloc::EspHeap,
    base: usize,
    size: usize,
    initial_free_bytes: usize,
    used_bytes: usize,
    free_bytes: usize,
    peak_used_bytes: usize,
    failed_allocs: u32,
    live_allocs: usize,
    reset_count: u32,
    initialized: bool,
}

#[cfg(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap")))]
impl RadioHeapInner {
    const fn uninit() -> Self {
        Self {
            heap: esp_alloc::EspHeap::empty(),
            base: 0,
            size: 0,
            initial_free_bytes: 0,
            used_bytes: 0,
            free_bytes: 0,
            peak_used_bytes: 0,
            failed_allocs: 0,
            live_allocs: 0,
            reset_count: 0,
            initialized: false,
        }
    }

    unsafe fn init(&mut self, base: *mut u8, size: usize) {
        self.heap = esp_alloc::EspHeap::empty();
        unsafe {
            self.heap.add_region(HeapRegion::new(
                base,
                size,
                MemoryCapability::Internal.into(),
            ));
        }
        self.base = base as usize;
        self.size = size;
        self.initial_free_bytes = self.heap.free_caps(MemoryCapability::Internal.into());
        self.used_bytes = 0;
        self.free_bytes = self.initial_free_bytes;
        self.peak_used_bytes = 0;
        self.failed_allocs = 0;
        self.live_allocs = 0;
        self.initialized = true;
    }

    fn alloc_with_header(&mut self, size: usize) -> *mut u8 {
        if !self.initialized {
            self.failed_allocs = self.failed_allocs.saturating_add(1);
            return core::ptr::null_mut();
        }
        // Guarantee at least 1 payload byte so the returned user pointer is strictly < arena end.
        let user_size = size.max(1);
        let Some(total_size) = user_size.checked_add(HEADER_SIZE) else {
            self.failed_allocs = self.failed_allocs.saturating_add(1);
            return core::ptr::null_mut();
        };
        let Ok(layout) = Layout::from_size_align(total_size, ALLOC_ALIGN) else {
            self.failed_allocs = self.failed_allocs.saturating_add(1);
            return core::ptr::null_mut();
        };
        // SAFETY: `total_size >= HEADER_SIZE + 1` is non-zero and 8-byte aligned.
        let raw = unsafe { self.heap.alloc_caps(MemoryCapability::Internal.into(), layout) };
        if raw.is_null() {
            self.failed_allocs = self.failed_allocs.saturating_add(1);
            return core::ptr::null_mut();
        }
        let block_size = total_size.next_multiple_of(ALLOC_ALIGN);
        // SAFETY: `raw` is 8-byte aligned with at least `total_size >= 9` bytes.
        unsafe {
            *(raw as *mut usize) = total_size;
            self.live_allocs = self.live_allocs.saturating_add(1);
            self.used_bytes = self.used_bytes.saturating_add(block_size);
            if self.used_bytes > self.peak_used_bytes {
                self.peak_used_bytes = self.used_bytes;
            }
            self.free_bytes = self.initial_free_bytes.saturating_sub(self.used_bytes);
            raw.add(HEADER_SIZE)
        }
    }

    unsafe fn free_with_header(&mut self, ptr: *mut u8) {
        if ptr.is_null() || !self.initialized {
            return;
        }
        let addr = ptr as usize;
        let end = self.base.saturating_add(self.size);
        if addr & (ALLOC_ALIGN - 1) != 0 || addr < self.base.saturating_add(HEADER_SIZE) || addr >= end
        {
            log::warn!("radio_heap::free ignored out-of-zone pointer {:#x}", addr);
            return;
        }
        // SAFETY: `ptr` is 8-byte aligned, lies within `[base + HEADER_SIZE, base + size)`, and has an 8-byte header.
        unsafe {
            let raw = ptr.sub(HEADER_SIZE);
            let total_size = *(raw as *const usize);
            if total_size < HEADER_SIZE + 1 || (raw as usize).saturating_add(total_size) > end {
                log::warn!(
                    "radio_heap::free ignored corrupted header size={} at {:#x}",
                    total_size,
                    addr
                );
                return;
            }
            let layout = Layout::from_size_align_unchecked(total_size, ALLOC_ALIGN);
            GlobalAlloc::dealloc(&self.heap, raw, layout);
            self.live_allocs = self.live_allocs.saturating_sub(1);
            let block_size = total_size.next_multiple_of(ALLOC_ALIGN);
            self.used_bytes = self.used_bytes.saturating_sub(block_size);
            self.free_bytes = self.initial_free_bytes.saturating_sub(self.used_bytes);
        }
    }

    unsafe fn realloc_with_header(&mut self, ptr: *mut u8, new_size: usize) -> *mut u8 {
        if ptr.is_null() {
            return self.alloc_with_header(new_size);
        }
        if !self.initialized {
            self.failed_allocs = self.failed_allocs.saturating_add(1);
            return core::ptr::null_mut();
        }
        let addr = ptr as usize;
        let end = self.base.saturating_add(self.size);
        if addr & (ALLOC_ALIGN - 1) != 0 || addr < self.base.saturating_add(HEADER_SIZE) || addr >= end
        {
            log::warn!(
                "radio_heap::realloc ignored out-of-zone pointer {:#x}",
                addr
            );
            return core::ptr::null_mut();
        }

        // SAFETY: `ptr` is 8-byte aligned and within Zone B; read header before allocating.
        let old_total_size = unsafe { *(ptr.sub(HEADER_SIZE) as *const usize) };
        if old_total_size < HEADER_SIZE + 1 || (addr - HEADER_SIZE).saturating_add(old_total_size) > end
        {
            log::warn!(
                "radio_heap::realloc ignored corrupted header size={} at {:#x}",
                old_total_size,
                addr
            );
            return core::ptr::null_mut();
        }
        let old_user_size = old_total_size - HEADER_SIZE;

        // In-place shrink / no-op when the existing block already satisfies `new_size`.
        if new_size <= old_user_size {
            return ptr;
        }

        let new_ptr = self.alloc_with_header(new_size);
        if new_ptr.is_null() {
            return core::ptr::null_mut();
        }

        let copy_len = usize::min(old_user_size, new_size);
        if copy_len > 0 {
            // SAFETY: both `ptr` and `new_ptr` are valid for at least `copy_len` non-overlapping bytes.
            unsafe {
                core::ptr::copy_nonoverlapping(ptr, new_ptr, copy_len);
            }
        }
        // SAFETY: `ptr` was validated above.
        unsafe {
            self.free_with_header(ptr);
        }
        new_ptr
    }

    #[cfg_attr(not(any(feature = "wifi", feature = "ble")), allow(dead_code))]
    fn reset_if_empty(&mut self) -> core::result::Result<(), usize> {
        if !self.initialized {
            return Ok(());
        }
        if self.live_allocs != 0 {
            return Err(self.live_allocs);
        }
        // O(1) reset: rebuild an empty EspHeap over the static Zone B region.
        self.heap = esp_alloc::EspHeap::empty();
        // SAFETY: `self.base` and `self.size` span the exclusive `'static` Zone B arena slice.
        unsafe {
            self.heap.add_region(HeapRegion::new(
                self.base as *mut u8,
                self.size,
                MemoryCapability::Internal.into(),
            ));
        }
        self.used_bytes = 0;
        self.free_bytes = self.initial_free_bytes;
        self.reset_count = self.reset_count.saturating_add(1);
        Ok(())
    }

    fn stats(&self) -> RadioHeapStats {
        if !self.initialized {
            return RadioHeapStats {
                total_bytes: 0,
                free_bytes: 0,
                live_allocs: 0,
                peak_used_bytes: 0,
                failed_allocs: self.failed_allocs,
                reset_count: self.reset_count,
            };
        }
        RadioHeapStats {
            total_bytes: self.size,
            free_bytes: self.free_bytes,
            live_allocs: self.live_allocs,
            peak_used_bytes: self.peak_used_bytes,
            failed_allocs: self.failed_allocs,
            reset_count: self.reset_count,
        }
    }
}

#[cfg(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap")))]
static RADIO_HEAP: Mutex<RefCell<RadioHeapInner>> = Mutex::new(RefCell::new(RadioHeapInner::uninit()));

/// Initialize Zone A (global user heap) and Zone B (quarantined radio heap) according to `config`.
///
/// # Safety
/// Must be called at most once during `esp_hal_air::init` / `init_with_peripherals` before any
/// dynamic allocations or radio tasks start.
pub(crate) unsafe fn init_heaps(config: RadioConfig) -> Result<()> {
    validate_heap_config(config)?;

    #[cfg(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap")))]
    let radio_bytes = {
        let radio_base = (&raw mut RECLAIMED_ARENA).cast::<u8>();
        critical_section::with(|cs| {
            let mut guard = RADIO_HEAP.borrow_ref_mut(cs);
            // SAFETY: `radio_base` points into exclusive static `RECLAIMED_ARENA[0..radio_bytes]`.
            unsafe { guard.init(radio_base, config.radio_heap_bytes) };
        });
        config.radio_heap_bytes
    };

    #[cfg(not(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap"))))]
    let radio_bytes: usize = 0;

    #[cfg(feature = "allocator")]
    {
        let user_reclaimed_bytes = config.reclaimed_heap_bytes.saturating_sub(radio_bytes);
        if user_reclaimed_bytes >= MIN_HEAP_REGION_BYTES {
            // SAFETY: Disjoint tail `[radio_bytes .. radio_bytes + user_reclaimed_bytes]` of `RECLAIMED_ARENA`.
            let user_reclaimed_ptr = unsafe { (&raw mut RECLAIMED_ARENA).cast::<u8>().add(radio_bytes) };
            unsafe {
                esp_alloc::HEAP.add_region(HeapRegion::new(
                    user_reclaimed_ptr,
                    user_reclaimed_bytes,
                    MemoryCapability::Internal.into(),
                ));
            }
        }

        if config.primary_heap_bytes > 0 {
            let primary_ptr = (&raw mut PRIMARY_ARENA).cast::<u8>();
            // SAFETY: Exclusive static `PRIMARY_ARENA[0..config.primary_heap_bytes]`.
            unsafe {
                esp_alloc::HEAP.add_region(HeapRegion::new(
                    primary_ptr,
                    config.primary_heap_bytes,
                    MemoryCapability::Internal.into(),
                ));
            }
        }
    }

    #[cfg(not(feature = "allocator"))]
    let _ = radio_bytes;

    Ok(())
}

/// Perform an O(1) reset of Zone B (quarantined radio heap) if `live_allocs == 0`.
#[cfg_attr(not(any(feature = "wifi", feature = "ble")), allow(dead_code))]
pub(crate) fn reset_if_empty() -> core::result::Result<(), usize> {
    #[cfg(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap")))]
    {
        critical_section::with(|cs| RADIO_HEAP.borrow_ref_mut(cs).reset_if_empty())
    }
    #[cfg(not(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap"))))]
    {
        Ok(())
    }
}

/// Return current statistics for Zone B (quarantined radio heap).
pub(crate) fn radio_heap_stats() -> RadioHeapStats {
    #[cfg(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap")))]
    {
        critical_section::with(|cs| RADIO_HEAP.borrow_ref(cs).stats())
    }
    #[cfg(not(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap"))))]
    {
        RadioHeapStats {
            total_bytes: 0,
            free_bytes: 0,
            live_allocs: 0,
            peak_used_bytes: 0,
            failed_allocs: 0,
            reset_count: 0,
        }
    }
}

// --- Zone B C-ABI allocator hooks for `esp-radio` (when `esp-alloc/compat` is disabled) ---

/// Allocate `size` bytes from Zone B (quarantined radio heap).
///
/// # Safety
/// Caller must obey C `malloc` ABI invariants and only free the returned pointer via `free` /
/// `free_internal` / `realloc` / `realloc_internal`.
#[cfg(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap")))]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn malloc(size: usize) -> *mut u8 {
    critical_section::with(|cs| RADIO_HEAP.borrow_ref_mut(cs).alloc_with_header(size))
}

/// Allocate `size` bytes of internal SRAM from Zone B (quarantined radio heap).
///
/// # Safety
/// Same safety contract as [`malloc`].
#[cfg(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap")))]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn malloc_internal(size: usize) -> *mut u8 {
    unsafe { malloc(size) }
}

/// Free a pointer previously returned by [`malloc`] / [`calloc`] / [`realloc`].
///
/// # Safety
/// `ptr` must be null or a currently live pointer allocated from Zone B.
#[cfg(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap")))]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn free(ptr: *mut u8) {
    if ptr.is_null() {
        return;
    }
    critical_section::with(|cs| unsafe {
        RADIO_HEAP.borrow_ref_mut(cs).free_with_header(ptr);
    });
}

/// Free an internal SRAM pointer previously allocated from Zone B.
///
/// # Safety
/// Same safety contract as [`free`].
#[cfg(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap")))]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn free_internal(ptr: *mut u8) {
    unsafe { free(ptr) }
}

/// Allocate zero-initialized array storage for `number * size` bytes from Zone B.
///
/// # Safety
/// Same safety contract as [`malloc`].
#[cfg(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap")))]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn calloc(number: u32, size: usize) -> *mut u8 {
    let Some(total_bytes) = (number as usize).checked_mul(size) else {
        return core::ptr::null_mut();
    };
    let ptr = unsafe { malloc(total_bytes) };
    if !ptr.is_null() && total_bytes > 0 {
        // SAFETY: `ptr` is valid for `total_bytes` writable bytes.
        unsafe { core::ptr::write_bytes(ptr, 0, total_bytes) };
    }
    ptr
}

/// Allocate zero-initialized internal SRAM array storage from Zone B.
///
/// # Safety
/// Same safety contract as [`calloc`].
#[cfg(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap")))]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn calloc_internal(number: u32, size: usize) -> *mut u8 {
    unsafe { calloc(number, size) }
}

/// Resize a previously allocated Zone B block to `new_size` bytes.
///
/// # Safety
/// `ptr` must be null or a currently live pointer allocated from Zone B.
#[cfg(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap")))]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn realloc(ptr: *mut u8, new_size: usize) -> *mut u8 {
    critical_section::with(|cs| unsafe {
        RADIO_HEAP
            .borrow_ref_mut(cs)
            .realloc_with_header(ptr, new_size)
    })
}

/// Resize a previously allocated internal SRAM Zone B block to `new_size` bytes.
///
/// # Safety
/// Same safety contract as [`realloc`].
#[cfg(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap")))]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn realloc_internal(ptr: *mut u8, new_size: usize) -> *mut u8 {
    unsafe { realloc(ptr, new_size) }
}

/// Return free internal heap bytes available in Zone B.
///
/// # Safety
/// Safe to call from C/RTOS contexts when interrupts are enabled or disabled.
#[cfg(all(feature = "quarantined-radio-heap", not(feature = "system-radio-heap")))]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn get_free_internal_heap_size() -> usize {
    critical_section::with(|cs| {
        let guard = RADIO_HEAP.borrow_ref(cs);
        if !guard.initialized {
            0
        } else {
            guard.free_bytes
        }
    })
}
