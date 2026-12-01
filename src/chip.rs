//! Compile-time chip detection and hardware capability introspection.
//!
//! Powered by `esp-metadata-generated` so user crates and internal modules can inspect target
//! architecture, core count, radio capabilities, and memory ceilings without per-chip boilerplate.

/// Supported Espressif target SoCs in `esp-hal-air`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum ChipId {
    /// ESP32 (Xtensa LX6, dual-core).
    Esp32,
    /// ESP32-S3 (Xtensa LX7, dual-core).
    Esp32s3,
    /// ESP32-C3 (RISC-V, single-core).
    Esp32c3,
    /// ESP32-C6 (RISC-V, single-core Wi-Fi 6 + BLE 5.3).
    Esp32c6,
    /// ESP32-C5 (RISC-V, single-core dual-band Wi-Fi 6 + BLE 5.3).
    Esp32c5,
    /// ESP32-C61 (RISC-V, single-core Wi-Fi 6 + BLE 5.0).
    Esp32c61,
}

/// Static hardware capability snapshot for the compiled ESP32 chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChipInfo {
    /// Chip family identifier.
    pub id: ChipId,
    /// Lowercase chip identifier (e.g., `"esp32"`, `"esp32s3"`).
    pub name: &'static str,
    /// `true` for Xtensa targets (`esp32`, `esp32s3`), `false` for RISC-V.
    pub is_xtensa: bool,
    /// Number of application CPU cores (`2` on ESP32/ESP32-S3, `1` on C3/C6/C5/C61).
    pub cores: u8,
    /// `true` if the chip supports IEEE 802.11ax (Wi-Fi 6).
    pub has_wifi6: bool,
    /// `true` if the chip supports 5 GHz Wi-Fi.
    pub has_5g: bool,
    /// Maximum reclaimable internal DRAM bytes (`dram2_seg`) available for Zone B / Zone A.
    pub max_reclaimed_bytes: usize,
    /// Default Zone B quarantined radio heap size in bytes.
    pub default_radio_heap_bytes: usize,
    /// Default primary Zone A DRAM heap size in bytes.
    pub default_primary_heap_bytes: usize,
}

pub(crate) const fn parse_usize(s: &str) -> usize {
    let bytes = s.as_bytes();
    assert!(!bytes.is_empty(), "empty compile-time integer env var");
    let mut i = 0;
    let mut val = 0usize;
    while i < bytes.len() {
        let b = bytes[i];
        assert!(b >= b'0' && b <= b'9', "invalid digit in compile-time env var");
        val = val * 10 + (b - b'0') as usize;
        i += 1;
    }
    val
}

const MAX_RECLAIMED_BYTES: usize = parse_usize(env!("ESP_HAL_AIR_MAX_RECLAIMED_BYTES"));
const DEFAULT_RADIO_HEAP_BYTES: usize = parse_usize(env!("ESP_HAL_AIR_DEFAULT_RADIO_HEAP_BYTES"));
const DEFAULT_PRIMARY_HEAP_BYTES: usize = parse_usize(env!("ESP_HAL_AIR_DEFAULT_PRIMARY_HEAP_BYTES"));

#[cfg(esp32)]
const CHIP_ID: ChipId = ChipId::Esp32;
#[cfg(esp32s3)]
const CHIP_ID: ChipId = ChipId::Esp32s3;
#[cfg(esp32c3)]
const CHIP_ID: ChipId = ChipId::Esp32c3;
#[cfg(esp32c6)]
const CHIP_ID: ChipId = ChipId::Esp32c6;
#[cfg(esp32c5)]
const CHIP_ID: ChipId = ChipId::Esp32c5;
#[cfg(esp32c61)]
const CHIP_ID: ChipId = ChipId::Esp32c61;

/// Return static capability metadata for the currently compiled target chip.
pub const fn chip_info() -> ChipInfo {
    ChipInfo {
        id: CHIP_ID,
        name: env!("ESP_HAL_AIR_CHIP_NAME"),
        is_xtensa: cfg!(xtensa),
        cores: if cfg!(multi_core) { 2 } else { 1 },
        has_wifi6: cfg!(wifi_has_wifi6),
        has_5g: cfg!(wifi_has_5g),
        max_reclaimed_bytes: MAX_RECLAIMED_BYTES,
        default_radio_heap_bytes: DEFAULT_RADIO_HEAP_BYTES,
        default_primary_heap_bytes: DEFAULT_PRIMARY_HEAP_BYTES,
    }
}
