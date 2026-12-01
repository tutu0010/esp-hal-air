//! Optional non-volatile Wi-Fi credential persistence backed by `esp-storage` and
//! `sequential-storage`, with Core 1 flash-cache safety guards.

use core::ops::Range;
#[cfg(multi_core)]
use core::marker::PhantomData;

use embassy_embedded_hal::adapter::BlockingAsync;
use esp_hal::{peripherals::FLASH, system::Cpu};
#[cfg(multi_core)]
use esp_hal::{
    peripherals::CPU_CTRL,
    system::{CpuControl, is_running},
};
use esp_storage::{FlashStorage, FlashStorageError};
use heapless::String;
use sequential_storage::{
    cache::{Cache, Uncached},
    map::{MapConfig, MapStorage},
};

use crate::{Error, Result};

/// Default NVS partition byte range on standard ESP32 `espflash` partition tables (`0x9000..0xF000`).
pub const DEFAULT_NVS_RANGE: Range<u32> = 0x9000..0xF000;

const KEY_WIFI_CREDENTIALS: u8 = 1;

#[repr(C, align(4))]
struct AlignedBuf<const N: usize>([u8; N]);

#[inline]
fn ensure_pro_cpu() -> Result<()> {
    if Cpu::current() != Cpu::ProCpu {
        return Err(Error::InvalidState);
    }
    Ok(())
}

/// RAII guard that parks Core 1 (`AppCpu`) if it is currently running so SPI flash cache
/// invalidation/disabling during ROM flash operations cannot fault Core 1 XIP execution.
#[cfg(multi_core)]
struct Core1FlashGuard {
    parked: bool,
    _not_send: PhantomData<*const ()>,
}

#[cfg(multi_core)]
impl Core1FlashGuard {
    fn acquire() -> Result<Self> {
        ensure_pro_cpu()?;
        let parked = if is_running(Cpu::AppCpu) {
            // SAFETY: `ensure_pro_cpu()` guarantees we are on Core 0 and parking Core 1 (`AppCpu`).
            let mut cpu_ctrl = CpuControl::new(unsafe { CPU_CTRL::steal() });
            unsafe { cpu_ctrl.park_core(Cpu::AppCpu) };
            true
        } else {
            false
        };
        Ok(Self {
            parked,
            _not_send: PhantomData,
        })
    }
}

#[cfg(multi_core)]
impl Drop for Core1FlashGuard {
    fn drop(&mut self) {
        if self.parked {
            // SAFETY: Core 1 was running and parked by `Core1FlashGuard::acquire` on Core 0.
            let mut cpu_ctrl = CpuControl::new(unsafe { CPU_CTRL::steal() });
            cpu_ctrl.unpark_core(Cpu::AppCpu);
        }
    }
}

#[cfg(not(multi_core))]
struct Core1FlashGuard;

#[cfg(not(multi_core))]
impl Core1FlashGuard {
    #[inline]
    fn acquire() -> Result<Self> {
        ensure_pro_cpu()?;
        Ok(Self)
    }
}

/// Adapter around [`FlashStorage`] that enforces Core 1 flash-cache safety on reads as well as
/// writes/erases (unlike raw `esp-storage`, which only checks/parks Core 1 on write/erase).
struct GuardedFlash<'d> {
    inner: FlashStorage<'d>,
    guard_reads: bool,
    guard_writes: bool,
}

impl embedded_storage::nor_flash::ErrorType for GuardedFlash<'_> {
    type Error = FlashStorageError;
}

impl embedded_storage::nor_flash::ReadNorFlash for GuardedFlash<'_> {
    const READ_SIZE: usize = FlashStorage::READ_SIZE;

    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> core::result::Result<(), Self::Error> {
        let _guard = if self.guard_reads {
            Some(Core1FlashGuard::acquire().map_err(|_| FlashStorageError::OtherCoreRunning)?)
        } else {
            None
        };
        self.inner.read(offset, bytes)
    }

    fn capacity(&self) -> usize {
        self.inner.capacity()
    }
}

impl embedded_storage::nor_flash::NorFlash for GuardedFlash<'_> {
    const WRITE_SIZE: usize = FlashStorage::WRITE_SIZE;
    const ERASE_SIZE: usize = FlashStorage::ERASE_SIZE;

    fn write(&mut self, offset: u32, bytes: &[u8]) -> core::result::Result<(), Self::Error> {
        let _guard = if self.guard_writes {
            Some(Core1FlashGuard::acquire().map_err(|_| FlashStorageError::OtherCoreRunning)?)
        } else {
            None
        };
        self.inner.write(offset, bytes)
    }

    fn erase(&mut self, from: u32, to: u32) -> core::result::Result<(), Self::Error> {
        let _guard = if self.guard_writes {
            Some(Core1FlashGuard::acquire().map_err(|_| FlashStorageError::OtherCoreRunning)?)
        } else {
            None
        };
        self.inner.erase(from, to)
    }
}

impl embedded_storage::nor_flash::MultiwriteNorFlash for GuardedFlash<'_> {}

/// Persisted Wi-Fi station credentials.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WifiCredentials {
    /// Network SSID (1..=32 bytes).
    pub ssid: String<32>,
    /// Network passphrase (0..=64 bytes).
    pub password: String<64>,
}

impl WifiCredentials {
    /// Construct validated [`WifiCredentials`].
    pub fn new(ssid: &str, password: &str) -> Result<Self> {
        if ssid.is_empty() || ssid.len() > 32 || password.len() > 64 {
            return Err(Error::InvalidCredentials);
        }
        let mut s = String::new();
        s.push_str(ssid).map_err(|_| Error::InvalidCredentials)?;
        let mut p = String::new();
        p.push_str(password)
            .map_err(|_| Error::InvalidCredentials)?;
        Ok(Self {
            ssid: s,
            password: p,
        })
    }

    fn encode(&self, out: &mut [u8; 98]) -> usize {
        let ssid_bytes = self.ssid.as_bytes();
        let pass_bytes = self.password.as_bytes();
        out[0] = ssid_bytes.len() as u8;
        out[1] = pass_bytes.len() as u8;
        let s_end = 2 + ssid_bytes.len();
        out[2..s_end].copy_from_slice(ssid_bytes);
        let p_end = s_end + pass_bytes.len();
        out[s_end..p_end].copy_from_slice(pass_bytes);
        p_end
    }

    fn decode(raw: &[u8]) -> Result<Self> {
        if raw.len() < 2 {
            return Err(Error::StorageError);
        }
        let ssid_len = raw[0] as usize;
        let pass_len = raw[1] as usize;
        if ssid_len == 0 || ssid_len > 32 || pass_len > 64 || raw.len() != 2 + ssid_len + pass_len
        {
            return Err(Error::StorageError);
        }
        let ssid_str = core::str::from_utf8(&raw[2..2 + ssid_len]).map_err(|_| Error::StorageError)?;
        let pass_str = core::str::from_utf8(&raw[2 + ssid_len..2 + ssid_len + pass_len])
            .map_err(|_| Error::StorageError)?;
        Self::new(ssid_str, pass_str)
    }
}

/// Wear-leveled flash store for Wi-Fi credentials using `sequential-storage`.
///
/// Automatically guards Core 1 flash-cache safety by checking that operations execute on Core 0
/// (`ProCpu`) and safely parking Core 1 (`AppCpu`) around SPI flash reads, writes, and erases
/// when Core 1 is active.
pub struct CredentialStore<'d> {
    map: MapStorage<u8, BlockingAsync<GuardedFlash<'d>>, Cache<Uncached, Uncached, Uncached, u8>>,
}

impl<'d> CredentialStore<'d> {
    /// Create a [`CredentialStore`] over the given ESP32 `FLASH` peripheral and flash byte range.
    ///
    /// `flash_range` must be sector-aligned (`4096`-byte aligned) and span at least 2 sectors.
    /// Safe to call even if Core 1 (`AppCpu`) is already active: Core 1 is parked around the
    /// initial flash-header read and [`FlashStorage::multicore_auto_park`] is enabled for all
    /// subsequent reads, writes, and erases.
    pub fn new(flash: FLASH<'d>, flash_range: Range<u32>) -> Result<Self> {
        let cfg = MapConfig::try_new(flash_range).map_err(|_| Error::StorageError)?;
        let guarded = {
            // `FlashStorage::new` reads the flash capacity header from SPI flash, so park Core 1.
            let _core1_guard = Core1FlashGuard::acquire()?;
            let storage = FlashStorage::new(flash);
            #[cfg(multi_core)]
            let storage = storage.multicore_auto_park();
            storage
        };
        Ok(Self {
            map: MapStorage::new(
                BlockingAsync::new(GuardedFlash {
                    inner: guarded,
                    guard_reads: true,
                    guard_writes: true,
                }),
                cfg,
                Cache::new_uncached(),
            ),
        })
    }

    /// Create a [`CredentialStore`] from a pre-configured [`FlashStorage`] (e.g. with multicore
    /// auto-parking enabled).
    ///
    /// Flash reads are still guarded against Core 1 cache hazards, while writes/erases follow the
    /// multi-core strategy configured on `flash`.
    pub fn from_flash_storage(flash: FlashStorage<'d>, flash_range: Range<u32>) -> Result<Self> {
        ensure_pro_cpu()?;
        let cfg = MapConfig::try_new(flash_range).map_err(|_| Error::StorageError)?;
        Ok(Self {
            map: MapStorage::new(
                BlockingAsync::new(GuardedFlash {
                    inner: flash,
                    guard_reads: true,
                    guard_writes: false,
                }),
                cfg,
                Cache::new_uncached(),
            ),
        })
    }

    /// Persist Wi-Fi credentials to flash (parking Core 1 safely if active).
    pub async fn save_wifi_credentials(&mut self, creds: &WifiCredentials) -> Result<()> {
        ensure_pro_cpu()?;
        let mut encoded = [0u8; 98];
        let len = creds.encode(&mut encoded);
        let mut buf = AlignedBuf([0u8; 128]);
        let val: &[u8] = &encoded[..len];
        self.map
            .store_item(&mut buf.0, &KEY_WIFI_CREDENTIALS, &val)
            .await
            .map_err(|_| Error::StorageError)
    }

    /// Load previously persisted Wi-Fi credentials, or `Ok(None)` if none are stored.
    ///
    /// Safely parks Core 1 if active during flash reads.
    pub async fn load_wifi_credentials(&mut self) -> Result<Option<WifiCredentials>> {
        ensure_pro_cpu()?;
        let mut buf = AlignedBuf([0u8; 128]);
        let item = self
            .map
            .fetch_item::<&[u8]>(&mut buf.0, &KEY_WIFI_CREDENTIALS)
            .await
            .map_err(|_| Error::StorageError)?;
        match item {
            Some(bytes) => Ok(Some(WifiCredentials::decode(bytes)?)),
            None => Ok(None),
        }
    }

    /// Erase persisted Wi-Fi credentials from flash (parking Core 1 safely if active).
    pub async fn clear_wifi_credentials(&mut self) -> Result<()> {
        ensure_pro_cpu()?;
        let mut buf = AlignedBuf([0u8; 128]);
        self.map
            .remove_item(&mut buf.0, &KEY_WIFI_CREDENTIALS)
            .await
            .map_err(|_| Error::StorageError)
    }
}
