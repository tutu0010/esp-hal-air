#![no_std]
#![recursion_limit = "256"]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is not safe with esp-hal types holding DMA/radio buffers."
)]

extern crate alloc;

pub mod error;
pub mod overlay;
pub mod prelude;
pub mod radio_heap;
pub mod sync;
pub mod system;

#[cfg(feature = "wifi")]
pub mod wifi;

#[cfg(feature = "http")]
pub mod http;

#[cfg(feature = "http-server")]
pub mod http_server;

#[cfg(feature = "http-server")]
pub mod portal;

#[cfg(feature = "mqtt")]
pub mod mqtt;

#[cfg(feature = "ble")]
pub mod ble;

#[cfg(feature = "storage")]
pub mod storage;

pub use error::{Error, Result};
pub use overlay::RadioMode;
pub use radio_heap::RadioHeapStats;
pub use static_cell::{self, ConstStaticCell, StaticCell};
pub use system::{
    Board, Core1, Core1Guard, Core1Stack, CpuClock, MemoryStats, Radio, RadioConfig, init,
    init_with_peripherals, memory_stats,
};
