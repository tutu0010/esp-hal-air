//! Cross-core synchronization primitives pre-bound to [`CriticalSectionRawMutex`].
//!
//! Because ESP32 is a dual-core MCU (Core 0 / `ProCpu` + Core 1 / `AppCpu`), synchronization
//! primitives shared between Core 0 async tasks and Core 1 workloads must use
//! [`CriticalSectionRawMutex`] rather than single-core mutexes (`NoopRawMutex` or
//! `ThreadModeRawMutex`).

pub use embassy_sync;
pub use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
pub use embassy_sync::lazy_lock::LazyLock;
pub use embassy_sync::once_lock::OnceLock;
pub use embassy_sync::pubsub::WaitResult;
pub use embassy_sync::semaphore::Semaphore;

/// Cross-core async MPMC bounded channel using [`CriticalSectionRawMutex`].
pub type Channel<T, const N: usize> = embassy_sync::channel::Channel<CriticalSectionRawMutex, T, N>;
/// Sender handle for [`Channel`].
pub type Sender<'a, T, const N: usize> =
    embassy_sync::channel::Sender<'a, CriticalSectionRawMutex, T, N>;
/// Receiver handle for [`Channel`].
pub type Receiver<'a, T, const N: usize> =
    embassy_sync::channel::Receiver<'a, CriticalSectionRawMutex, T, N>;
/// Type-erased sender handle for [`Channel`].
pub type DynamicSender<'a, T> = embassy_sync::channel::DynamicSender<'a, T>;
/// Type-erased receiver handle for [`Channel`].
pub type DynamicReceiver<'a, T> = embassy_sync::channel::DynamicReceiver<'a, T>;

/// Cross-core single-slot async signal using [`CriticalSectionRawMutex`].
pub type Signal<T> = embassy_sync::signal::Signal<CriticalSectionRawMutex, T>;

/// Cross-core async mutual-exclusion lock using [`CriticalSectionRawMutex`].
pub type Mutex<T> = embassy_sync::mutex::Mutex<CriticalSectionRawMutex, T>;
/// Async guard returned by [`Mutex::lock`].
pub type MutexGuard<'a, T> = embassy_sync::mutex::MutexGuard<'a, CriticalSectionRawMutex, T>;

/// Cross-core async reader-writer lock using [`CriticalSectionRawMutex`].
pub type RwLock<T> = embassy_sync::rwlock::RwLock<CriticalSectionRawMutex, T>;
/// Read guard returned by [`RwLock::read`].
pub type RwLockReadGuard<'a, T> =
    embassy_sync::rwlock::RwLockReadGuard<'a, CriticalSectionRawMutex, T>;
/// Write guard returned by [`RwLock::write`].
pub type RwLockWriteGuard<'a, T> =
    embassy_sync::rwlock::RwLockWriteGuard<'a, CriticalSectionRawMutex, T>;

/// Cross-core blocking mutex using [`CriticalSectionRawMutex`].
pub type BlockingMutex<T> = embassy_sync::blocking_mutex::Mutex<CriticalSectionRawMutex, T>;

/// Cross-core latest-value broadcast channel using [`CriticalSectionRawMutex`].
pub type Watch<T, const N: usize> = embassy_sync::watch::Watch<CriticalSectionRawMutex, T, N>;
/// Sender handle for [`Watch`].
pub type WatchSender<'a, T, const N: usize> =
    embassy_sync::watch::Sender<'a, CriticalSectionRawMutex, T, N>;
/// Receiver handle for [`Watch`].
pub type WatchReceiver<'a, T, const N: usize> =
    embassy_sync::watch::Receiver<'a, CriticalSectionRawMutex, T, N>;

/// Cross-core pub-sub broadcast channel using [`CriticalSectionRawMutex`].
pub type PubSubChannel<T, const CAP: usize, const SUBS: usize, const PUBS: usize> =
    embassy_sync::pubsub::PubSubChannel<CriticalSectionRawMutex, T, CAP, SUBS, PUBS>;
/// Publisher handle for [`PubSubChannel`].
pub type Publisher<'a, T, const CAP: usize, const SUBS: usize, const PUBS: usize> =
    embassy_sync::pubsub::Publisher<'a, CriticalSectionRawMutex, T, CAP, SUBS, PUBS>;
/// Subscriber handle for [`PubSubChannel`].
pub type Subscriber<'a, T, const CAP: usize, const SUBS: usize, const PUBS: usize> =
    embassy_sync::pubsub::Subscriber<'a, CriticalSectionRawMutex, T, CAP, SUBS, PUBS>;

/// Cross-core byte stream pipe using [`CriticalSectionRawMutex`].
pub type Pipe<const N: usize> = embassy_sync::pipe::Pipe<CriticalSectionRawMutex, N>;
/// Reader handle for [`Pipe`].
pub type PipeReader<'a, const N: usize> = embassy_sync::pipe::Reader<'a, CriticalSectionRawMutex, N>;
/// Writer handle for [`Pipe`].
pub type PipeWriter<'a, const N: usize> = embassy_sync::pipe::Writer<'a, CriticalSectionRawMutex, N>;

/// Cross-core greedy semaphore using [`CriticalSectionRawMutex`].
pub type GreedySemaphore = embassy_sync::semaphore::GreedySemaphore<CriticalSectionRawMutex>;
/// Cross-core fair FIFO semaphore using [`CriticalSectionRawMutex`].
pub type FairSemaphore<const N: usize> =
    embassy_sync::semaphore::FairSemaphore<CriticalSectionRawMutex, N>;
