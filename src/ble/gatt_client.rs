//! Ergonomic BLE Central GATT Client backed by `trouble-host` and the
//! Quarantined Overlay & Epoch-Lease runtime.

use core::{
    cell::RefCell,
    future::{Future, poll_fn},
    mem::ManuallyDrop,
    ops::RangeInclusive,
    sync::atomic::{AtomicBool, Ordering},
    task::Poll,
};

use embassy_futures::select::{Either, Either3, select, select3};
use embassy_sync::{
    blocking_mutex::{Mutex as BlockingMutex, raw::CriticalSectionRawMutex},
    waitqueue::AtomicWaker,
};
use embassy_time::{Duration, Timer};
use heapless::Vec;
use trouble_host::{
    attribute::{Characteristic, CharacteristicProp, CharacteristicProps, Uuid as TroubleUuid},
    connection::Connection,
    gatt::{GattClient, Notification, NotificationListener, ServiceHandle},
    prelude::DefaultPacketPool,
    types::gatt_traits::{AsGatt, FromGatt},
};

use crate::{
    Error, Result,
    ble::{BleUuid, gatt_server::GattProps},
    overlay::{self, BleController, BleLease, RadioMode},
};

/// Discovered remote GATT service returned by [`BleGattClient::services`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BleService {
    inner: ServiceHandle,
}

impl BleService {
    /// Service UUID.
    pub fn uuid(&self) -> BleUuid {
        BleUuid::from(&self.inner.uuid())
    }

    /// Inclusive ATT attribute handle range belonging to this service.
    pub fn handle_range(&self) -> RangeInclusive<u16> {
        self.inner.handle_range()
    }

    /// Reference to the underlying `trouble_host::gatt::ServiceHandle`.
    pub const fn raw(&self) -> &ServiceHandle {
        &self.inner
    }
}

/// Discovered remote GATT characteristic handle.
#[derive(Debug, PartialEq)]
pub struct BleRemoteChar {
    inner: Characteristic<[u8]>,
    uuid: Option<BleUuid>,
}

impl BleRemoteChar {
    /// ATT value handle on the remote GATT server.
    pub const fn handle(&self) -> u16 {
        self.inner.handle
    }

    /// ATT CCCD descriptor handle, if discovered.
    pub const fn cccd_handle(&self) -> Option<u16> {
        self.inner.cccd_handle
    }

    /// Characteristic UUID if looked up via [`BleGattClient::characteristic`].
    ///
    /// Note: `trouble-host` 0.6.0's bulk [`BleGattClient::characteristics`] enumeration omits
    /// declaration UUIDs, so `uuid()` returns `None` for bulk-enumerated handles.
    pub const fn uuid(&self) -> Option<BleUuid> {
        self.uuid
    }

    /// Characteristic property bitflags.
    pub fn props(&self) -> GattProps {
        GattProps::from_raw(self.inner.props.to_raw())
    }

    /// Returns `true` if the characteristic is readable.
    pub fn can_read(&self) -> bool {
        self.inner.props.any(&[CharacteristicProp::Read])
    }

    /// Returns `true` if the characteristic supports Write With Response.
    pub fn can_write(&self) -> bool {
        self.inner.props.any(&[CharacteristicProp::Write])
    }

    /// Returns `true` if the characteristic supports Write Without Response.
    pub fn can_write_without_response(&self) -> bool {
        self.inner
            .props
            .any(&[CharacteristicProp::WriteWithoutResponse])
    }

    /// Returns `true` if the characteristic supports Notifications.
    pub fn can_notify(&self) -> bool {
        self.inner.props.any(&[CharacteristicProp::Notify])
    }

    /// Returns `true` if the characteristic supports Indications.
    pub fn can_indicate(&self) -> bool {
        self.inner.props.any(&[CharacteristicProp::Indicate])
    }

    /// Reference to the underlying `trouble_host::attribute::Characteristic`.
    pub const fn raw(&self) -> &Characteristic<[u8]> {
        &self.inner
    }
}

/// Notification or indication payload received on [`BleNotificationStream`].
#[derive(Debug, Clone, PartialEq)]
pub struct BleNotification {
    inner: Notification<512>,
}

impl BleNotification {
    /// Payload bytes received from the peripheral.
    pub fn data(&self) -> &[u8] {
        self.inner.as_ref()
    }

    /// Interpret the payload as UTF-8 text.
    pub fn as_str(&self) -> Result<&str> {
        core::str::from_utf8(self.data()).map_err(|_| Error::BleError)
    }

    /// Decode the payload into a typed `FromGatt` value.
    pub fn value<T: FromGatt>(&self) -> Result<T> {
        T::from_gatt(self.data()).map_err(|_| Error::BleError)
    }
}

impl AsRef<[u8]> for BleNotification {
    fn as_ref(&self) -> &[u8] {
        self.data()
    }
}

struct TaskGuard<'a>(&'a AtomicBool, &'a AtomicWaker);

impl Drop for TaskGuard<'_> {
    fn drop(&mut self) {
        self.0.store(false, Ordering::Release);
        self.1.wake();
    }
}

type CharPropsCache = Option<(RangeInclusive<u16>, Vec<(u16, CharacteristicProps), 32>)>;

/// Epoch-leased BLE Central GATT Client.
///
/// Automatically pumps the underlying `trouble-host` GATT client RX task during sequential calls,
/// or can be driven concurrently via [`BleGattClient::run`] / [`super::BleConnection::with_gatt_client`].
/// Every async operation cancels immediately with `Err(Error::RadioStopped)` if the BLE session
/// drains or stops, and returns `Err(Error::BleError)` if the peer disconnects.
pub struct BleGattClient<const MAX_SERVICES: usize = 16> {
    inner: ManuallyDrop<GattClient<'static, BleController, DefaultPacketPool, MAX_SERVICES>>,
    conn: ManuallyDrop<Connection<'static, DefaultPacketPool>>,
    task_active: AtomicBool,
    run_active: AtomicBool,
    driver_waker: AtomicWaker,
    char_props_cache: BlockingMutex<CriticalSectionRawMutex, RefCell<CharPropsCache>>,
    epoch: u32,
    _lease: BleLease<'static>,
}

impl<const MAX_SERVICES: usize> Drop for BleGattClient<MAX_SERVICES> {
    fn drop(&mut self) {
        // SAFETY: `inner` and `conn` are dropped strictly before `_lease` drops at end of `Drop`.
        unsafe {
            ManuallyDrop::drop(&mut self.inner);
            ManuallyDrop::drop(&mut self.conn);
        }
    }
}

impl<const MAX_SERVICES: usize> BleGattClient<MAX_SERVICES> {
    pub(crate) fn new(
        inner: GattClient<'static, BleController, DefaultPacketPool, MAX_SERVICES>,
        conn: Connection<'static, DefaultPacketPool>,
        epoch: u32,
        lease: BleLease<'static>,
    ) -> Self {
        Self {
            inner: ManuallyDrop::new(inner),
            conn: ManuallyDrop::new(conn),
            task_active: AtomicBool::new(false),
            run_active: AtomicBool::new(false),
            driver_waker: AtomicWaker::new(),
            char_props_cache: BlockingMutex::new(RefCell::new(None)),
            epoch,
            _lease: lease,
        }
    }

    /// Returns the monotonic BLE session epoch bound to this client.
    pub const fn epoch(&self) -> u32 {
        self.epoch
    }

    /// Returns `true` if the underlying BLE link is still connected.
    pub fn is_connected(&self) -> bool {
        self.conn.is_connected()
    }

    /// Drive `fut` while ensuring `self.inner.task()` is being polled either by a concurrent
    /// [`BleGattClient::run`] task or inline for the duration of `fut`.
    async fn drive_while<R>(&self, fut: impl Future<Output = R>) -> Result<R> {
        let mut fut = core::pin::pin!(fut);
        loop {
            if !overlay::is_epoch_active_in(self.epoch, RadioMode::Ble) {
                return Err(Error::RadioStopped);
            }
            if !self.conn.is_connected() {
                return Err(Error::BleError);
            }
            if self
                .task_active
                .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
                .is_ok()
            {
                let _guard = TaskGuard(&self.task_active, &self.driver_waker);
                let disconnect_watch = async {
                    while self.conn.is_connected() {
                        Timer::after_millis(100).await;
                    }
                };
                match select3(
                    fut.as_mut(),
                    select(self.inner.task(), disconnect_watch),
                    overlay::wait_epoch_draining(self.epoch, RadioMode::Ble),
                )
                .await
                {
                    Either3::First(res) => return Ok(res),
                    Either3::Second(_) => return Err(Error::BleError),
                    Either3::Third(()) => return Err(Error::RadioStopped),
                }
            } else {
                let wait_driver_free = poll_fn(|cx| {
                    if !self.task_active.load(Ordering::Acquire) {
                        return Poll::Ready(());
                    }
                    self.driver_waker.register(cx.waker());
                    if !self.task_active.load(Ordering::Acquire) {
                        Poll::Ready(())
                    } else {
                        Poll::Pending
                    }
                });
                let disconnect_watch = async {
                    while self.conn.is_connected() {
                        Timer::after_millis(100).await;
                    }
                };
                match select3(
                    fut.as_mut(),
                    select(wait_driver_free, disconnect_watch),
                    overlay::wait_epoch_draining(self.epoch, RadioMode::Ble),
                )
                .await
                {
                    Either3::First(res) => return Ok(res),
                    Either3::Second(Either::First(())) => continue,
                    Either3::Second(Either::Second(())) => return Err(Error::BleError),
                    Either3::Third(()) => return Err(Error::RadioStopped),
                }
            }
        }
    }

    /// Explicitly run the background GATT client RX dispatcher until the connection closes or
    /// the BLE session stops.
    ///
    /// Note: Sequential calls (`services`, `read`, `write`, `subscribe`, `next`) automatically
    /// drive the RX dispatcher when `run()` is not active; use `run()` (or
    /// [`super::BleConnection::with_gatt_client`]) when executing concurrent operations such as
    /// receiving notifications in one future while writing in another.
    pub async fn run(&self) -> Result<()> {
        if !overlay::is_epoch_active_in(self.epoch, RadioMode::Ble) {
            return Err(Error::RadioStopped);
        }
        if !self.conn.is_connected() {
            return Err(Error::BleError);
        }
        if self
            .run_active
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            return Err(Error::Busy);
        }
        let _run_guard = TaskGuard(&self.run_active, &self.driver_waker);

        while self
            .task_active
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            if !overlay::is_epoch_active_in(self.epoch, RadioMode::Ble) {
                return Err(Error::RadioStopped);
            }
            if !self.conn.is_connected() {
                return Err(Error::BleError);
            }
            let wait_driver_free = poll_fn(|cx| {
                if !self.task_active.load(Ordering::Acquire) {
                    return Poll::Ready(());
                }
                self.driver_waker.register(cx.waker());
                if !self.task_active.load(Ordering::Acquire) {
                    Poll::Ready(())
                } else {
                    Poll::Pending
                }
            });
            let disconnect_watch = async {
                while self.conn.is_connected() {
                    Timer::after_millis(100).await;
                }
            };
            match select3(
                wait_driver_free,
                disconnect_watch,
                overlay::wait_epoch_draining(self.epoch, RadioMode::Ble),
            )
            .await
            {
                Either3::First(()) => {}
                Either3::Second(()) => return Err(Error::BleError),
                Either3::Third(()) => return Err(Error::RadioStopped),
            }
        }

        let _guard = TaskGuard(&self.task_active, &self.driver_waker);
        let disconnect_watch = async {
            while self.conn.is_connected() {
                Timer::after_millis(100).await;
            }
        };
        match select3(
            self.inner.task(),
            disconnect_watch,
            overlay::wait_epoch_draining(self.epoch, RadioMode::Ble),
        )
        .await
        {
            Either3::First(Ok(())) | Either3::Second(()) => Err(Error::BleError),
            Either3::First(Err(_)) => Err(Error::BleError),
            Either3::Third(()) => Err(Error::RadioStopped),
        }
    }

    /// Discover all primary GATT services on the remote peripheral.
    pub async fn services(&self) -> Result<Vec<BleService, MAX_SERVICES>> {
        let raw = self
            .drive_while(self.inner.services())
            .await?
            .map_err(|_| Error::BleError)?;
        let mut out = Vec::new();
        for svc in raw {
            out.push(BleService { inner: svc })
                .map_err(|_| Error::BleError)?;
        }
        Ok(out)
    }

    /// Discover primary GATT services matching `uuid`.
    pub async fn services_by_uuid(
        &self,
        uuid: impl Into<BleUuid>,
    ) -> Result<Vec<BleService, MAX_SERVICES>> {
        let trouble_uuid: TroubleUuid = uuid.into().into();
        let raw = self
            .drive_while(self.inner.services_by_uuid(&trouble_uuid))
            .await?
            .map_err(|_| Error::BleError)?;
        let mut out = Vec::new();
        for svc in raw {
            out.push(BleService { inner: svc })
                .map_err(|_| Error::BleError)?;
        }
        Ok(out)
    }

    /// Discover up to `N` characteristics within `service`.
    pub async fn characteristics<const N: usize>(
        &self,
        service: &BleService,
    ) -> Result<Vec<BleRemoteChar, N>> {
        let raw = self
            .drive_while(self.inner.characteristics::<N>(&service.inner))
            .await?
            .map_err(|_| Error::BleError)?;
        let mut out = Vec::new();
        let mut cached = Vec::<(u16, CharacteristicProps), 32>::new();
        for ch in raw {
            let _ = cached.push((ch.handle, ch.props));
            out.push(BleRemoteChar {
                inner: ch,
                uuid: None,
            })
            .map_err(|_| Error::BleError)?;
        }
        self.char_props_cache.lock(|cell| {
            *cell.borrow_mut() = Some((service.handle_range(), cached));
        });
        Ok(out)
    }

    fn cached_char_props(&self, service: &BleService, handle: u16) -> Option<CharacteristicProps> {
        let range = service.handle_range();
        self.char_props_cache.lock(|cell| {
            let guard = cell.borrow();
            let (cached_range, entries) = guard.as_ref()?;
            if *cached_range != range {
                return None;
            }
            entries
                .iter()
                .find(|(h, _)| *h == handle)
                .map(|(_, props)| *props)
        })
    }

    /// Look up a specific characteristic inside `service` by UUID (also discovering its CCCD if
    /// notify/indicate is supported).
    pub async fn characteristic(
        &self,
        service: &BleService,
        uuid: impl Into<BleUuid>,
    ) -> Result<BleRemoteChar> {
        let ble_uuid = uuid.into();
        let trouble_uuid: TroubleUuid = ble_uuid.into();
        let mut ch = self
            .drive_while(
                self.inner
                    .characteristic_by_uuid::<[u8]>(&service.inner, &trouble_uuid),
            )
            .await?
            .map_err(|_| Error::BleError)?;
        // `trouble-host` 0.6.0's `characteristic_by_uuid` overwrites `props` with the following
        // characteristic's properties when the target has a CCCD; recover accurate `props` from
        // the per-service cache or `characteristics()` when a CCCD is present.
        if ch.cccd_handle.is_some() {
            if let Some(props) = self.cached_char_props(service, ch.handle) {
                ch.props = props;
            } else if let Ok(chars) = self.characteristics::<32>(service).await
                && let Some(matched) = chars.iter().find(|c| c.handle() == ch.handle)
            {
                ch.props = matched.inner.props;
            }
        }
        Ok(BleRemoteChar {
            inner: ch,
            uuid: Some(ble_uuid),
        })
    }

    /// Read a characteristic's raw bytes into `dest` (automatically using ATT Read Blob if longer
    /// than `ATT_MTU - 1`). Returns the number of bytes written to `dest`.
    pub async fn read_bytes(&self, ch: &BleRemoteChar, dest: &mut [u8]) -> Result<usize> {
        self.drive_while(self.inner.read_characteristic_long(&ch.inner, dest))
            .await?
            .map_err(|_| Error::BleError)
    }

    /// Read and decode a typed `FromGatt` value from `ch`.
    pub async fn read<T: FromGatt>(&self, ch: &BleRemoteChar) -> Result<T> {
        if T::MAX_SIZE <= 32 {
            let mut buf = [0u8; 32];
            let cap = T::MAX_SIZE.max(1);
            let n = self.read_bytes(ch, &mut buf[..cap]).await?;
            T::from_gatt(&buf[..n]).map_err(|_| Error::BleError)
        } else if T::MAX_SIZE <= 64 {
            let mut buf = [0u8; 64];
            let n = self.read_bytes(ch, &mut buf[..T::MAX_SIZE]).await?;
            T::from_gatt(&buf[..n]).map_err(|_| Error::BleError)
        } else {
            let mut buf = [0u8; 256];
            let cap = T::MAX_SIZE.min(buf.len());
            let n = self.read_bytes(ch, &mut buf[..cap]).await?;
            T::from_gatt(&buf[..n]).map_err(|_| Error::BleError)
        }
    }

    /// Read a characteristic within `service` directly by UUID into `dest`.
    pub async fn read_by_uuid(
        &self,
        service: &BleService,
        uuid: impl Into<BleUuid>,
        dest: &mut [u8],
    ) -> Result<usize> {
        let trouble_uuid: TroubleUuid = uuid.into().into();
        self.drive_while(
            self.inner
                .read_characteristic_by_uuid(&service.inner, &trouble_uuid, dest),
        )
        .await?
        .map_err(|_| Error::BleError)
    }

    /// Write raw bytes to `ch` using GATT Write Request (waits for ATT Write Response).
    pub async fn write_bytes(&self, ch: &BleRemoteChar, data: &[u8]) -> Result<()> {
        self.drive_while(self.inner.write_characteristic(&ch.inner, data))
            .await?
            .map_err(|_| Error::BleError)
    }

    /// Encode and write a typed `AsGatt` value to `ch` using GATT Write Request.
    pub async fn write<T: AsGatt + ?Sized>(&self, ch: &BleRemoteChar, value: &T) -> Result<()> {
        self.write_bytes(ch, value.as_gatt()).await
    }

    /// Write raw bytes to `ch` using GATT Write Without Response.
    pub async fn write_without_response(&self, ch: &BleRemoteChar, data: &[u8]) -> Result<()> {
        self.drive_while(
            self.inner
                .write_characteristic_without_response(&ch.inner, data),
        )
        .await?
        .map_err(|_| Error::BleError)
    }

    /// Enable GATT Notifications on `ch`'s CCCD and return an async notification stream.
    pub async fn subscribe(
        &self,
        ch: &BleRemoteChar,
    ) -> Result<BleNotificationStream<'_, MAX_SERVICES>> {
        let listener = self
            .drive_while(self.inner.subscribe(&ch.inner, false))
            .await?
            .map_err(|_| Error::BleError)?;
        Ok(BleNotificationStream {
            client: self,
            inner: listener,
            is_indication: false,
        })
    }

    /// Enable GATT Indications on `ch`'s CCCD and return an async indication stream that
    /// automatically sends ATT Handle Value Confirmations.
    pub async fn subscribe_indications(
        &self,
        ch: &BleRemoteChar,
    ) -> Result<BleNotificationStream<'_, MAX_SERVICES>> {
        let listener = self
            .drive_while(self.inner.subscribe(&ch.inner, true))
            .await?
            .map_err(|_| Error::BleError)?;
        Ok(BleNotificationStream {
            client: self,
            inner: listener,
            is_indication: true,
        })
    }

    /// Disable notifications/indications (`0x0000`) on `ch`'s CCCD.
    pub async fn unsubscribe(&self, ch: &BleRemoteChar) -> Result<()> {
        self.drive_while(self.inner.unsubscribe(&ch.inner))
            .await?
            .map_err(|_| Error::BleError)
    }

    /// Manually send an ATT Handle Value Confirmation.
    pub async fn confirm_indication(&self) -> Result<()> {
        self.drive_while(self.inner.confirm_indication())
            .await?
            .map_err(|_| Error::BleError)
    }

    /// Escape hatch returning a reference to the underlying `trouble_host::gatt::GattClient`.
    pub fn raw(&self) -> &GattClient<'static, BleController, DefaultPacketPool, MAX_SERVICES> {
        &self.inner
    }
}

/// Async stream of incoming GATT notifications or indications for a subscribed characteristic.
pub struct BleNotificationStream<'client, const MAX_SERVICES: usize = 16> {
    client: &'client BleGattClient<MAX_SERVICES>,
    inner: NotificationListener<'client, 512>,
    is_indication: bool,
}

impl<const MAX_SERVICES: usize> BleNotificationStream<'_, MAX_SERVICES> {
    /// Wait for the next notification or indication payload.
    ///
    /// Automatically sends an ATT confirmation when subscribed via
    /// [`BleGattClient::subscribe_indications`], and cancels cleanly with
    /// `Err(Error::RadioStopped)` if the BLE session stops.
    pub async fn next(&mut self) -> Result<BleNotification> {
        let notif = self.client.drive_while(self.inner.next()).await?;
        if self.is_indication {
            self.client.confirm_indication().await?;
        }
        Ok(BleNotification { inner: notif })
    }

    /// Wait for the next notification/indication up to `timeout`, returning `Ok(None)` on timeout.
    pub async fn next_with_timeout(&mut self, timeout: Duration) -> Result<Option<BleNotification>> {
        match select(self.next(), Timer::after(timeout)).await {
            Either::First(res) => res.map(Some),
            Either::Second(()) => Ok(None),
        }
    }
}
