//! Ergonomic BLE Peripheral GATT Server backed by `trouble-host` and the
//! Quarantined Overlay & Epoch-Lease runtime.

use core::{
    mem::ManuallyDrop,
    ops::{BitOr, BitOrAssign},
};

use embassy_futures::select::{Either, select};
use esp_sync::RawMutex as TroubleRawMutex;
pub use trouble_host::att::AttErrorCode;
use trouble_host::{
    attribute::{
        AttributeTable, Characteristic, CharacteristicProp, CharacteristicProps, Service,
        ServiceBuilder,
    },
    gatt::{GattConnection, GattConnectionEvent, GattEvent, ReadEvent, WriteEvent},
    prelude::{AttributeServer, DefaultPacketPool},
    types::gatt_traits::{AsGatt, FromGatt},
};

use crate::{
    Error, Result,
    ble::{BleAddress, BleUuid},
    overlay::{self, BLE_CONNS, BleLease, RadioMode},
};

/// Characteristic property bitflags for [`GattServiceBuilder`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GattProps(u8);

impl GattProps {
    /// Broadcast property (`0x01`).
    pub const BROADCAST: Self = Self(CharacteristicProp::Broadcast as u8);
    /// Read property (`0x02`).
    pub const READ: Self = Self(CharacteristicProp::Read as u8);
    /// Write Without Response property (`0x04`).
    pub const WRITE_WITHOUT_RESPONSE: Self = Self(CharacteristicProp::WriteWithoutResponse as u8);
    /// Write (with response) property (`0x08`).
    pub const WRITE: Self = Self(CharacteristicProp::Write as u8);
    /// Notify property (`0x10`, automatically allocates a CCCD descriptor).
    pub const NOTIFY: Self = Self(CharacteristicProp::Notify as u8);
    /// Indicate property (`0x20`, automatically allocates a CCCD descriptor).
    pub const INDICATE: Self = Self(CharacteristicProp::Indicate as u8);
    /// Authenticated signed write property (`0x40`).
    pub const AUTHENTICATED_WRITE: Self = Self(CharacteristicProp::AuthenticatedWrite as u8);
    /// Extended properties (`0x80`).
    pub const EXTENDED: Self = Self(CharacteristicProp::Extended as u8);

    /// Convenience combination: `READ | WRITE`.
    pub const READ_WRITE: Self = Self(Self::READ.0 | Self::WRITE.0);
    /// Convenience combination: `READ | NOTIFY`.
    pub const READ_NOTIFY: Self = Self(Self::READ.0 | Self::NOTIFY.0);
    /// Convenience combination: `READ | INDICATE`.
    pub const READ_INDICATE: Self = Self(Self::READ.0 | Self::INDICATE.0);
    /// Convenience combination: `READ | WRITE | NOTIFY`.
    pub const READ_WRITE_NOTIFY: Self = Self(Self::READ.0 | Self::WRITE.0 | Self::NOTIFY.0);

    /// Construct from raw ATT characteristic property bits.
    pub const fn from_raw(bits: u8) -> Self {
        Self(bits)
    }

    /// Returns the raw ATT characteristic property bitmask.
    pub const fn to_raw(self) -> u8 {
        self.0
    }

    /// Returns `true` if notifications or indications are enabled (CCCD present).
    pub const fn has_cccd(self) -> bool {
        (self.0 & (Self::NOTIFY.0 | Self::INDICATE.0)) != 0
    }
}

impl BitOr for GattProps {
    type Output = Self;

    fn bitor(self, rhs: Self) -> Self::Output {
        Self(self.0 | rhs.0)
    }
}

impl BitOrAssign for GattProps {
    fn bitor_assign(&mut self, rhs: Self) {
        self.0 |= rhs.0;
    }
}

impl From<GattProps> for CharacteristicProps {
    fn from(value: GattProps) -> Self {
        CharacteristicProps::from(value.0)
    }
}

/// Safe zero-`unsafe` slice splitter for backing variable-length GATT characteristics.
///
/// Pass a single stack/heap byte array (e.g. `let mut storage = [0u8; 256];`) and carve
/// disjoint `&'d mut [u8]` slices for multiple characteristics without `unsafe`.
pub struct GattBuffer<'d> {
    remaining: &'d mut [u8],
}

impl<'d> GattBuffer<'d> {
    /// Create a [`GattBuffer`] over `backing`.
    pub fn new(backing: &'d mut [u8]) -> Self {
        Self { remaining: backing }
    }

    /// Allocate a mutable slice of `len` bytes from the remaining buffer.
    ///
    /// Returns `Err(Error::BleError)` if fewer than `len` bytes remain.
    pub fn alloc(&mut self, len: usize) -> Result<&'d mut [u8]> {
        if len > self.remaining.len() {
            return Err(Error::BleError);
        }
        let slice = core::mem::take(&mut self.remaining);
        let (head, tail) = slice.split_at_mut(len);
        self.remaining = tail;
        Ok(head)
    }

    /// Returns the number of unallocated bytes remaining.
    pub fn remaining(&self) -> usize {
        self.remaining.len()
    }
}

/// Dummy `Sized` wrapper allowing variable-length `&[u8]` characteristics in `AttributeTable`.
struct VarBytes<'a>(&'a [u8]);

impl AsGatt for VarBytes<'_> {
    const MIN_SIZE: usize = 0;
    const MAX_SIZE: usize = usize::MAX;

    fn as_gatt(&self) -> &[u8] {
        self.0
    }
}

/// Typed handle to a characteristic registered in a [`GattTable`] / [`GattServer`].
#[derive(Debug, PartialEq)]
pub struct GattChar<T: AsGatt + ?Sized> {
    inner: Characteristic<T>,
    uuid: BleUuid,
}

impl<T: AsGatt + Clone> Clone for GattChar<T> {
    fn clone(&self) -> Self {
        Self {
            inner: self.inner.clone(),
            uuid: self.uuid,
        }
    }
}

impl<T: AsGatt + Copy> Copy for GattChar<T> {}

impl<T: AsGatt + ?Sized> GattChar<T> {
    /// ATT value handle assigned to this characteristic.
    pub const fn handle(&self) -> u16 {
        self.inner.handle
    }

    /// ATT CCCD descriptor handle, if the characteristic supports notify or indicate.
    pub const fn cccd_handle(&self) -> Option<u16> {
        self.inner.cccd_handle
    }

    /// Characteristic UUID.
    pub const fn uuid(&self) -> BleUuid {
        self.uuid
    }

    /// Erase the typed value representation into a raw byte-slice characteristic handle.
    pub fn to_raw(self) -> GattChar<[u8]> {
        GattChar {
            inner: self.inner.to_raw(),
            uuid: self.uuid,
        }
    }

    /// Reference to the underlying `trouble_host::attribute::Characteristic`.
    pub const fn raw(&self) -> &Characteristic<T> {
        &self.inner
    }

    /// Update the server attribute value and notify a subscribed GATT client.
    pub async fn notify(&self, conn: &BleGattConnection<'_>, value: &T) -> Result<()> {
        conn.notify(self, value).await
    }

    /// Update the server attribute value and send an ATT indication to a subscribed GATT client.
    pub async fn indicate(&self, conn: &BleGattConnection<'_>, value: &T) -> Result<()> {
        conn.indicate(self, value).await
    }

    /// Update the characteristic value inside `server` without sending a notification.
    pub fn set<const MAX_ATTRS: usize, const MAX_CCCD: usize>(
        &self,
        server: &GattServer<'_, MAX_ATTRS, MAX_CCCD>,
        value: &T,
    ) -> Result<()> {
        server.set(self, value)
    }

    /// Read the current characteristic value from `server`.
    pub fn get<const MAX_ATTRS: usize, const MAX_CCCD: usize>(
        &self,
        server: &GattServer<'_, MAX_ATTRS, MAX_CCCD>,
    ) -> Result<T>
    where
        T: FromGatt,
    {
        server.get(self)
    }
}

/// Builder for a BLE GATT attribute table (default capacity: 32 attributes).
pub struct GattTable<'d, const MAX_ATTRS: usize = 32> {
    inner: AttributeTable<'d, TroubleRawMutex, MAX_ATTRS>,
}

impl<const MAX_ATTRS: usize> Default for GattTable<'_, MAX_ATTRS> {
    fn default() -> Self {
        Self::new()
    }
}

impl<'d, const MAX_ATTRS: usize> GattTable<'d, MAX_ATTRS> {
    /// Create an empty GATT attribute table.
    pub fn new() -> Self {
        Self {
            inner: AttributeTable::new(),
        }
    }

    /// Returns the number of attributes currently registered in the table.
    pub fn len(&self) -> usize {
        self.inner.len()
    }

    /// Returns `true` if no attributes have been added yet.
    pub fn is_empty(&self) -> bool {
        self.inner.is_empty()
    }

    /// Returns the remaining attribute slots before hitting `MAX_ATTRS`.
    pub fn remaining(&self) -> usize {
        MAX_ATTRS.saturating_sub(self.inner.len())
    }

    /// Add standard GAP (`0x1800`) and GATT (`0x1801`) services with the given device name.
    ///
    /// Unlike `trouble_host::gap::GapConfig`, this borrows `device_name` directly without using
    /// a process-wide `StaticCell`, so it can be called safely across multiple BLE sessions.
    pub fn add_gap_service(&mut self, device_name: &'d str) -> Result<()> {
        // GAP service (1) + Device Name decl/val (2) + Appearance decl/val (2) + GATT service (1) = 6
        if self.remaining() < 6 {
            return Err(Error::BleError);
        }
        let mut gap = self.inner.add_service(Service::new(bt_hci::uuid::service::GAP));
        gap.add_characteristic_ro(bt_hci::uuid::characteristic::DEVICE_NAME, device_name);
        gap.add_characteristic_ro::<[u8; 2], _>(
            bt_hci::uuid::characteristic::APPEARANCE,
            &[0u8, 0u8],
        );
        gap.build();
        self.inner.add_service(Service::new(bt_hci::uuid::service::GATT));
        Ok(())
    }

    /// Begin adding a primary GATT service with `uuid`.
    pub fn add_service(
        &mut self,
        uuid: impl Into<BleUuid>,
    ) -> Result<GattServiceBuilder<'_, 'd, MAX_ATTRS>> {
        let rem = self.remaining();
        if rem < 1 {
            return Err(Error::BleError);
        }
        let uuid = uuid.into();
        let builder = self.inner.add_service(Service::new(uuid));
        Ok(GattServiceBuilder {
            inner: builder,
            remaining: rem - 1,
        })
    }

    /// Build a [`GattServer`] ready to handle incoming BLE connections.
    pub fn build<const MAX_CCCD: usize>(self) -> GattServer<'d, MAX_ATTRS, MAX_CCCD> {
        GattServer {
            inner: AttributeServer::new(self.inner),
        }
    }

    /// Escape hatch returning the underlying `trouble_host::attribute::AttributeTable`.
    pub fn into_raw(self) -> AttributeTable<'d, TroubleRawMutex, MAX_ATTRS> {
        self.inner
    }
}

/// Builder for adding characteristics to a primary GATT service.
pub struct GattServiceBuilder<'r, 'd, const MAX_ATTRS: usize> {
    inner: ServiceBuilder<'r, 'd, TroubleRawMutex, MAX_ATTRS>,
    remaining: usize,
}

impl<'d, const MAX_ATTRS: usize> GattServiceBuilder<'_, 'd, MAX_ATTRS> {
    fn reserve_slots(&mut self, props: GattProps) -> Result<()> {
        let needed = 2 + usize::from(props.has_cccd());
        if self.remaining < needed {
            return Err(Error::BleError);
        }
        self.remaining -= needed;
        Ok(())
    }

    /// Add a fixed/small characteristic (`<= 8` bytes, e.g. `u8`, `u16`, `u32`, `i16`, `f32`, `bool`, `[u8; 4]`)
    /// using inline storage inside the attribute table.
    pub fn add_value<T: AsGatt>(
        &mut self,
        uuid: impl Into<BleUuid>,
        props: GattProps,
        initial: T,
    ) -> Result<GattChar<T>> {
        if T::MIN_SIZE > 8 || T::MAX_SIZE > 8 || initial.as_gatt().len() > 8 {
            return Err(Error::BleError);
        }
        self.reserve_slots(props)?;
        let uuid = uuid.into();
        let ch = self
            .inner
            .add_characteristic_small(uuid, props, initial)
            .build();
        Ok(GattChar { inner: ch, uuid })
    }

    /// Add a typed characteristic backed by caller-provided mutable buffer `store`.
    pub fn add_buffered<T: AsGatt>(
        &mut self,
        uuid: impl Into<BleUuid>,
        props: GattProps,
        initial: T,
        store: &'d mut [u8],
    ) -> Result<GattChar<T>> {
        if initial.as_gatt().len() > store.len() {
            return Err(Error::BleError);
        }
        self.reserve_slots(props)?;
        let uuid = uuid.into();
        let ch = self
            .inner
            .add_characteristic(uuid, props, initial, store)
            .build();
        Ok(GattChar { inner: ch, uuid })
    }

    /// Add a variable-length byte-slice characteristic backed by `store`.
    pub fn add_bytes(
        &mut self,
        uuid: impl Into<BleUuid>,
        props: GattProps,
        initial: &[u8],
        store: &'d mut [u8],
    ) -> Result<GattChar<[u8]>> {
        if initial.len() > store.len() {
            return Err(Error::BleError);
        }
        self.reserve_slots(props)?;
        let uuid = uuid.into();
        let ch = self
            .inner
            .add_characteristic(uuid, props, VarBytes(initial), store)
            .build()
            .to_raw();
        Ok(GattChar { inner: ch, uuid })
    }

    /// Add a read-only characteristic backed by an immutable slice/value reference.
    pub fn add_ro<T: AsGatt + ?Sized>(
        &mut self,
        uuid: impl Into<BleUuid>,
        value: &'d T,
    ) -> Result<GattChar<T>> {
        self.reserve_slots(GattProps::READ)?;
        let uuid = uuid.into();
        let ch = self.inner.add_characteristic_ro(uuid, value).build();
        Ok(GattChar { inner: ch, uuid })
    }

    /// Finalize this service and record its attribute handle range in the table.
    pub fn finish(self) {
        let _ = self.inner.build();
    }
}

/// BLE Peripheral GATT Attribute Server hosting services, characteristic values, and CCCD tables.
pub struct GattServer<'d, const MAX_ATTRS: usize = 32, const MAX_CCCD: usize = 8> {
    inner: AttributeServer<'d, TroubleRawMutex, DefaultPacketPool, MAX_ATTRS, MAX_CCCD, BLE_CONNS>,
}

impl<'d, const MAX_ATTRS: usize, const MAX_CCCD: usize> GattServer<'d, MAX_ATTRS, MAX_CCCD> {
    /// Wrap a pre-built `trouble_host` `AttributeServer` (escape hatch for `#[gatt_server]`).
    pub fn from_raw(
        server: AttributeServer<
            'd,
            TroubleRawMutex,
            DefaultPacketPool,
            MAX_ATTRS,
            MAX_CCCD,
            BLE_CONNS,
        >,
    ) -> Self {
        Self { inner: server }
    }

    /// Reference to the underlying `trouble_host` `AttributeServer`.
    pub fn raw(
        &self,
    ) -> &AttributeServer<
        'd,
        TroubleRawMutex,
        DefaultPacketPool,
        MAX_ATTRS,
        MAX_CCCD,
        BLE_CONNS,
    > {
        &self.inner
    }

    pub(crate) fn as_raw_server(
        &self,
    ) -> &AttributeServer<
        'd,
        TroubleRawMutex,
        DefaultPacketPool,
        MAX_ATTRS,
        MAX_CCCD,
        BLE_CONNS,
    > {
        &self.inner
    }

    /// Update a typed characteristic's stored value.
    pub fn set<T: AsGatt + ?Sized>(&self, ch: &GattChar<T>, value: &T) -> Result<()> {
        ch.inner.set(&self.inner, value).map_err(|_| Error::BleError)
    }

    /// Read a typed characteristic's stored value.
    pub fn get<T: FromGatt>(&self, ch: &GattChar<T>) -> Result<T> {
        ch.inner.get(&self.inner).map_err(|_| Error::BleError)
    }

    /// Update a variable-length byte characteristic's stored value.
    pub fn set_bytes(&self, ch: &GattChar<[u8]>, data: &[u8]) -> Result<()> {
        ch.inner.set(&self.inner, data).map_err(|_| Error::BleError)
    }

    /// Read a variable-length byte characteristic's stored value into `out`, returning byte length.
    ///
    /// If the stored value is longer than `out`, copies the first `out.len()` bytes.
    pub fn get_bytes(&self, ch: &GattChar<[u8]>, out: &mut [u8]) -> Result<usize> {
        self.inner
            .table()
            .read(ch.handle(), 0, out)
            .map_err(|_| Error::BleError)
    }

    /// Read a variable-length UTF-8 string characteristic into `out`, returning `&str`.
    pub fn get_str<'b>(&self, ch: &GattChar<[u8]>, out: &'b mut [u8]) -> Result<&'b str> {
        let len = self.get_bytes(ch, out)?;
        core::str::from_utf8(&out[..len]).map_err(|_| Error::BleError)
    }
}

/// Active BLE GATT Peripheral connection pinned by an epoch-checked `BleLease`.
///
/// Dropping `BleGattConnection` disconnects from the [`GattServer`] CCCD table and releases the
/// underlying connection reference before releasing `BleLease`.
pub struct BleGattConnection<'server> {
    gatt: ManuallyDrop<GattConnection<'static, 'server, DefaultPacketPool>>,
    epoch: u32,
    _lease: BleLease<'static>,
}

impl Drop for BleGattConnection<'_> {
    fn drop(&mut self) {
        // SAFETY: `gatt` is dropped strictly before `_lease` drops at end of `Drop`.
        unsafe { ManuallyDrop::drop(&mut self.gatt) };
    }
}

impl<'server> BleGattConnection<'server> {
    pub(crate) fn new(
        gatt: GattConnection<'static, 'server, DefaultPacketPool>,
        epoch: u32,
        lease: BleLease<'static>,
    ) -> Self {
        Self {
            gatt: ManuallyDrop::new(gatt),
            epoch,
            _lease: lease,
        }
    }

    /// Returns the monotonic BLE session epoch bound to this connection.
    pub const fn epoch(&self) -> u32 {
        self.epoch
    }

    /// Returns the negotiated ATT MTU for this connection.
    pub fn att_mtu(&self) -> u16 {
        self.gatt.raw().att_mtu()
    }

    /// Returns `true` if the BLE link is still connected.
    pub fn is_connected(&self) -> bool {
        self.gatt.raw().is_connected()
    }

    /// Returns the peer's BLE address.
    pub fn peer_address(&self) -> BleAddress {
        BleAddress::from_parts(
            self.gatt.raw().peer_addr_kind(),
            self.gatt.raw().peer_address(),
        )
    }

    /// Request disconnection from the peer.
    pub fn disconnect(&self) {
        self.gatt.raw().disconnect();
    }

    /// Read current connection RSSI in dBm.
    pub async fn rssi(&self) -> Result<i8> {
        if !overlay::is_epoch_active_in(self.epoch, RadioMode::Ble) {
            return Err(Error::RadioStopped);
        }
        // SAFETY: `_lease` pins `RadioOverlay::ble` for `self`'s lifetime.
        let stack = unsafe { self._lease.stack_ref() };
        match select(
            self.gatt.raw().rssi(stack),
            overlay::wait_epoch_draining(self.epoch, RadioMode::Ble),
        )
        .await
        {
            Either::First(Ok(rssi)) => Ok(rssi),
            Either::First(Err(_)) => Err(Error::BleError),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }

    /// Wait for the next high-level GATT server event (`Read`, `Write`, `Disconnected`, etc.).
    ///
    /// Automatically services internal ATT discovery, MTU, CCCD, and connection-parameter
    /// requests asynchronously using `Reply::send().await` for reliable delivery, and cancels
    /// immediately with `Err(Error::RadioStopped)` if the BLE session drains or stops.
    pub async fn next(&self) -> Result<GattServerEvent<'_, 'server>> {
        loop {
            let ev = match select(
                self.gatt.next(),
                overlay::wait_epoch_draining(self.epoch, RadioMode::Ble),
            )
            .await
            {
                Either::First(ev) => ev,
                Either::Second(()) => return Err(Error::RadioStopped),
            };

            match ev {
                GattConnectionEvent::Disconnected { reason } => {
                    return Ok(GattServerEvent::Disconnected {
                        reason: reason.into_inner(),
                    });
                }
                GattConnectionEvent::PhyUpdated { .. } => {
                    return Ok(GattServerEvent::PhyUpdated);
                }
                GattConnectionEvent::ConnectionParamsUpdated { .. } => {
                    return Ok(GattServerEvent::ConnectionParamsUpdated);
                }
                GattConnectionEvent::DataLengthUpdated { .. } => {}
                GattConnectionEvent::RequestConnectionParams(req) => {
                    // SAFETY: `_lease` pins `RadioOverlay::ble`.
                    let stack = unsafe { self._lease.stack_ref() };
                    match select(
                        req.accept(None, stack),
                        overlay::wait_epoch_draining(self.epoch, RadioMode::Ble),
                    )
                    .await
                    {
                        Either::First(_) => {}
                        Either::Second(()) => return Err(Error::RadioStopped),
                    }
                }
                GattConnectionEvent::Gatt { event } => match event {
                    GattEvent::Read(read) => {
                        return Ok(GattServerEvent::Read(GattRead {
                            inner: Some(read),
                            epoch: self.epoch,
                            _conn: self,
                        }));
                    }
                    GattEvent::Write(write) => {
                        return Ok(GattServerEvent::Write(GattWrite {
                            inner: Some(write),
                            epoch: self.epoch,
                            _conn: self,
                        }));
                    }
                    GattEvent::Other(other) => {
                        let is_confirmation = matches!(
                            other.payload().incoming(),
                            trouble_host::att::AttClient::Confirmation(_)
                        );
                        let reply = other.accept().map_err(|_| Error::BleError)?;
                        match select(
                            reply.send(),
                            overlay::wait_epoch_draining(self.epoch, RadioMode::Ble),
                        )
                        .await
                        {
                            Either::First(()) => {}
                            Either::Second(()) => return Err(Error::RadioStopped),
                        }
                        if is_confirmation {
                            return Ok(GattServerEvent::IndicationConfirmed);
                        }
                    }
                    GattEvent::NotAllowed(not_allowed) => {
                        let reply = not_allowed.accept().map_err(|_| Error::BleError)?;
                        match select(
                            reply.send(),
                            overlay::wait_epoch_draining(self.epoch, RadioMode::Ble),
                        )
                        .await
                        {
                            Either::First(()) => {}
                            Either::Second(()) => return Err(Error::RadioStopped),
                        }
                    }
                },
            }
        }
    }

    /// Update a characteristic value and send an ATT notification if the peer has subscribed.
    pub async fn notify<T: AsGatt + ?Sized>(&self, ch: &GattChar<T>, value: &T) -> Result<()> {
        if !overlay::is_epoch_active_in(self.epoch, RadioMode::Ble) {
            return Err(Error::RadioStopped);
        }
        match select(
            ch.inner.notify(&self.gatt, value),
            overlay::wait_epoch_draining(self.epoch, RadioMode::Ble),
        )
        .await
        {
            Either::First(Ok(())) => Ok(()),
            Either::First(Err(_)) => Err(Error::BleError),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }

    /// Update a byte-slice characteristic value and send an ATT notification if subscribed.
    pub async fn notify_bytes(&self, ch: &GattChar<[u8]>, data: &[u8]) -> Result<()> {
        self.notify(ch, data).await
    }

    /// Update a characteristic value and send an ATT indication if the peer has subscribed.
    pub async fn indicate<T: AsGatt + ?Sized>(&self, ch: &GattChar<T>, value: &T) -> Result<()> {
        if !overlay::is_epoch_active_in(self.epoch, RadioMode::Ble) {
            return Err(Error::RadioStopped);
        }
        match select(
            ch.inner.indicate(&self.gatt, value),
            overlay::wait_epoch_draining(self.epoch, RadioMode::Ble),
        )
        .await
        {
            Either::First(Ok(())) => Ok(()),
            Either::First(Err(_)) => Err(Error::BleError),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }

    /// Update a byte-slice characteristic value and send an ATT indication if subscribed.
    pub async fn indicate_bytes(&self, ch: &GattChar<[u8]>, data: &[u8]) -> Result<()> {
        self.indicate(ch, data).await
    }

    /// Escape hatch returning a reference to the underlying `trouble_host::gatt::GattConnection`.
    pub fn raw(&self) -> &GattConnection<'static, 'server, DefaultPacketPool> {
        &self.gatt
    }
}

/// High-level event produced by [`BleGattConnection::next`].
pub enum GattServerEvent<'conn, 'server> {
    /// A client requested to read a characteristic attribute.
    Read(GattRead<'conn, 'server>),
    /// A client requested to write a characteristic or CCCD attribute.
    Write(GattWrite<'conn, 'server>),
    /// The client confirmed a previously sent ATT indication.
    IndicationConfirmed,
    /// Link PHY parameters were updated.
    PhyUpdated,
    /// Link connection interval/latency/supervision parameters were updated.
    ConnectionParamsUpdated,
    /// The peer disconnected (raw HCI status/reason code).
    Disconnected { reason: u8 },
}

/// Pending GATT read request on [`BleGattConnection`].
///
/// Call [`GattRead::accept`] or [`GattRead::reject`] to respond asynchronously; dropping without
/// calling either automatically accepts and attempts a non-blocking reply.
pub struct GattRead<'conn, 'server> {
    inner: Option<ReadEvent<'static, 'server, DefaultPacketPool>>,
    epoch: u32,
    _conn: &'conn BleGattConnection<'server>,
}

impl GattRead<'_, '_> {
    /// Returns the attribute handle being read.
    pub fn handle(&self) -> u16 {
        self.inner.as_ref().map_or(0, ReadEvent::handle)
    }

    /// Returns `true` if this read targets `ch`.
    pub fn matches<T: AsGatt + ?Sized>(&self, ch: &GattChar<T>) -> bool {
        self.handle() == ch.handle()
    }

    /// Accept the read request and send the ATT Read Response asynchronously.
    pub async fn accept(mut self) -> Result<()> {
        let Some(ev) = self.inner.take() else {
            return Ok(());
        };
        let reply = ev.accept().map_err(|_| Error::BleError)?;
        match select(
            reply.send(),
            overlay::wait_epoch_draining(self.epoch, RadioMode::Ble),
        )
        .await
        {
            Either::First(()) => Ok(()),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }

    /// Reject the read request with an ATT error code.
    pub async fn reject(mut self, code: AttErrorCode) -> Result<()> {
        let Some(ev) = self.inner.take() else {
            return Ok(());
        };
        let reply = ev.reject(code).map_err(|_| Error::BleError)?;
        match select(
            reply.send(),
            overlay::wait_epoch_draining(self.epoch, RadioMode::Ble),
        )
        .await
        {
            Either::First(()) => Ok(()),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }
}

/// Pending GATT write request/command on [`BleGattConnection`].
///
/// Inspect [`GattWrite::data`], [`GattWrite::as_str`], or [`GattWrite::value`], then call
/// [`GattWrite::accept`] to commit the value to the [`GattServer`] table and send the ATT Write
/// Response (or [`GattWrite::reject`] to refuse it). Dropping without calling either automatically
/// accepts and commits the write.
pub struct GattWrite<'conn, 'server> {
    inner: Option<WriteEvent<'static, 'server, DefaultPacketPool>>,
    epoch: u32,
    _conn: &'conn BleGattConnection<'server>,
}

impl GattWrite<'_, '_> {
    /// Returns the attribute handle being written.
    pub fn handle(&self) -> u16 {
        self.inner.as_ref().map_or(0, WriteEvent::handle)
    }

    /// Returns `true` if this write targets `ch`'s value handle.
    pub fn matches<T: AsGatt + ?Sized>(&self, ch: &GattChar<T>) -> bool {
        self.handle() == ch.handle()
    }

    /// Returns `true` if this write targets `ch`'s CCCD descriptor (subscribe/unsubscribe).
    pub fn is_cccd_for<T: AsGatt + ?Sized>(&self, ch: &GattChar<T>) -> bool {
        ch.cccd_handle() == Some(self.handle())
    }

    /// Raw bytes written by the client.
    pub fn data(&self) -> &[u8] {
        self.inner.as_ref().map_or(&[], WriteEvent::data)
    }

    /// Interpret the written bytes as UTF-8 text.
    pub fn as_str(&self) -> Result<&str> {
        core::str::from_utf8(self.data()).map_err(|_| Error::BleError)
    }

    /// Decode the written bytes as a typed `FromGatt` value.
    pub fn value<T: FromGatt>(&self) -> Result<T> {
        T::from_gatt(self.data()).map_err(|_| Error::BleError)
    }

    /// Accept the write, commit it to [`GattServer`], and send the ATT Write Response asynchronously.
    pub async fn accept(mut self) -> Result<()> {
        let Some(ev) = self.inner.take() else {
            return Ok(());
        };
        let reply = ev.accept().map_err(|_| Error::BleError)?;
        match select(
            reply.send(),
            overlay::wait_epoch_draining(self.epoch, RadioMode::Ble),
        )
        .await
        {
            Either::First(()) => Ok(()),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }

    /// Reject the write with an ATT error code without modifying [`GattServer`].
    pub async fn reject(mut self, code: AttErrorCode) -> Result<()> {
        let Some(ev) = self.inner.take() else {
            return Ok(());
        };
        let reply = ev.reject(code).map_err(|_| Error::BleError)?;
        match select(
            reply.send(),
            overlay::wait_epoch_draining(self.epoch, RadioMode::Ble),
        )
        .await
        {
            Either::First(()) => Ok(()),
            Either::Second(()) => Err(Error::RadioStopped),
        }
    }
}
