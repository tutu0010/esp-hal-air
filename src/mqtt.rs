//! Plain-TCP async MQTT v5 client wrapping [`rust_mqtt`] and bound to a [`Net`] handle.
//!
//! TLS / `mqtts://` is outside v1 scope and fails fast with [`Error::TlsNotSupported`] before
//! performing DNS resolution or opening a TCP socket.

use alloc::{boxed::Box, collections::VecDeque, string::String, vec::Vec};
use core::{mem::ManuallyDrop, net::SocketAddrV4, num::NonZeroU16};

use embassy_futures::select::{Either, Either3, select, select3};
use embassy_time::{Duration, Instant, Timer};
use rust_mqtt::{
    Bytes,
    buffer::AllocBuffer,
    client::{
        Client as RustMqttClient, MqttError,
        event::Event as RustMqttEvent,
        options::{
            ConnectOptions, DisconnectOptions, PublicationOptions, SubscriptionOptions,
            TopicReference, UnsubscriptionOptions,
        },
    },
    config::KeepAlive,
    types::{MqttBinary, MqttString, QoS as RustMqttQoS, TopicFilter, TopicName},
};

use crate::{
    Error, Result,
    wifi::{Net, net::OwnedTcpStream},
};

const DEFAULT_MQTT_PORT: u16 = 1883;
const MIN_BUF_BYTES: usize = 128;
const MAX_BUF_BYTES: usize = 16 * 1024;
const MIN_PACKET_BYTES: u32 = 128;
const MAX_PACKET_BYTES: u32 = 64 * 1024;

type InnerClient =
    RustMqttClient<'static, 'static, OwnedTcpStream, AllocBuffer, 4, 8, 8, 0, 4, 0, 0>;

/// MQTT Quality of Service level.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord)]
pub enum MqttQos {
    /// QoS 0: fire-and-forget at-most-once delivery.
    #[default]
    AtMostOnce = 0,
    /// QoS 1: acknowledged at-least-once delivery.
    AtLeastOnce = 1,
    /// QoS 2: four-way handshake exactly-once delivery.
    ExactlyOnce = 2,
}

impl From<MqttQos> for RustMqttQoS {
    fn from(q: MqttQos) -> Self {
        match q {
            MqttQos::AtMostOnce => Self::AtMostOnce,
            MqttQos::AtLeastOnce => Self::AtLeastOnce,
            MqttQos::ExactlyOnce => Self::ExactlyOnce,
        }
    }
}

impl From<RustMqttQoS> for MqttQos {
    fn from(q: RustMqttQoS) -> Self {
        match q {
            RustMqttQoS::AtMostOnce => Self::AtMostOnce,
            RustMqttQoS::AtLeastOnce => Self::AtLeastOnce,
            RustMqttQoS::ExactlyOnce => Self::ExactlyOnce,
        }
    }
}

/// Configuration for [`MqttClient::connect`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MqttConfig<'a> {
    /// Optional MQTT client identifier (`None` lets the broker assign one in `CONNACK`).
    pub client_id: Option<&'a str>,
    /// Optional username for MQTT `CONNECT` authentication.
    pub username: Option<&'a str>,
    /// Optional password bytes for MQTT `CONNECT` authentication.
    pub password: Option<&'a [u8]>,
    /// Keep-alive interval in seconds (`0` disables keep-alive).
    pub keep_alive_secs: u16,
    /// Whether to start a clean session (`clean_start`).
    pub clean_start: bool,
    /// Timeout for DNS resolution, TCP connect, and broker handshake/acks.
    pub timeout: Duration,
    /// Bounded TCP RX socket buffer size in bytes (`128..=16384`).
    pub rx_buf_size: usize,
    /// Bounded TCP TX socket buffer size in bytes (`128..=16384`).
    pub tx_buf_size: usize,
    /// Maximum accepted incoming/outgoing MQTT packet size in bytes (`128..=65536`).
    pub max_packet_size: u32,
}

impl Default for MqttConfig<'_> {
    fn default() -> Self {
        Self {
            client_id: None,
            username: None,
            password: None,
            keep_alive_secs: 30,
            clean_start: true,
            timeout: Duration::from_secs(15),
            rx_buf_size: 1024,
            tx_buf_size: 1024,
            max_packet_size: 4096,
        }
    }
}

impl<'a> MqttConfig<'a> {
    /// Create default [`MqttConfig`].
    pub const fn new() -> Self {
        Self {
            client_id: None,
            username: None,
            password: None,
            keep_alive_secs: 30,
            clean_start: true,
            timeout: Duration::from_secs(15),
            rx_buf_size: 1024,
            tx_buf_size: 1024,
            max_packet_size: 4096,
        }
    }

    /// Set the MQTT client identifier.
    pub const fn with_client_id(mut self, client_id: &'a str) -> Self {
        self.client_id = Some(client_id);
        self
    }

    /// Set username and password credentials.
    pub const fn with_credentials(mut self, username: &'a str, password: &'a [u8]) -> Self {
        self.username = Some(username);
        self.password = Some(password);
        self
    }

    /// Set the keep-alive interval in seconds (`0` disables keep-alive).
    pub const fn with_keep_alive_secs(mut self, secs: u16) -> Self {
        self.keep_alive_secs = secs;
        self
    }

    /// Set `clean_start` behavior.
    pub const fn with_clean_start(mut self, clean_start: bool) -> Self {
        self.clean_start = clean_start;
        self
    }

    /// Set the network/protocol operation timeout.
    pub const fn with_timeout(mut self, timeout: Duration) -> Self {
        self.timeout = timeout;
        self
    }

    /// Set the maximum accepted MQTT packet size in bytes (`128..=65536`).
    pub const fn with_max_packet_size(mut self, max_packet_size: u32) -> Self {
        self.max_packet_size = max_packet_size;
        self
    }

    fn validate(&self) -> Result<()> {
        if self.rx_buf_size < MIN_BUF_BYTES
            || self.rx_buf_size > MAX_BUF_BYTES
            || self.tx_buf_size < MIN_BUF_BYTES
            || self.tx_buf_size > MAX_BUF_BYTES
            || self.max_packet_size < MIN_PACKET_BYTES
            || self.max_packet_size > MAX_PACKET_BYTES
        {
            return Err(Error::MqttError);
        }
        Ok(())
    }
}

/// Incoming MQTT application message.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MqttMessage {
    /// Topic name the message was published to.
    pub topic: String,
    /// Raw payload bytes.
    pub payload: Vec<u8>,
    /// Delivered Quality of Service level.
    pub qos: MqttQos,
    /// Whether this message was retained by the broker.
    pub retain: bool,
    /// Whether this message was marked as duplicate (`DUP`).
    pub dup: bool,
}

impl MqttMessage {
    /// Interpret the message payload as UTF-8 text.
    pub fn payload_str(&self) -> Result<&str> {
        core::str::from_utf8(&self.payload).map_err(|_| Error::MqttError)
    }
}

/// Event yielded by [`MqttClient::poll`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MqttEvent {
    /// An incoming `PUBLISH` message arrived.
    Message(MqttMessage),
    /// A `PINGRESP` packet arrived from the broker.
    PingResp,
    /// An outgoing QoS 1/2 publish completed with packet identifier.
    Published(u16),
    /// A `SUBACK` confirmed subscription.
    Subscribed,
    /// An `UNSUBACK` confirmed unsubscription.
    Unsubscribed,
    /// A protocol-internal or duplicate event was handled automatically.
    Ignored,
}

fn parse_broker_url(broker_url: &str) -> Result<(&str, u16)> {
    let trimmed = broker_url.trim();
    if trimmed.is_empty() {
        return Err(Error::MqttError);
    }

    // Fail fast on TLS-wrapped MQTT schemes in v1 (byte-slice checks avoid UTF-8 boundary panics).
    let bytes = trimmed.as_bytes();
    if bytes.get(..6).is_some_and(|p| p.eq_ignore_ascii_case(b"mqtts:"))
        || bytes.get(..5).is_some_and(|p| p.eq_ignore_ascii_case(b"tcps:"))
        || bytes.get(..4).is_some_and(|p| p.eq_ignore_ascii_case(b"ssl:"))
        || bytes.get(..4).is_some_and(|p| p.eq_ignore_ascii_case(b"tls:"))
    {
        return Err(Error::TlsNotSupported);
    }

    let authority = if let Some(idx) = trimmed.find("://") {
        let scheme = &trimmed[..idx];
        if !scheme.eq_ignore_ascii_case("mqtt") && !scheme.eq_ignore_ascii_case("tcp") {
            return Err(Error::MqttError);
        }
        &trimmed[idx + 3..]
    } else if trimmed.contains(':') && trimmed.split(':').count() > 2 {
        return Err(Error::MqttError);
    } else {
        trimmed
    };

    let authority = authority.trim_end_matches('/');
    if authority.is_empty() || authority.contains('/') || authority.contains('@') {
        return Err(Error::MqttError);
    }

    if let Some((host, port_str)) = authority.rsplit_once(':') {
        if host.is_empty() || host.starts_with('[') || port_str.is_empty() {
            return Err(Error::MqttError);
        }
        let port = port_str.parse::<u16>().map_err(|_| Error::MqttError)?;
        if port == 0 {
            return Err(Error::MqttError);
        }
        Ok((host, port))
    } else if authority.starts_with('[') {
        Err(Error::MqttError)
    } else {
        Ok((authority, DEFAULT_MQTT_PORT))
    }
}

struct ConnectAllocGuard {
    inner: Option<Box<InnerClient>>,
    alloc_buf: Option<*mut AllocBuffer>,
}

impl Drop for ConnectAllocGuard {
    fn drop(&mut self) {
        // Drop `InnerClient` strictly before freeing `alloc_buf`.
        self.inner = None;
        if let Some(ptr) = self.alloc_buf.take() {
            // SAFETY: `ptr` came from `Box::into_raw(Box::new(AllocBuffer))` and `inner` is already dropped.
            unsafe { drop(Box::from_raw(ptr)) };
        }
    }
}

/// Plain-TCP async MQTT v5 client pinned to a [`Net`] handle via an epoch-checked [`WifiLease`](crate::wifi::WifiLease).
///
/// Connections to `mqtts://` URLs fail fast with [`Error::TlsNotSupported`].
pub struct MqttClient {
    inner: ManuallyDrop<Box<InnerClient>>,
    alloc_buf: *mut AllocBuffer,
    net: Net,
    timeout: Duration,
    client_id: String,
    pending_messages: VecDeque<MqttMessage>,
    connected: bool,
}

impl Drop for MqttClient {
    fn drop(&mut self) {
        // SAFETY:
        // 1. `inner` holds `&'static mut AllocBuffer` pointing to `alloc_buf` and `OwnedTcpStream`.
        //    Dropping `inner` first ensures `rust-mqtt` stops referencing `alloc_buf` and drops
        //    `OwnedTcpStream` (which drops `TcpSocket` and releases `WifiLease`).
        // 2. `alloc_buf` was created via `Box::into_raw(Box::new(AllocBuffer))` and is freed once.
        unsafe {
            ManuallyDrop::drop(&mut self.inner);
            drop(Box::from_raw(self.alloc_buf));
        }
    }
}

impl MqttClient {
    /// Connect to a plain-TCP MQTT v5 broker (`mqtt://host[:port]` or `host[:port]`).
    ///
    /// Returns `Err(Error::TlsNotSupported)` immediately for `mqtts://`, `ssl://`, or `tls://` URLs.
    pub async fn connect(
        net: Net,
        broker_url: &str,
        config: MqttConfig<'_>,
    ) -> Result<Self> {
        let (host, port) = parse_broker_url(broker_url)?;
        config.validate()?;

        let user_str = match config.username {
            Some(u) => Some(MqttString::try_from(u).map_err(|_| Error::MqttError)?),
            None => None,
        };
        let pass_bin = match config.password {
            Some(p) => Some(MqttBinary::try_from(p).map_err(|_| Error::MqttError)?),
            None => None,
        };
        let client_id_mqtt = match config.client_id {
            Some(id) => {
                if id.is_empty() {
                    return Err(Error::MqttError);
                }
                Some(MqttString::try_from(id).map_err(|_| Error::MqttError)?)
            }
            None => None,
        };

        let deadline = Instant::now() + config.timeout;
        let ip = net
            .resolve_with_timeout(host, deadline.saturating_duration_since(Instant::now()))
            .await?;
        let remote = SocketAddrV4::new(ip, port);

        let tcp = OwnedTcpStream::connect(
            net,
            remote,
            config.rx_buf_size,
            config.tx_buf_size,
            deadline.saturating_duration_since(Instant::now()),
        )
        .await?;

        let alloc_buf = Box::into_raw(Box::new(AllocBuffer));
        // SAFETY: `alloc_buf` remains valid and uniquely referenced by `inner` until dropped
        // either by `ConnectAllocGuard` (on error or future cancellation) or `MqttClient::drop`.
        let alloc_ref: &'static mut AllocBuffer = unsafe { &mut *alloc_buf };
        let mut guard = ConnectAllocGuard {
            inner: Some(Box::new(InnerClient::new(alloc_ref))),
            alloc_buf: Some(alloc_buf),
        };

        let mut connect_opts = ConnectOptions::new();
        if config.clean_start {
            connect_opts = connect_opts.clean_start();
        }
        connect_opts = connect_opts.keep_alive(match NonZeroU16::new(config.keep_alive_secs) {
            Some(secs) => KeepAlive::Seconds(secs),
            None => KeepAlive::Infinite,
        });
        if let Some(max_pkt) = core::num::NonZeroU32::new(config.max_packet_size) {
            connect_opts = connect_opts.maximum_packet_size(max_pkt);
        }
        if let Some(ref u) = user_str {
            connect_opts = connect_opts.user_name(u.as_borrowed());
        }
        if let Some(ref p) = pass_bin {
            connect_opts = connect_opts.password(p.as_borrowed());
        }

        let connect_res = {
            let inner = guard.inner.as_mut().expect("inner client initialized");
            match select3(
                inner.connect(tcp, &connect_opts, client_id_mqtt),
                net.wait_draining(),
                Timer::at(deadline),
            )
            .await
            {
                Either3::First(Ok(connected)) => {
                    Ok(String::from(connected.client_identifier.as_str()))
                }
                Either3::First(Err(err)) => Err(map_connect_error(net, err)),
                Either3::Second(()) => Err(Error::RadioStopped),
                Either3::Third(()) => Err(Error::MqttError),
            }
        };

        let assigned_id = connect_res?;
        let inner = guard.inner.take().expect("inner client initialized");
        let alloc_buf = guard.alloc_buf.take().expect("alloc_buf initialized");
        Ok(Self {
            inner: ManuallyDrop::new(inner),
            alloc_buf,
            net,
            timeout: config.timeout,
            client_id: assigned_id,
            pending_messages: VecDeque::new(),
            connected: true,
        })
    }

    /// Returns `true` if the MQTT session is connected and the parent Wi-Fi epoch is still active.
    pub fn is_connected(&self) -> bool {
        self.connected && self.net.is_active()
    }

    /// Returns the client identifier used for this session (configured or broker-assigned).
    pub fn client_id(&self) -> &str {
        &self.client_id
    }

    /// Subscribe to `topic_filter` at `qos` and wait for `SUBACK`.
    pub async fn subscribe(&mut self, topic_filter: &str, qos: MqttQos) -> Result<()> {
        self.ensure_ready()?;
        let filter_str = MqttString::try_from(topic_filter).map_err(|_| Error::MqttError)?;
        let filter = TopicFilter::new(filter_str).ok_or(Error::MqttError)?;
        let sub_opts = SubscriptionOptions::new().qos(qos.into());
        let deadline = Instant::now() + self.timeout;

        let target_pid = match select3(
            self.inner.subscribe(filter, &sub_opts),
            self.net.wait_draining(),
            Timer::at(deadline),
        )
        .await
        {
            Either3::First(Ok(pid)) => pid.get().get(),
            Either3::First(Err(err)) => return Err(self.handle_mqtt_err(err)),
            Either3::Second(()) => {
                self.connected = false;
                return Err(Error::RadioStopped);
            }
            Either3::Third(()) => {
                self.connected = false;
                return Err(Error::MqttError);
            }
        };

        loop {
            match self.poll_wire_until(Some(deadline)).await? {
                (MqttEvent::Subscribed, Some(pid)) if pid == target_pid => return Ok(()),
                (MqttEvent::Message(msg), _) => self.pending_messages.push_back(msg),
                _ => {}
            }
        }
    }

    /// Unsubscribe from `topic_filter` and wait for `UNSUBACK`.
    pub async fn unsubscribe(&mut self, topic_filter: &str) -> Result<()> {
        self.ensure_ready()?;
        let filter_str = MqttString::try_from(topic_filter).map_err(|_| Error::MqttError)?;
        let filter = TopicFilter::new(filter_str).ok_or(Error::MqttError)?;
        let unsub_opts = UnsubscriptionOptions::new();
        let deadline = Instant::now() + self.timeout;

        let target_pid = match select3(
            self.inner.unsubscribe(filter, &unsub_opts),
            self.net.wait_draining(),
            Timer::at(deadline),
        )
        .await
        {
            Either3::First(Ok(pid)) => pid.get().get(),
            Either3::First(Err(err)) => return Err(self.handle_mqtt_err(err)),
            Either3::Second(()) => {
                self.connected = false;
                return Err(Error::RadioStopped);
            }
            Either3::Third(()) => {
                self.connected = false;
                return Err(Error::MqttError);
            }
        };

        loop {
            match self.poll_wire_until(Some(deadline)).await? {
                (MqttEvent::Unsubscribed, Some(pid)) if pid == target_pid => return Ok(()),
                (MqttEvent::Message(msg), _) => self.pending_messages.push_back(msg),
                _ => {}
            }
        }
    }

    /// Publish a message to `topic` and wait for any QoS 1/2 completion handshake.
    pub async fn publish(
        &mut self,
        topic: &str,
        payload: &[u8],
        qos: MqttQos,
        retain: bool,
    ) -> Result<()> {
        let deadline = Instant::now() + self.timeout;
        let Some(target_pid) = self
            .publish_nowait_until(topic, payload, qos, retain, deadline)
            .await?
        else {
            return Ok(());
        };

        loop {
            match self.poll_wire_until(Some(deadline)).await? {
                (MqttEvent::Published(pid), _) if pid == target_pid => return Ok(()),
                (MqttEvent::Message(msg), _) => self.pending_messages.push_back(msg),
                _ => {}
            }
        }
    }

    /// Send a `PUBLISH` packet without waiting for QoS 1/2 acknowledgement.
    ///
    /// Returns `Ok(Some(packet_id))` for QoS 1/2 or `Ok(None)` for QoS 0.
    pub async fn publish_nowait(
        &mut self,
        topic: &str,
        payload: &[u8],
        qos: MqttQos,
        retain: bool,
    ) -> Result<Option<u16>> {
        self.publish_nowait_until(topic, payload, qos, retain, Instant::now() + self.timeout)
            .await
    }

    async fn publish_nowait_until(
        &mut self,
        topic: &str,
        payload: &[u8],
        qos: MqttQos,
        retain: bool,
        deadline: Instant,
    ) -> Result<Option<u16>> {
        self.ensure_ready()?;
        let topic_str = MqttString::try_from(topic).map_err(|_| Error::MqttError)?;
        let topic_name = TopicName::new(topic_str).ok_or(Error::MqttError)?;

        let mut opts = PublicationOptions::new(TopicReference::Name(topic_name)).qos(qos.into());
        if retain {
            opts = opts.retain();
        }

        match select3(
            self.inner.publish(&opts, Bytes::Borrowed(payload)),
            self.net.wait_draining(),
            Timer::at(deadline),
        )
        .await
        {
            Either3::First(Ok(pid)) => Ok(pid.map(|p| p.get().get())),
            Either3::First(Err(err)) => Err(self.handle_mqtt_err(err)),
            Either3::Second(()) => {
                self.connected = false;
                Err(Error::RadioStopped)
            }
            Either3::Third(()) => {
                self.connected = false;
                Err(Error::MqttError)
            }
        }
    }

    /// Send an MQTT `PINGREQ` packet to keep the broker session alive.
    pub async fn ping(&mut self) -> Result<()> {
        self.ensure_ready()?;
        match select3(
            self.inner.ping(),
            self.net.wait_draining(),
            Timer::after(self.timeout),
        )
        .await
        {
            Either3::First(Ok(())) => Ok(()),
            Either3::First(Err(err)) => Err(self.handle_mqtt_err(err)),
            Either3::Second(()) => {
                self.connected = false;
                Err(Error::RadioStopped)
            }
            Either3::Third(()) => {
                self.connected = false;
                Err(Error::MqttError)
            }
        }
    }

    /// Poll for the next [`MqttEvent`] (cancel-safe when awaiting the next packet header).
    pub async fn poll(&mut self) -> Result<MqttEvent> {
        if let Some(msg) = self.pending_messages.pop_front() {
            return Ok(MqttEvent::Message(msg));
        }
        self.poll_wire_until(None).await.map(|(ev, _)| ev)
    }

    /// Poll for the next [`MqttEvent`] within `timeout`, returning `Ok(None)` if no packet arrives.
    ///
    /// Uses `rust-mqtt`'s cancel-safe `poll_header()` so timing out does not corrupt the stream.
    pub async fn poll_timeout(&mut self, timeout: Duration) -> Result<Option<MqttEvent>> {
        if let Some(msg) = self.pending_messages.pop_front() {
            return Ok(Some(MqttEvent::Message(msg)));
        }
        self.ensure_ready()?;

        let header = match select3(
            self.inner.poll_header(),
            self.net.wait_draining(),
            Timer::after(timeout),
        )
        .await
        {
            Either3::First(Ok(h)) => h,
            Either3::First(Err(err)) => return Err(self.handle_mqtt_err(err)),
            Either3::Second(()) => {
                self.connected = false;
                return Err(Error::RadioStopped);
            }
            Either3::Third(()) => return Ok(None),
        };

        let body_deadline = Instant::now() + self.timeout;
        self.read_body(header, Some(body_deadline))
            .await
            .map(|(ev, _)| Some(ev))
    }

    /// Wait for and return the next incoming [`MqttMessage`].
    pub async fn recv(&mut self) -> Result<MqttMessage> {
        loop {
            if let MqttEvent::Message(msg) = self.poll().await? {
                return Ok(msg);
            }
        }
    }

    /// Gracefully send `DISCONNECT` and close the underlying TCP connection.
    pub async fn disconnect(mut self) -> Result<()> {
        if !self.is_connected() {
            self.connected = false;
            return Ok(());
        }
        self.connected = false;
        let opts = DisconnectOptions::new();
        match select3(
            self.inner.disconnect(&opts),
            self.net.wait_draining(),
            Timer::after(self.timeout),
        )
        .await
        {
            Either3::First(Ok(mut tcp)) => tcp.close().await,
            Either3::First(Err(err)) => Err(map_connect_error(self.net, err)),
            Either3::Second(()) => Err(Error::RadioStopped),
            Either3::Third(()) => Err(Error::MqttError),
        }
    }

    fn ensure_ready(&mut self) -> Result<()> {
        if !self.net.is_active() {
            self.connected = false;
            return Err(Error::RadioStopped);
        }
        if !self.connected {
            return Err(Error::MqttError);
        }
        Ok(())
    }

    async fn poll_wire_until(&mut self, deadline: Option<Instant>) -> Result<(MqttEvent, Option<u16>)> {
        self.ensure_ready()?;
        let header = if let Some(limit) = deadline {
            match select3(
                self.inner.poll_header(),
                self.net.wait_draining(),
                Timer::at(limit),
            )
            .await
            {
                Either3::First(Ok(h)) => h,
                Either3::First(Err(err)) => return Err(self.handle_mqtt_err(err)),
                Either3::Second(()) => {
                    self.connected = false;
                    return Err(Error::RadioStopped);
                }
                Either3::Third(()) => return Err(Error::MqttError),
            }
        } else {
            match select(self.inner.poll_header(), self.net.wait_draining()).await {
                Either::First(Ok(h)) => h,
                Either::First(Err(err)) => return Err(self.handle_mqtt_err(err)),
                Either::Second(()) => {
                    self.connected = false;
                    return Err(Error::RadioStopped);
                }
            }
        };
        let body_deadline = deadline.unwrap_or_else(|| Instant::now() + self.timeout);
        self.read_body(header, Some(body_deadline)).await
    }

    async fn read_body(
        &mut self,
        header: rust_mqtt::header::FixedHeader,
        deadline: Option<Instant>,
    ) -> Result<(MqttEvent, Option<u16>)> {
        let ev = if let Some(limit) = deadline {
            match select3(
                self.inner.poll_body(header),
                self.net.wait_draining(),
                Timer::at(limit),
            )
            .await
            {
                Either3::First(Ok(ev)) => ev,
                Either3::First(Err(err)) => return Err(self.handle_mqtt_err(err)),
                Either3::Second(()) => {
                    self.connected = false;
                    return Err(Error::RadioStopped);
                }
                Either3::Third(()) => {
                    // `poll_body` is not cancel-safe; mark stream disconnected on mid-packet timeout.
                    self.connected = false;
                    return Err(Error::MqttError);
                }
            }
        } else {
            match select(self.inner.poll_body(header), self.net.wait_draining()).await {
                Either::First(Ok(ev)) => ev,
                Either::First(Err(err)) => return Err(self.handle_mqtt_err(err)),
                Either::Second(()) => {
                    self.connected = false;
                    return Err(Error::RadioStopped);
                }
            }
        };

        match ev {
            RustMqttEvent::Pingresp => Ok((MqttEvent::PingResp, None)),
            RustMqttEvent::Suback(suback) => {
                if suback.reason_code.is_success() {
                    Ok((
                        MqttEvent::Subscribed,
                        Some(suback.packet_identifier.get().get()),
                    ))
                } else {
                    Err(Error::MqttError)
                }
            }
            RustMqttEvent::Unsuback(unsuback) => {
                if unsuback.reason_code.is_success() {
                    Ok((
                        MqttEvent::Unsubscribed,
                        Some(unsuback.packet_identifier.get().get()),
                    ))
                } else {
                    Err(Error::MqttError)
                }
            }
            RustMqttEvent::PublishAcknowledged(ack) | RustMqttEvent::PublishComplete(ack) => {
                let pid = ack.packet_identifier.get().get();
                Ok((MqttEvent::Published(pid), Some(pid)))
            }
            RustMqttEvent::PublishRejected(_) | RustMqttEvent::PublishAborted(_) => {
                Err(Error::MqttError)
            }
            RustMqttEvent::Publish(pub_msg) => {
                let topic = match pub_msg.topic {
                    TopicReference::Name(name) | TopicReference::Mapping(name, _) => {
                        String::from(name.as_ref().as_str())
                    }
                    TopicReference::Alias(_) => return Err(Error::MqttError),
                };
                Ok((
                    MqttEvent::Message(MqttMessage {
                        topic,
                        payload: Vec::from(pub_msg.message.as_bytes()),
                        qos: MqttQos::from(RustMqttQoS::from(pub_msg.identified_qos)),
                        retain: pub_msg.retain,
                        dup: pub_msg.dup,
                    }),
                    None,
                ))
            }
            RustMqttEvent::PublishReceived(_)
            | RustMqttEvent::PublishReleased(_)
            | RustMqttEvent::Ignored
            | RustMqttEvent::Duplicate(_)
            | RustMqttEvent::Auth(_) => Ok((MqttEvent::Ignored, None)),
        }
    }

    fn handle_mqtt_err<const N: usize, A>(&mut self, err: MqttError<'_, N, A>) -> Error {
        match err {
            MqttError::Network(_) => {
                self.connected = false;
                if !self.net.is_active() {
                    Error::RadioStopped
                } else {
                    Error::NetworkError
                }
            }
            MqttError::Server
            | MqttError::Alloc
            | MqttError::Disconnect { .. }
            | MqttError::EnhancedAuthFailed(_)
            | MqttError::RecoveryRequired => {
                self.connected = false;
                Error::MqttError
            }
            _ => Error::MqttError,
        }
    }
}

fn map_connect_error<const N: usize, A>(net: Net, err: MqttError<'_, N, A>) -> Error {
    match err {
        MqttError::Network(_) => {
            if !net.is_active() {
                Error::RadioStopped
            } else {
                Error::NetworkError
            }
        }
        _ => Error::MqttError,
    }
}
