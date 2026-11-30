//! Unified error types for `esp-hal-air`.

use core::fmt;

/// Result alias using [`Error`].
pub type Result<T> = core::result::Result<T, Error>;

/// Errors returned by `esp-hal-air` initialization, radio switching, networking, storage, and BLE APIs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// `esp_hal_air::init` (or `init_with_peripherals`) was called more than once.
    AlreadyInitialized,
    /// Heap, clock, or radio initialization failed.
    InitFailed,
    /// The requested radio mode is not enabled, not running, or its handle was already consumed.
    RadioUnavailable,
    /// The active radio session has stopped or transitioned to a newer epoch.
    RadioStopped,
    /// Radio teardown could not complete before the drain timeout because handle leases remain live.
    LeakedHandles(u32),
    /// Another radio lifecycle transition or Core 1 operation is already in progress.
    Busy,
    /// Operation was called in an invalid state or from the wrong CPU core.
    InvalidState,
    /// Wi-Fi SSID or password was invalid (e.g. empty SSID, SSID > 32 bytes, or password > 64 bytes).
    InvalidCredentials,
    /// Failed to connect to the Wi-Fi access point or timed out.
    WifiConnectFailed,
    /// Wi-Fi SoftAP failed to start.
    SoftApFailed,
    /// DHCP lease failed or timed out.
    DhcpFailed,
    /// DNS lookup failed.
    DnsFailed,
    /// TCP/UDP socket or connection error.
    NetworkError,
    /// HTTP request/response or server error.
    HttpError,
    /// MQTT protocol or broker connection error.
    MqttError,
    /// TLS / HTTPS / MQTTS is outside v1 non-TLS boundaries.
    TlsNotSupported,
    /// BLE controller, advertising, scanning, or GATT error.
    BleError,
    /// Non-volatile flash storage error.
    StorageError,
    /// Feature or method is not yet implemented in this milestone.
    Unimplemented,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::AlreadyInitialized => write!(f, "esp-hal-air is already initialized"),
            Self::InitFailed => write!(f, "system or radio initialization failed"),
            Self::RadioUnavailable => write!(f, "radio mode is unavailable"),
            Self::RadioStopped => write!(f, "radio session has stopped"),
            Self::LeakedHandles(n) => {
                write!(f, "cannot tear down radio with {n} active handle lease(s)")
            }
            Self::Busy => write!(f, "radio or core resource is busy"),
            Self::InvalidState => write!(f, "operation is invalid in the current state"),
            Self::InvalidCredentials => write!(f, "invalid Wi-Fi credentials"),
            Self::WifiConnectFailed => write!(f, "Wi-Fi connection failed"),
            Self::SoftApFailed => write!(f, "Wi-Fi SoftAP failed"),
            Self::DhcpFailed => write!(f, "DHCP lease failed"),
            Self::DnsFailed => write!(f, "DNS lookup failed"),
            Self::NetworkError => write!(f, "network socket error"),
            Self::HttpError => write!(f, "HTTP error"),
            Self::MqttError => write!(f, "MQTT error"),
            Self::TlsNotSupported => write!(f, "TLS/HTTPS/MQTTS is not supported in v1"),
            Self::BleError => write!(f, "BLE error"),
            Self::StorageError => write!(f, "flash storage error"),
            Self::Unimplemented => write!(f, "feature is not yet implemented"),
        }
    }
}

impl core::error::Error for Error {}

#[cfg(feature = "wifi")]
impl embedded_io::Error for Error {
    fn kind(&self) -> embedded_io::ErrorKind {
        use embedded_io::ErrorKind;

        match self {
            Self::RadioStopped => ErrorKind::ConnectionAborted,
            Self::NetworkError => ErrorKind::ConnectionReset,
            Self::DnsFailed => ErrorKind::AddrNotAvailable,
            Self::TlsNotSupported => ErrorKind::Unsupported,
            Self::InvalidState | Self::InvalidCredentials => ErrorKind::InvalidInput,
            _ => ErrorKind::Other,
        }
    }
}
