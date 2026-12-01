//! Convenient re-exports for `esp-hal-air` applications.

pub use embassy_executor::Spawner;
pub use embassy_time::{Duration, Timer};
pub use static_cell::{ConstStaticCell, StaticCell};

pub use crate::chip::{ChipId, ChipInfo, chip_info};
pub use crate::error::{Error, Result};
pub use crate::overlay::RadioMode;
pub use crate::radio_heap::RadioHeapStats;
pub use crate::sync;
#[cfg(multi_core)]
pub use crate::system::{Core1, Core1Guard, Core1Stack};
pub use crate::system::{
    Board, CpuClock, MemoryStats, Radio, RadioConfig, init, init_with_peripherals, memory_stats,
};

#[cfg(feature = "wifi")]
pub use crate::wifi::{
    ApAuth, ApConfig, ApSession, CaptiveDnsConfig, CaptiveDnsServer, IpConfig, Net, PowerSaveMode,
    RemoteEndpoint, StaticIpv4Config, TcpListener, TcpReader, TcpStream, TcpWriter, UdpBuffers,
    UdpPacketMetadata, UdpSocket, WIFI_SOCKETS, WifiConfig, WifiLease, WifiSession,
};

#[cfg(feature = "dhcp-server")]
pub use crate::wifi::{DhcpServer, DhcpServerConfig};

#[cfg(feature = "http")]
pub use crate::http::{HttpClient, HttpConfig, HttpMethod, HttpResponse};

#[cfg(feature = "http-server")]
pub use crate::http_server::{HttpServer, HttpServerConfig, picoserve};

#[cfg(feature = "http-server")]
pub use crate::portal::{ProvisioningConfig, ProvisioningPortal};

#[cfg(feature = "mqtt")]
pub use crate::mqtt::{MqttClient, MqttConfig, MqttEvent, MqttMessage, MqttQos};

#[cfg(feature = "ble")]
pub use crate::ble::{
    AttErrorCode, Ble, BleAddrKind, BleAddress, BleAdvConfig, BleConfig, BleConnectConfig,
    BleConnection, BleGattClient, BleGattConnection, BleNotification, BleNotificationStream,
    BleRemoteChar, BleScanConfig, BleScanReport, BleScanStream, BleService, BleSession, BleUuid,
    GattBuffer, GattChar, GattProps, GattRead, GattServer, GattServerEvent, GattServiceBuilder,
    GattTable, GattWrite,
};

#[cfg(feature = "storage")]
pub use crate::storage::{CredentialStore, DEFAULT_NVS_RANGE, WifiCredentials};

#[cfg(all(not(feature = "storage"), feature = "http-server"))]
pub use crate::portal::WifiCredentials;
