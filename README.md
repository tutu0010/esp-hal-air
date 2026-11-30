# `esp-hal-air`

> **Batteries-included, Arduino-simple async Wi-Fi, networking, and BLE library for ESP32 in bare-metal (`no_std`) Rust.**

---

## 1. What This Project Is

**`esp-hal-air`** is a community-built, bare-metal (`#![no_std]`), async-first Rust library built on `esp-hal` that brings **Arduino-level ergonomics** to **Wi-Fi, IP networking, IoT protocols, and Bluetooth Low Energy (BLE)** on Espressif ESP32 microcontrollers—starting with the **ESP32 Original (Dual-Core Xtensa LX6 @ 240 MHz)** and expanding across the ESP32 family in Stage 5.

While Espressif's `esp-hal`, `esp-rtos`, `esp-radio`, `embassy-net`, and `trouble-host` provide rock-solid low-level building blocks, using them directly requires hundreds of lines of boilerplate for heap isolation, timer preemption, radio initialization, network runner tasks, DHCP loops, and GATT plumbing. **`esp-hal-air`** wraps those foundations behind a single, safe, clean API.

---

## 2. What This Crate Is (and What It Is Not)

### What It Is
* **A high-level wireless & networking wrapper** built on `esp-hal`, `esp-rtos`, `esp-radio`, `embassy-executor`, `embassy-net`, and `trouble-host`.
* **Async-first (`async/await`)** with zero OS overhead (`#![no_std]`).
* **Batteries-included**: Single initialization configures 240 MHz clocks, dual-zone heap memory (`esp-alloc` + quarantined radio heap), `esp-rtos` Embassy timers/preemption, and the persistent `radio_supervisor` task.

### What It Is Not
* **Not a replacement for `esp-hal`**: Builds directly on `esp-hal` for clocks, timers, RNG, and interrupts.
* **Not an ESP-IDF (`std` / FreeRTOS) wrapper**: Runs completely bare-metal using Embassy, `esp-rtos`, and Espressif's `no_std` radio blobs.
* **Not a TLS stack in v1**: HTTPS / MQTTS / TLS are outside v1 scope (`Error::TlsNotSupported`).

---

## 3. Architecture

```text
+-------------------------------------------------------------------+
|                        Your Application                           |
|   wifi.connect("SSID", "PASS").await   |   ble.advertise().await  |
|   radio.with_wifi(..., async |w| ...)  |   radio.with_ble(...)    |
+-------------------------------------------------------------------+
|                   esp-hal-air (Ergonomic Layer)                   |
|  • Safe init() -> (Radio, Board, Core1) + init_with_peripherals() |
|  • Layer 1: #[repr(C)] union RadioOverlay + radio_supervisor task |
|  • Layer 2: Quarantined Zone B radio heap (O(1) reset) + PHY cal  |
|  • Layer 3: Packed AtomicU32 [mode|leases] + epoch Net & leases   |
+-------------------------------------------------------------------+
|                 Core Rust Embedded Building Blocks                |
|  esp-hal (~1.1) | esp-rtos (preemption/Embassy) | esp-alloc       |
|  esp-radio (opt-level=3) | embassy-net (smoltcp) | trouble-host   |
+-------------------------------------------------------------------+
|              ESP32 Original (Dual-Core Xtensa LX6 @ 240 MHz)      |
+-------------------------------------------------------------------+
```

### Quarantined Overlay & Epoch-Lease Architecture
* **Safe Peripheral Partitioning**: `esp_hal_air::init` (and `init_with_peripherals`) returns `(Radio, Board, Core1)` without exposing aliased `WIFI`, `BT`, `TIMG0`, `SW_INTERRUPT`, or `CPU_CTRL` peripherals.
* **Layer 1 (`RadioOverlay` + `radio_supervisor`)**: Wi-Fi (`WifiSlot`) and BLE (`BleSlot`) share a single `#[repr(C)] union RadioOverlay` (`ManuallyDrop<WifiSlot>` / `ManuallyDrop<BleSlot>`) driven by one persistent `radio_supervisor` task on Core 0.
* **Layer 2 (Quarantined Radio Heap & PHY Snapshot)**:
  * **Zone A (`esp_alloc::HEAP`)**: Global user heap (`allocator` feature) — never wiped across radio switches.
  * **Zone B (Quarantined Radio Heap)**: Dedicated internal SRAM arena (`quarantined-radio-heap` feature, default) wired via `esp-radio`'s C allocator hooks (`esp-alloc` disabled on `esp-radio`). Across BLE ↔ Wi-Fi switches, PHY calibration data is snapshotted/restored (`esp_radio::phy_calibration_data` / `set_phy_calibration_data`) and Zone B performs an $O(1)$ reset gated on `live_allocs == 0`.
* **Layer 3 (Packed Mode/Lease State & Epoch Handles)**:
  * A packed `AtomicU32` (`[mode: 2 bits | leases: 30 bits]`) paired with a monotonic `epoch: u32` guards all access.
  * `Net` is a `Copy + 'static` handle containing only `epoch: u32` (no raw pointers). Operations acquire a lifetime-bounded `WifiLease<'a>` (`stack() -> Stack<'_>`), wake and cancel awaiting handles on drain, handle synchronous `Drop` without `.stop().await` via background teardown, and return `Err(Error::LeakedHandles(n))` instead of undefined behavior if leases are still held past `drain_timeout`.
  * Scoped helpers `Radio::with_ble` and `Radio::with_wifi` complement `start_ble` / `start_wifi`.

---

## 4. Cargo Features & Planned Protocol Stack

### Cargo Features
* `esp32` *(default)*: Target ESP32 Original.
* `wifi` *(default)*: Enable Wi-Fi + `embassy-net` (`smoltcp` TCP/UDP/DNS/DHCPv4/static IPv4).
* `ble` *(default)*: Enable BLE + `trouble-host` (`gatt`, `scan`).
* `http` *(default)*: Enable bounded plain-TCP HTTP/1.1 client (`reqwless`; `https://` returns `Error::TlsNotSupported`).
* `mqtt` *(default)*: Enable plain-TCP async MQTT v5 client (`rust-mqtt`; `mqtts://` returns `Error::TlsNotSupported`).
* `dhcp-server` *(default)*: Enable SoftAP DHCPv4 server (`edge-dhcp`; `https://` captive URLs return `Error::TlsNotSupported`).
* `http-server` *(default)*: Enable plain-TCP async HTTP/1.1 server (`picoserve`) and `ProvisioningPortal`.
* `allocator` *(default)*: Enable `esp-alloc/global-allocator` for Zone A user heap.
* `quarantined-radio-heap` *(default)*: Enable Zone B quarantined radio heap with $O(1)$ reset.
* `system-radio-heap`: Optional fallback routing `esp-radio` through `esp-alloc/compat` instead of Zone B.
* `storage`: Optional flash credential persistence (`esp-storage` + `sequential-storage`).
* `coex`: Optional simultaneous Wi-Fi + BLE coexistence (off by default to preserve SRAM).

Compile-time socket capacity for `RadioOverlay::wifi` is tunable via `ESP_HAL_AIR_WIFI_SOCKETS` (default: `8`, minimum: `2`).

### Feature Roadmap & Non-TLS Boundaries
* **Milestone 1 (Complete)**: Safe `(Radio, Board, Core1)` init, `init_with_peripherals`, 3-layer Quarantined Overlay & Epoch-Lease runtime, real `esp-radio` BLE & Wi-Fi bring-up/teardown, `WifiSession::scan`, optional `storage` (`CredentialStore`), and `memory_stats()` diagnostics.
* **Milestone 2 (Complete)**:
  * `Net` data plane: static IPv4 (`StaticIpv4Config` / `IpConfig`) alongside DHCPv4, DNS resolution (`resolve` / `resolve_all`), TCP client & listener (`TcpStream` / `TcpListener`), UDP sockets (`UdpSocket` / `UdpBuffers`), and tunable `WIFI_SOCKETS` (`ESP_HAL_AIR_WIFI_SOCKETS`)
  * Bounded plain-TCP async HTTP/1.1 client (`HttpClient` wrapping `reqwless`, `https://` fast-fails with `Error::TlsNotSupported`)
  * Plain-TCP async MQTT v5 client (`MqttClient` wrapping `rust-mqtt`, `mqtts://` fast-fails with `Error::TlsNotSupported`)
  * Runnable examples (`basic`, `wifi_net`, `http_client`, `mqtt_client`)
* **Milestone 3 (Complete)**:
  * SoftAP mode (`ApConfig`, `ApSession`, `Radio::start_ap`, `Radio::with_ap`) with integrated `edge-dhcp` DHCPv4 server (`DhcpServer` / `DhcpServerConfig`) and optional captive portal DNS responder (`CaptiveDnsServer` / `CaptiveDnsConfig`, UDP/53)
  * Bounded plain-TCP async HTTP/1.1 server (`HttpServer` / `HttpServerConfig` wrapping `picoserve` with concurrent workers and drain cancellation)
  * Turnkey `ProvisioningPortal` (`ProvisioningConfig`, form-urlencoded + JSON `/provision`, OS captive probes) + `CredentialStore` Core 1 flash-cache safety guards (`Core1FlashGuard` / `multicore_auto_park` around reads, writes, erases, and `FlashStorage::new`)
  * Non-TLS boundary enforced via `Error::TlsNotSupported`
  * Runnable examples (`softap_http`, `provisioning_portal`)
* **Milestone 4 (Complete)**:
  * Full BLE Peripheral GATT Server (`GattTable`, `GattBuffer`, `GattServer`, `GattChar`, `BleGattConnection`, read/write/notify/indicate, custom `BleAdvConfig`) & epoch-tagged `Ble` handle
  * Full BLE Central Scanner (`BleScanConfig`, `BleScanReport`, `BleScanStream`, `scan_with` / `scan_for` / `scan_until` driven via `EventHandler` in `radio_supervisor`) + outgoing `BleConnection` & GATT Client (`BleGattClient`, `BleNotificationStream`, auto-pumped `task()`, service/characteristic discovery, read/write/subscribe/indicate-confirm) with full `wait_draining()` cancellation safety
  * `Core1` ergonomics (`Core1Stack`, `Core1::spawn_static`, `Core1::is_running`, `StaticCell` re-export) & `esp_hal_air::sync` pre-bound to `CriticalSectionRawMutex` (`Channel`, `Signal`, `Mutex`, `RwLock`, `BlockingMutex`, `Watch`, `PubSubChannel`, `Pipe`, `GreedySemaphore`, `FairSemaphore`, `OnceLock`, `LazyLock`)
  * Runnable examples (`ble_to_wifi`, `dual_core_sensor`, `ble_central`)
* **Milestone 5 (Planned)**: Multi-chip expansion across ESP32-S3, C3, C6, S2, C2, and H2.

---

## 5. Requirements

### Hardware
* **MCU (v1)**: ESP32 Original (Dual-Core Xtensa LX6 @ 240 MHz — e.g., ESP32-WROOM-32, ESP32-DevKitC).
* **Memory**: Standard internal SRAM (no PSRAM required).
* **Cable**: USB-to-UART connection for flashing & serial monitor.

### Toolchain & Host Software
* **Rust `esp` toolchain** installed via `espup` (target: `xtensa-esp32-none-elf`).
* **`espflash`** (`cargo install espflash`) for flashing and serial monitoring.

---

## 6. Building & Flashing

Note: `Cargo.toml` sets `[profile.dev.package.esp-radio] opt-level = 3`, which is required for reliable Wi-Fi/BLE timing even in dev builds.

```bash
# Load the Xtensa toolchain environment (from espup)
source ~/export-esp.sh

# Check the library for ESP32
cargo check

# Build the example ELF binary (with memory/heap/IRAM diagnostics & BLE <-> Wi-Fi switch)
cargo build --example basic

# Build and flash the example to a connected ESP32 board
cargo run --example basic
```
