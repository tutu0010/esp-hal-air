# esp-hal-air

Arduino-simple async Wi-Fi, networking, and BLE for bare-metal (`#![no_std]`) Rust on ESP32.

Getting wireless working directly on `esp-hal` means wiring up clocks, `esp-rtos`, dual-zone heaps, `esp-radio`, `embassy-net` runner tasks, DHCP, and `trouble-host` boilerplate before sending a single packet. `esp-hal-air` wraps those pieces into a single `init()` call and an async API that stays out of your way.

```rust
let (radio, _board, _core1) = esp_hal_air::init(spawner, RadioConfig::default())?;

let mut wifi = radio.start_wifi(WifiConfig::default()).await?;
wifi.connect("MyNetwork", "password").await?;

let mut http = HttpClient::new(wifi.net());
let resp = http.get("http://example.com/").await?;

let radio = wifi.stop().await?;
```

## What's included

- **Wi-Fi & IPv4**: Station mode (DHCP or static IP), SoftAP with built-in DHCP server and captive DNS, async DNS, TCP client/listener, and UDP sockets.
- **Plain-TCP Protocols**: Bounded HTTP/1.1 client (`reqwless`), async HTTP/1.1 server (`picoserve`), MQTT v5 client (`rust-mqtt`), and a turnkey captive Wi-Fi provisioning portal.
- **BLE Peripheral & Central**: Custom advertising, GATT server (`read`, `write`, `notify`, `indicate`), active/passive scanning, and GATT client.
- **Dual-Core & Flash Storage**: Safe Core 1 spawning (`Core1::spawn_static`), cross-core sync aliases (`esp_hal_air::sync`), and NVS credential storage (`CredentialStore`) that parks Core 1 safely during flash writes.

## Why Wi-Fi and BLE switch cleanly

On an ESP32 without PSRAM, keeping both Wi-Fi and BLE stacks resident at the same time eats too much internal SRAM. `esp-hal-air` runs one radio mode at a time inside a shared memory overlay with a dedicated, resettable radio heap (`quarantined-radio-heap`). When you call `.stop().await` (or use scoped `radio.with_ble(...)` / `radio.with_wifi(...)`), it snapshots PHY calibration, resets the radio heap, and hands back `Radio` with your SRAM intact. Your own allocations in the global heap (`esp-alloc`) are never touched.

## Getting started

You'll need the Espressif Rust toolchain (`espup`) and `espflash`:

```bash
source ~/export-esp.sh
cargo run --release --example basic
```

Check out the `examples/` directory for `wifi_net`, `http_client`, `mqtt_client`, `softap_http`, `provisioning_portal`, `ble_to_wifi`, `dual_core_sensor`, and `ble_central`.

> Note: `esp-radio` needs optimization even in debug builds. Add `[profile.dev.package.esp-radio] opt-level = 3` to your `Cargo.toml` if you aren't building with `--release`.

## What's new in v0.1.2

v0.1.2 focuses on making the core runtime leaner and faster to run:

- **Lower overhead & faster switches:** Wi-Fi auto-reconnect now waits on link-down events instead of polling every 2 seconds, handle drain cancellation uses an intrusive waiter list with no 32-task cap, and Zone B resets immediately on clean teardown instead of sleeping first.
- **Tighter memory & heap hygiene:** HTTP `request_into()` now merges headers on the stack with zero per-request heap churn, `HttpClient` and `HttpServer` pack scratch buffers into contiguous slabs, Zone B enforces 8-byte alignment with in-place `realloc` shrinks and peak/failure stats, and `BleGattClient` caches characteristic properties and uses smaller stack buffers for small reads.
- **Better tuning & power control:** Added `CpuClock` selection in `RadioConfig`, runtime `WifiSession::set_power_save(...)`, a small TTL DNS cache, ramped STA connect retries, MSS-aligned HTTP RX buffers (`2920 B`), and compile-time `ESP_HAL_AIR_BLE_*` sizing knobs alongside `ESP_HAL_AIR_WIFI_SOCKETS`.

## Current scope (v0.1.2)

- **Target**: ESP32 Original (`xtensa-esp32-none-elf`). Other ESP32 chips (S3, C3, C6, etc.) are planned next.
- **No TLS in v1**: `https://` and `mqtts://` return `Error::TlsNotSupported`.
- **MQTT**: Targets MQTT v5.

## License

Dual-licensed under [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE).
