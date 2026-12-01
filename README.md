# esp-hal-air

Arduino-simple async Wi-Fi, networking, and BLE for bare-metal (`#![no_std]`) Rust on ESP32.

Getting wireless working directly on `esp-hal` means wiring up clocks, `esp-rtos`, dual-zone heaps, `esp-radio`, `embassy-net` runner tasks, DHCP, and `trouble-host` boilerplate before sending a single packet. `esp-hal-air` wraps those pieces into a single `init()` call and an async API that stays out of your way.

```rust
let (radio, board) = esp_hal_air::init(spawner, RadioConfig::default())?;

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
# ESP32
cargo run -p esp-hal-air-examples --bin basic --features esp32 --release
# ESP32-S3
cargo run -p esp-hal-air-examples --bin basic --no-default-features --features esp32s3 --target xtensa-esp32s3-none-elf --release
```

Check out the `examples/` workspace crate for `wifi_net`, `http_client`, `mqtt_client`, `softap_http`, `provisioning_portal`, `ble_to_wifi`, `dual_core_sensor`, and `ble_central`.

> Note: `esp-radio` needs optimization even in debug builds. Add `[profile.dev.package.esp-radio] opt-level = 3` to your `Cargo.toml` if you aren't building with `--release`.

## Current scope (v0.2.0-dev)

- **Targets**: ESP32 (`xtensa-esp32-none-elf`) and ESP32-S3 (`xtensa-esp32s3-none-elf`), with chip auto-detection and capability gating via `esp-metadata-generated`. RISC-V targets (C3, C6, C5, C61) are next.
- **No TLS in v1**: `https://` and `mqtts://` return `Error::TlsNotSupported`.
- **MQTT**: Targets MQTT v5.

## License

Dual-licensed under [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE).
