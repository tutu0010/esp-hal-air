#![no_std]
#![no_main]

extern crate alloc;

use esp_backtrace as _;
use esp_hal_air::prelude::*;
use heapless::String;

esp_bootloader_esp_idf::esp_app_desc!();

const PROV_SERVICE_UUID: u16 = 0xFFE0;
const SSID_CHAR_UUID: u16 = 0xFFE1;
const PASS_CHAR_UUID: u16 = 0xFFE2;
const APPLY_CHAR_UUID: u16 = 0xFFE3;
const STATUS_CHAR_UUID: u16 = 0xFFE4;

#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    esp_println::logger::init_logger_from_env();

    let (radio, _board, _core1) =
        esp_hal_air::init(spawner, RadioConfig::default()).expect("init failed");

    // 1. Define the BLE GATT Provisioning Service with zero-unsafe `GattBuffer`.
    let mut gatt_storage = [0u8; 160];
    let mut gatt_buf = GattBuffer::new(&mut gatt_storage);

    let mut table = GattTable::<24>::new();
    table
        .add_gap_service("esp32-ble-prov")
        .expect("GAP service fits in table");

    let mut svc = table
        .add_service(PROV_SERVICE_UUID)
        .expect("provisioning service fits in table");
    let ssid_char = svc
        .add_bytes(
            SSID_CHAR_UUID,
            GattProps::READ_WRITE,
            b"",
            gatt_buf.alloc(32).expect("ssid storage"),
        )
        .expect("ssid char");
    let pass_char = svc
        .add_bytes(
            PASS_CHAR_UUID,
            GattProps::WRITE,
            b"",
            gatt_buf.alloc(64).expect("pass storage"),
        )
        .expect("pass char");
    let apply_char = svc
        .add_value::<u8>(APPLY_CHAR_UUID, GattProps::WRITE, 0)
        .expect("apply char");
    let status_char = svc
        .add_value::<u8>(STATUS_CHAR_UUID, GattProps::READ_NOTIFY, 0)
        .expect("status char");
    svc.finish();

    let server = table.build::<8>();

    // 2. Start BLE Peripheral and wait for a mobile app / central to provision Wi-Fi credentials.
    let mut ble = radio
        .start_ble(BleConfig::new("esp32-ble-prov"))
        .await
        .expect("start_ble failed");

    let ble_addr = ble.address().await.expect("read BLE address failed");
    let adv_cfg = BleAdvConfig {
        device_name: Some("esp32-ble-prov"),
        service_uuids_16: &[PROV_SERVICE_UUID],
        ..Default::default()
    };
    ble.advertise_with(&adv_cfg)
        .await
        .expect("BLE advertise failed");
    log::info!(
        "BLE Provisioning ready at {} (service 0x{:04X}); write SSID(0x{:04X}), PASS(0x{:04X}), then 1 to APPLY(0x{:04X})",
        ble_addr,
        PROV_SERVICE_UUID,
        SSID_CHAR_UUID,
        PASS_CHAR_UUID,
        APPLY_CHAR_UUID,
    );

    let mut provisioned_ssid: String<32> = String::new();
    let mut provisioned_pass: String<64> = String::new();

    'provision: loop {
        let gatt = ble
            .accept_gatt_with(&adv_cfg, &server)
            .await
            .expect("BLE accept_gatt failed");
        log::info!(
            "BLE client connected: {} (ATT MTU={})",
            gatt.peer_address(),
            gatt.att_mtu()
        );

        loop {
            match gatt.next().await.expect("GATT server next failed") {
                GattServerEvent::Write(write) => {
                    if write.matches(&ssid_char) {
                        if write.data().is_empty() || write.data().len() > 32 {
                            let _ = write
                                .reject(AttErrorCode::INVALID_ATTRIBUTE_VALUE_LENGTH)
                                .await;
                            continue;
                        }
                        if let Ok(s) = write.as_str() {
                            log::info!("Received SSID via BLE: '{}'", s);
                            let _ = write.accept().await;
                        } else {
                            let _ = write.reject(AttErrorCode::UNLIKELY_ERROR).await;
                        }
                    } else if write.matches(&pass_char) {
                        if write.data().len() > 64 {
                            let _ = write
                                .reject(AttErrorCode::INVALID_ATTRIBUTE_VALUE_LENGTH)
                                .await;
                            continue;
                        }
                        if write.as_str().is_ok() {
                            log::info!("Received Wi-Fi passphrase ({} bytes)", write.data().len());
                            let _ = write.accept().await;
                        } else {
                            let _ = write.reject(AttErrorCode::UNLIKELY_ERROR).await;
                        }
                    } else if write.matches(&apply_char) {
                        let cmd = write.value::<u8>().unwrap_or(0);
                        let _ = write.accept().await;
                        if cmd == 1 {
                            let mut raw_ssid = [0u8; 32];
                            let mut raw_pass = [0u8; 64];
                            if let Ok(s) = server.get_str(&ssid_char, &mut raw_ssid)
                                && !s.is_empty()
                                && let Ok(p) = server.get_str(&pass_char, &mut raw_pass)
                            {
                                provisioned_ssid.clear();
                                provisioned_pass.clear();
                                let _ = provisioned_ssid.push_str(s);
                                let _ = provisioned_pass.push_str(p);
                                let _ = status_char.notify(&gatt, &1).await;
                                Timer::after(Duration::from_millis(100)).await;
                                break 'provision;
                            } else {
                                let _ = status_char.notify(&gatt, &2).await;
                            }
                        }
                    } else {
                        let _ = write.accept().await;
                    }
                }
                GattServerEvent::Disconnected { reason } => {
                    log::info!("BLE client disconnected (reason=0x{:02X}); waiting again...", reason);
                    break;
                }
                _ => {}
            }
        }
    }

    // 3. Tear down BLE cleanly -> Zone B O(1) reset -> switch to Wi-Fi with full SRAM.
    let radio = ble.stop().await.expect("ble.stop failed");
    let stats = esp_hal_air::memory_stats();
    log::info!(
        "Switched off BLE: mode={:?} ZoneB_live={} ZoneB_resets={} ZoneA_free={}",
        stats.radio_mode,
        stats.radio_live_allocs,
        stats.radio_heap_resets,
        stats.user_heap_free,
    );

    let mut wifi = radio
        .start_wifi(WifiConfig::default())
        .await
        .expect("start_wifi failed");
    wifi.connect(&provisioned_ssid, &provisioned_pass)
        .await
        .expect("Wi-Fi connect failed");

    let net = wifi.net();
    log::info!(
        "Wi-Fi connected to '{}' (ip={:?})",
        provisioned_ssid,
        net.ip_config()
    );

    let mut http = HttpClient::new(net);
    match http.get("http://example.com/").await {
        Ok(resp) => log::info!("HTTP GET / status={} len={}", resp.status, resp.body.len()),
        Err(err) => log::warn!("HTTP GET failed: {:?}", err),
    }

    let _radio = wifi.stop().await.expect("wifi.stop failed");
    log::info!("ble_to_wifi capstone complete!");

    loop {
        Timer::after(Duration::from_secs(5)).await;
    }
}
