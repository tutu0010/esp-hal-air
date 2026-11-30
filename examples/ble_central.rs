#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal_air::prelude::*;

esp_bootloader_esp_idf::esp_app_desc!();

const TARGET_SERVICE_UUID: u16 = 0x181A;
const TARGET_CHAR_UUID: u16 = 0x2A6E;

#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    esp_println::logger::init_logger_from_env();

    let (radio, _board, _core1) =
        esp_hal_air::init(spawner, RadioConfig::default()).expect("init failed");

    let mut ble = radio
        .start_ble(BleConfig::new("esp32-central"))
        .await
        .expect("start_ble failed");

    let target_name = option_env!("BLE_TARGET_NAME");

    // 1. Scan briefly and log nearby BLE devices.
    log::info!("Scanning for nearby BLE devices (3s)...");
    let reports = ble
        .scan_for::<12>(Duration::from_secs(3), &BleScanConfig::default())
        .await
        .expect("BLE scan_for failed");
    for report in &reports {
        log::info!(
            "  {} | rssi={} dBm | connectable={} | name={:?}",
            report.address,
            report.rssi,
            report.connectable,
            report.name(),
        );
    }

    // 2. Find a matching peripheral by name or Environmental Sensing service (0x181A).
    let found = ble
        .scan_until(Duration::from_secs(5), &BleScanConfig::default(), |r| {
            if !r.connectable {
                return false;
            }
            if let Some(name) = target_name {
                r.name() == Some(name)
            } else {
                r.has_service_uuid_16(TARGET_SERVICE_UUID) || r.name() == Some("esp32-sensor")
            }
        })
        .await
        .expect("BLE scan_until failed");

    if let Some(target) = found {
        log::info!(
            "Connecting to {} (name={:?})...",
            target.address,
            target.name()
        );
        let conn = ble.connect(target.address).await.expect("BLE connect failed");
        conn.with_gatt_client::<16, _>(async |client| {
            let svcs = client.services().await?;
            log::info!("Discovered {} GATT service(s)", svcs.len());
            for svc in &svcs {
                log::info!("  Service {} ({:?})", svc.uuid(), svc.handle_range());
            }

            let matched = client.services_by_uuid(TARGET_SERVICE_UUID).await?;
            if let Some(svc) = matched.first() {
                let ch = client.characteristic(svc, TARGET_CHAR_UUID).await?;
                if let Ok(val) = client.read::<i16>(&ch).await {
                    log::info!("Initial temperature value: {} (0.01 C)", val);
                }
                if ch.can_notify() {
                    let mut stream = client.subscribe(&ch).await?;
                    for _ in 0..5 {
                        if let Some(notif) = stream.next_with_timeout(Duration::from_secs(3)).await? {
                            log::info!("Notification bytes: {:02x?}", notif.data());
                        }
                    }
                    client.unsubscribe(&ch).await?;
                } else if ch.can_indicate() {
                    let mut stream = client.subscribe_indications(&ch).await?;
                    for _ in 0..5 {
                        if let Some(ind) = stream.next_with_timeout(Duration::from_secs(3)).await? {
                            log::info!("Indication bytes: {:02x?}", ind.data());
                        }
                    }
                    client.unsubscribe(&ch).await?;
                }
            }
            Ok(())
        })
        .await
        .expect("GATT client session failed");
        conn.disconnect();
    } else {
        log::info!("No matching BLE peripheral found.");
    }

    let _radio = ble.stop().await.expect("ble.stop failed");
    log::info!("ble_central example finished cleanly.");

    loop {
        Timer::after(Duration::from_secs(5)).await;
    }
}
