#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal_air::prelude::*;

esp_bootloader_esp_idf::esp_app_desc!();

fn log_stats(stage: &str) {
    let s = esp_hal_air::memory_stats();
    log::info!(
        "[{}] mode={:?} epoch={} leases={} | ZoneA free={}/{} | ZoneB free={}/{} live={} resets={} | IRAM used={} free={} | stack_headroom={}",
        stage,
        s.radio_mode,
        s.radio_epoch,
        s.radio_leases,
        s.user_heap_free,
        s.user_heap_total,
        s.radio_heap_free,
        s.radio_heap_total,
        s.radio_live_allocs,
        s.radio_heap_resets,
        s.iram_used,
        s.iram_free,
        s.dram_stack_headroom,
    );
}

#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    esp_println::logger::init_logger_from_env();

    let (radio, _board, _core1) = esp_hal_air::init(spawner, RadioConfig::default())
        .expect("failed to initialize esp-hal-air");

    log::info!("esp-hal-air initialized at 240 MHz!");
    log_stats("after init");

    // 1. Start BLE, advertise briefly, then tear down cleanly.
    let mut ble = radio
        .start_ble(BleConfig::default())
        .await
        .expect("failed to start BLE");
    ble.advertise().await.expect("failed to start BLE advertising");
    log_stats("ble advertising");

    let radio = ble.stop().await.expect("failed to stop BLE");
    log_stats("after ble stop");

    // 2. Switch cleanly to Wi-Fi using the reclaimed Radio handle and inspect `Net`.
    let wifi = radio
        .start_wifi(WifiConfig::default())
        .await
        .expect("failed to start Wi-Fi");
    let net = wifi.net();
    log::info!("Wi-Fi active on epoch={}, net_active={}", net.epoch(), net.is_active());
    log_stats("wifi started");

    let mut radio = wifi.stop().await.expect("failed to stop Wi-Fi");
    log::info!("After Wi-Fi stop: stale net_active={}", net.is_active());
    log_stats("after wifi stop");

    // 3. Demonstrate scoped session helpers (`with_ble` / `with_wifi`).
    radio
        .with_ble(BleConfig::default(), async |ble| {
            ble.advertise().await?;
            Timer::after(Duration::from_millis(200)).await;
            Ok(())
        })
        .await
        .expect("scoped BLE session failed");
    log_stats("after scoped ble");

    radio
        .with_wifi(WifiConfig::default(), async |wifi| {
            let scoped_net = wifi.net();
            let _lease = scoped_net.lease()?;
            Ok(())
        })
        .await
        .expect("scoped Wi-Fi session failed");
    log_stats("after scoped wifi");

    loop {
        Timer::after(Duration::from_secs(5)).await;
    }
}
