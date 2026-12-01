#![no_std]
#![no_main]

use core::sync::atomic::{AtomicU32, Ordering};

use esp_backtrace as _;
use esp_hal::system::Stack;
use esp_hal_air::prelude::*;

esp_bootloader_esp_idf::esp_app_desc!();

static mut CORE1_STACK: Stack<4096> = Stack::new();
static CORE1_HEARTBEATS: AtomicU32 = AtomicU32::new(0);

#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    esp_println::logger::init_logger_from_env();

    let (radio, board) =
        esp_hal_air::init(spawner, RadioConfig::default()).expect("init failed");

    // Start an active Core 1 XIP workload BEFORE touching flash (`CredentialStore`)
    // to exercise Core 1 flash-cache safety guards across new/load/save/clear.
    let _core1_guard = board
        .core1
        .spawn(
            // SAFETY: Static stack exclusively passed once to `core1.spawn`.
            unsafe { &mut *core::ptr::addr_of_mut!(CORE1_STACK) },
            || {
                let delay = esp_hal::delay::Delay::new();
                loop {
                    CORE1_HEARTBEATS.fetch_add(1, Ordering::Relaxed);
                    delay.delay_millis(50);
                }
            },
        )
        .expect("core1 spawn failed");

    Timer::after(Duration::from_millis(120)).await;
    log::info!(
        "Core 1 active (heartbeats={}); opening CredentialStore safely...",
        CORE1_HEARTBEATS.load(Ordering::Relaxed)
    );

    let mut store =
        CredentialStore::new(board.flash, DEFAULT_NVS_RANGE).expect("CredentialStore::new failed");

    if option_env!("CLEAR_CREDS").is_some_and(|v| v == "1") {
        store
            .clear_wifi_credentials()
            .await
            .expect("clear_wifi_credentials failed");
        log::info!("Cleared stored credentials because CLEAR_CREDS=1");
    }

    let portal_cfg = ProvisioningConfig::new("esp-hal-air-setup")
        .expect("valid portal SSID")
        .with_scan_before_ap(true);
    let portal = ProvisioningPortal::with_config(portal_cfg).expect("valid portal config");

    log::info!(
        "Starting connect_or_provision (Core 1 heartbeats={})...",
        CORE1_HEARTBEATS.load(Ordering::Relaxed)
    );
    let (wifi, creds) = portal
        .connect_or_provision(radio, &mut store, WifiConfig::default())
        .await
        .expect("provisioning / Wi-Fi connect failed");

    let net = wifi.net();
    log::info!(
        "Connected to '{}' (ip={:?}, Core 1 heartbeats={})",
        creds.ssid,
        net.ip_config(),
        CORE1_HEARTBEATS.load(Ordering::Relaxed),
    );

    // Quick verification that Core 1 is still alive and Zone B reset cleanly across AP -> STA.
    let stats = esp_hal_air::memory_stats();
    log::info!(
        "Stats: mode={:?} epoch={} ZoneA_free={} ZoneB_resets={}",
        stats.radio_mode,
        stats.radio_epoch,
        stats.user_heap_free,
        stats.radio_heap_resets,
    );

    let _radio = wifi.stop().await.expect("wifi.stop failed");
    log::info!("Provisioning demo finished cleanly.");

    loop {
        Timer::after(Duration::from_secs(5)).await;
    }
}
