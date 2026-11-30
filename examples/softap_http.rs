#![no_std]
#![no_main]

extern crate alloc;

use alloc::format;

use esp_backtrace as _;
use esp_hal_air::prelude::*;
use picoserve::{
    response::Response,
    routing::{get, post},
};

esp_bootloader_esp_idf::esp_app_desc!();

#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    esp_println::logger::init_logger_from_env();

    let (radio, _board, _core1) =
        esp_hal_air::init(spawner, RadioConfig::default()).expect("init failed");

    let ap_ssid = option_env!("AP_SSID").unwrap_or("esp-hal-air-ap");
    let ap_pass = option_env!("AP_PASS").unwrap_or("");

    let dhcp_cfg = DhcpServerConfig::default()
        .with_captive_url("http://192.168.4.1/")
        .expect("valid plain-http captive url");

    // Verify v1 non-TLS boundary on DHCP Option 114 captive portal URL:
    assert_eq!(
        DhcpServerConfig::default().with_captive_url("https://192.168.4.1/"),
        Err(Error::TlsNotSupported)
    );

    let mut ap_cfg = ApConfig::new(ap_ssid)
        .expect("valid AP SSID")
        .with_dhcp_server(Some(dhcp_cfg))
        .with_captive_dns(Some(CaptiveDnsConfig::default()));
    if !ap_pass.is_empty() {
        ap_cfg = ap_cfg.with_password(ap_pass).expect("valid AP password");
    }

    let ap = radio.start_ap(ap_cfg).await.expect("start_ap failed");
    let net = ap.net();
    net.wait_config_up().await.expect("AP config up failed");

    let stats = esp_hal_air::memory_stats();
    log::info!(
        "SoftAP '{}' up at http://{}/ (mac={:02x?}, available_sockets={:?}, ZoneA_free={}, ZoneB_free={})",
        ap.ssid(),
        ap.ip(),
        ap.mac_address(),
        net.available_sockets(),
        stats.user_heap_free,
        stats.radio_heap_free,
    );

    let shutdown = embassy_sync::signal::Signal::<
        embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex,
        (),
    >::new();

    let router = picoserve::Router::new()
        .route(
            "/",
            get(async || {
                let s = esp_hal_air::memory_stats();
                let body = format!(
                    "<!DOCTYPE html><html><body style=\"font-family:sans-serif;padding:1.5rem\">\
                     <h1>esp-hal-air SoftAP</h1>\
                     <p>Mode: {:?} | Epoch: {} | Leases: {}</p>\
                     <p>Zone A free: {} / {} bytes</p>\
                     <p>Zone B free: {} / {} bytes (resets: {})</p>\
                     <p><a href=\"/api/stats\">JSON stats</a></p>\
                     <form method=\"POST\" action=\"/stop\"><button type=\"submit\">Stop SoftAP</button></form>\
                     </body></html>",
                    s.radio_mode,
                    s.radio_epoch,
                    s.radio_leases,
                    s.user_heap_free,
                    s.user_heap_total,
                    s.radio_heap_free,
                    s.radio_heap_total,
                    s.radio_heap_resets,
                );
                Response::ok(body).with_content_type("text/html; charset=utf-8")
            }),
        )
        .route(
            "/api/stats",
            get(async || {
                let s = esp_hal_air::memory_stats();
                let json = format!(
                    "{{\"epoch\":{},\"leases\":{},\"user_heap_free\":{},\"radio_heap_free\":{},\"radio_heap_resets\":{}}}",
                    s.radio_epoch,
                    s.radio_leases,
                    s.user_heap_free,
                    s.radio_heap_free,
                    s.radio_heap_resets,
                );
                Response::ok(json).with_content_type("application/json")
            }),
        )
        .route(
            "/stop",
            post(async || {
                shutdown.signal(());
                "Stopping SoftAP...\n"
            }),
        );

    let server = HttpServer::new(net);
    server
        .serve_until(&router, shutdown.wait())
        .await
        .expect("HTTP server failed");

    let _radio = ap.stop().await.expect("ap.stop failed");
    let after = esp_hal_air::memory_stats();
    log::info!(
        "SoftAP stopped cleanly! mode={:?} stale_net_active={} ZoneB_resets={}",
        after.radio_mode,
        net.is_active(),
        after.radio_heap_resets,
    );

    loop {
        Timer::after(Duration::from_secs(5)).await;
    }
}
