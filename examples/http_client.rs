#![no_std]
#![no_main]

use esp_backtrace as _;
use esp_hal_air::prelude::*;

esp_bootloader_esp_idf::esp_app_desc!();

#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    esp_println::logger::init_logger_from_env();

    let (radio, _board, _core1) =
        esp_hal_air::init(spawner, RadioConfig::default()).expect("init failed");

    let ssid = option_env!("WIFI_SSID").unwrap_or("YOUR_SSID");
    let pass = option_env!("WIFI_PASS").unwrap_or("YOUR_PASSWORD");

    let mut wifi = radio
        .start_wifi(WifiConfig::default())
        .await
        .expect("start_wifi failed");
    let net = wifi.net();

    wifi.connect(ssid, pass).await.expect("Wi-Fi connect failed");
    log::info!("Connected! IPv4 config: {:?}", net.ip_config());

    let mut http = HttpClient::new(net);

    // 1. Verify v1 non-TLS boundary: `https://` must fail fast with Error::TlsNotSupported.
    let tls_err = http.get("https://example.com").await;
    assert_eq!(tls_err, Err(Error::TlsNotSupported));
    log::info!("Verified https:// fast-fail: {:?}", tls_err);

    // 2. Bounded plain-TCP HTTP GET.
    match http.get("http://example.com/").await {
        Ok(resp) => {
            log::info!(
                "GET http://example.com/ -> status={} body_len={}",
                resp.status,
                resp.body.len()
            );
            if let Ok(text) = resp.text() {
                let preview = &text[..text.len().min(160)];
                log::info!("Body preview:\n{}", preview);
            }
        }
        Err(err) => log::warn!("HTTP GET failed: {:?}", err),
    }

    // 3. Bounded plain-TCP HTTP POST.
    match http
        .post(
            "http://httpbin.org/post",
            Some("application/json"),
            br#"{"crate":"esp-hal-air","milestone":2}"#,
        )
        .await
    {
        Ok(resp) => {
            log::info!(
                "POST http://httpbin.org/post -> status={} body_len={}",
                resp.status,
                resp.body.len()
            );
        }
        Err(err) => log::warn!("HTTP POST failed: {:?}", err),
    }

    let _radio = wifi.stop().await.expect("wifi stop failed");
    log::info!("Wi-Fi stopped cleanly after HTTP demo");

    loop {
        Timer::after(Duration::from_secs(5)).await;
    }
}
