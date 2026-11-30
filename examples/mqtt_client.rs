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
    let broker = option_env!("MQTT_BROKER").unwrap_or("mqtt://broker.hivemq.com:1883");

    let mut wifi = radio
        .start_wifi(WifiConfig::default())
        .await
        .expect("start_wifi failed");
    let net = wifi.net();

    wifi.connect(ssid, pass).await.expect("Wi-Fi connect failed");
    log::info!("Connected! IPv4 config: {:?}", net.ip_config());

    // 1. Verify v1 non-TLS boundary: `mqtts://` must fail fast with Error::TlsNotSupported.
    let tls_err = MqttClient::connect(
        net,
        "mqtts://broker.hivemq.com:8883",
        MqttConfig::default(),
    )
    .await;
    assert!(matches!(tls_err, Err(Error::TlsNotSupported)));
    log::info!("Verified mqtts:// fast-fail: Err(Error::TlsNotSupported)");

    // 2. Connect to plain-TCP MQTT v5 broker, subscribe, publish, receive, ping, and disconnect.
    let cfg = MqttConfig::default()
        .with_client_id("esp-hal-air-m2-demo")
        .with_keep_alive_secs(30);

    match MqttClient::connect(net, broker, cfg).await {
        Ok(mut mqtt) => {
            log::info!("MQTT connected as client_id={}", mqtt.client_id());
            let topic = "esp-hal-air/milestone2/demo";

            if let Err(err) = mqtt.subscribe(topic, MqttQos::AtLeastOnce).await {
                log::warn!("MQTT subscribe failed: {:?}", err);
            } else {
                log::info!("Subscribed to {}", topic);
                if let Err(err) = mqtt
                    .publish(topic, b"hello from esp-hal-air!", MqttQos::AtLeastOnce, false)
                    .await
                {
                    log::warn!("MQTT publish failed: {:?}", err);
                } else {
                    log::info!("Published QoS1 message, waiting for echo...");
                    match mqtt.poll_timeout(Duration::from_secs(10)).await {
                        Ok(Some(MqttEvent::Message(msg))) => {
                            log::info!(
                                "Received MQTT message on {}: {:?}",
                                msg.topic,
                                msg.payload_str()
                            );
                        }
                        Ok(other) => log::info!("MQTT poll_timeout yielded: {:?}", other),
                        Err(err) => log::warn!("MQTT recv failed: {:?}", err),
                    }
                }
            }

            let _ = mqtt.ping().await;
            let _ = mqtt.disconnect().await;
            log::info!("MQTT disconnected cleanly");
        }
        Err(err) => log::warn!("MQTT connect failed: {:?}", err),
    }

    let _radio = wifi.stop().await.expect("wifi stop failed");
    log::info!("Wi-Fi stopped cleanly after MQTT demo");

    loop {
        Timer::after(Duration::from_secs(5)).await;
    }
}
