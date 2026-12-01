#![no_std]
#![no_main]

extern crate alloc;

use alloc::format;

use embassy_futures::select::{Either3, select3};
use esp_backtrace as _;
use esp_hal_air::prelude::*;

esp_bootloader_esp_idf::esp_app_desc!();

#[derive(Debug, Clone, Copy)]
struct SensorSample {
    seq: u32,
    temp_centi_c: i16,
}

static CORE1_STACK: StaticCell<Core1Stack<4096>> = StaticCell::new();
static SENSOR_CH: sync::Channel<SensorSample, 8> = sync::Channel::new();
static ALERT_SIG: sync::Signal<u8> = sync::Signal::new();

const ENV_SENSING_UUID: u16 = 0x181A;
const TEMP_CHAR_UUID: u16 = 0x2A6E;
const ALERT_LEVEL_UUID: u16 = 0x2A06;

#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    esp_println::logger::init_logger_from_env();

    let (mut radio, board) =
        esp_hal_air::init(spawner, RadioConfig::default()).expect("init failed");

    // 1. Spawn a real-time sensor sampling loop on Core 1 with zero `unsafe` or `static mut`.
    let core1_guard = board
        .core1
        .spawn_static(&CORE1_STACK, || {
            let delay = esp_hal::delay::Delay::new();
            let mut seq = 0u32;
            loop {
                seq = seq.wrapping_add(1);
                // Simulated 22.00°C..=29.50°C waveform in centi-degrees Celsius.
                let temp_centi_c = 2200 + ((seq % 16) as i16) * 50;
                let _ = SENSOR_CH.try_send(SensorSample { seq, temp_centi_c });
                if temp_centi_c >= 2900 {
                    ALERT_SIG.signal(1);
                }
                delay.delay_millis(250);
            }
        })
        .expect("core1.spawn_static failed");
    core1_guard.detach();

    // 2. Define BLE Environmental Sensing GATT Server (`0x181A`).
    let mut table = GattTable::<20>::new();
    table
        .add_gap_service("esp32-sensor")
        .expect("GAP service fits");
    let mut svc = table.add_service(ENV_SENSING_UUID).expect("ESS fits");
    let temp_char = svc
        .add_value::<i16>(TEMP_CHAR_UUID, GattProps::READ_NOTIFY, 2200)
        .expect("temp char");
    let alert_char = svc
        .add_value::<u8>(ALERT_LEVEL_UUID, GattProps::READ_INDICATE, 0)
        .expect("alert char");
    svc.finish();
    let server = table.build::<8>();

    let adv_cfg = BleAdvConfig {
        device_name: Some("esp32-sensor"),
        service_uuids_16: &[ENV_SENSING_UUID],
        ..Default::default()
    };

    // 3. Stream Core 1 sensor samples over BLE GATT Notify & Indicate for 15 seconds.
    let mut latest = SensorSample {
        seq: 0,
        temp_centi_c: 2200,
    };

    radio
        .with_ble(BleConfig::new("esp32-sensor"), async |ble| {
            ble.advertise_with(&adv_cfg).await?;
            log::info!(
                "Core 1 active={}; BLE sensor advertising (waiting up to 15s for central)...",
                Core1::is_running()
            );

            match ble.accept_with_timeout(Duration::from_secs(15)).await {
                Ok(conn) => {
                    let gatt = conn.into_gatt(&server)?;
                    log::info!("Central connected: {}", gatt.peer_address());
                    loop {
                        match select3(gatt.next(), SENSOR_CH.receive(), ALERT_SIG.wait()).await {
                            Either3::First(Ok(GattServerEvent::Disconnected { reason })) => {
                                log::info!("Central disconnected (reason=0x{:02X})", reason);
                                break;
                            }
                            Either3::First(Ok(GattServerEvent::IndicationConfirmed)) => {
                                log::info!("Alert indication confirmed by central");
                            }
                            Either3::First(Ok(_)) => {}
                            Either3::First(Err(err)) => return Err(err),
                            Either3::Second(sample) => {
                                latest = sample;
                                temp_char.notify(&gatt, &sample.temp_centi_c).await?;
                            }
                            Either3::Third(level) => {
                                alert_char.indicate(&gatt, &level).await?;
                            }
                        }
                    }
                }
                Err(_) => {
                    // Drain any Core 1 sample produced while waiting.
                    while let Ok(sample) = SENSOR_CH.try_receive() {
                        latest = sample;
                    }
                    log::info!(
                        "No BLE central connected within 15s; latest Core 1 sample: {:?}",
                        latest
                    );
                }
            }
            Ok(())
        })
        .await
        .expect("BLE sensor phase failed");

    // 4. Optional Wi-Fi telemetry upload using the same Core 1 sync channel after BLE -> Wi-Fi switch.
    if let Some(ssid) = option_env!("WIFI_SSID") {
        let pass = option_env!("WIFI_PASS").unwrap_or("");
        radio
            .with_wifi(WifiConfig::default(), async |wifi| {
                wifi.connect(ssid, pass).await?;
                while let Ok(sample) = SENSOR_CH.try_receive() {
                    latest = sample;
                }
                let payload = format!(
                    "{{\"seq\":{},\"temp_centi_c\":{}}}",
                    latest.seq, latest.temp_centi_c
                );
                let mut client = HttpClient::new(wifi.net());
                if let Some(url) = option_env!("TELEMETRY_URL") {
                    let resp = client
                        .post(url, Some("application/json"), payload.as_bytes())
                        .await?;
                    log::info!("Uploaded Core 1 telemetry: HTTP {}", resp.status);
                } else {
                    log::info!("Wi-Fi connected; ready to upload payload={}", payload);
                }
                Ok(())
            })
            .await
            .expect("Wi-Fi telemetry phase failed");
    }

    let stats = esp_hal_air::memory_stats();
    log::info!(
        "dual_core_sensor complete! Core1_running={} ZoneB_resets={} ZoneA_free={}",
        Core1::is_running(),
        stats.radio_heap_resets,
        stats.user_heap_free
    );

    loop {
        Timer::after(Duration::from_secs(5)).await;
    }
}
