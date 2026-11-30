#![no_std]
#![no_main]

extern crate alloc;

use alloc::boxed::Box;
use core::net::Ipv4Addr;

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

    // Demonstrate constructing a static IPv4 configuration alongside DHCP.
    let example_static = StaticIpv4Config::new(Ipv4Addr::new(192, 168, 1, 200), 24)
        .expect("valid CIDR prefix")
        .with_gateway(Ipv4Addr::new(192, 168, 1, 1))
        .with_dns(Ipv4Addr::new(1, 1, 1, 1));
    log::info!(
        "WIFI_SOCKETS={} | static example config={:?}",
        WIFI_SOCKETS,
        example_static
    );

    let mut wifi = radio
        .start_wifi(WifiConfig::default())
        .await
        .expect("start_wifi failed");
    let net = wifi.net();
    log::info!(
        "Wi-Fi started: socket_capacity={}, available_sockets={:?}",
        net.socket_capacity(),
        net.available_sockets()
    );

    wifi.connect(ssid, pass).await.expect("Wi-Fi connect failed");
    log::info!("Connected! IPv4 config: {:?}", net.ip_config());

    // 1. DNS resolution
    match net.resolve("example.com").await {
        Ok(ip) => log::info!("DNS resolved example.com -> {}", ip),
        Err(err) => log::warn!("DNS resolve failed: {:?}", err),
    }

    // 2. Plain-TCP client request (using heap-boxed buffers to keep task stack lean)
    let mut rx_buf = Box::new([0u8; 1024]);
    let mut tx_buf = Box::new([0u8; 512]);
    match net
        .tcp_connect(("example.com", 80), &mut *rx_buf, &mut *tx_buf)
        .await
    {
        Ok(mut stream) => {
            log::info!("TCP connected to {:?}", stream.remote_endpoint());
            let req = b"HEAD / HTTP/1.0\r\nHost: example.com\r\nConnection: close\r\n\r\n";
            if stream.write_all(req).await.is_ok() && stream.flush().await.is_ok() {
                let mut resp = [0u8; 128];
                if let Ok(n) = stream.read(&mut resp).await {
                    let preview = core::str::from_utf8(&resp[..n]).unwrap_or("<non-utf8>");
                    log::info!("TCP response ({} bytes):\n{}", n, preview);
                }
            }
            let _ = stream.close().await;
        }
        Err(err) => log::warn!("TCP connect failed: {:?}", err),
    }

    // 3. UDP socket (NTP time probe to pool.ntp.org:123)
    let mut udp_bufs = Box::new(UdpBuffers::<256, 256, 2, 2>::new());
    match net.udp_bind(0, &mut *udp_bufs) {
        Ok(mut udp) => {
            log::info!("UDP bound to local port {}", udp.local_port());
            let mut ntp_req = [0u8; 48];
            ntp_req[0] = 0x1B; // LI=0, VN=3, Mode=3 (client)
            if udp.send_to(&ntp_req, ("pool.ntp.org", 123)).await.is_ok() {
                let mut ntp_resp = [0u8; 64];
                match udp
                    .recv_from_with_timeout(&mut ntp_resp, Duration::from_secs(5))
                    .await
                {
                    Ok((len, from)) => {
                        log::info!("UDP received {} bytes from {}", len, from);
                    }
                    Err(err) => log::warn!("UDP recv timed out/failed: {:?}", err),
                }
            }
            udp.close();
        }
        Err(err) => log::warn!("UDP bind failed: {:?}", err),
    }

    // 4. TCP listener (waits briefly for an incoming connection on port 8080)
    match net.tcp_listen(8080) {
        Ok(listener) => {
            log::info!(
                "Listening on TCP port {} for 5s (e.g. `nc <device-ip> 8080`)...",
                listener.port()
            );
            match listener
                .accept_with_timeout(&mut *rx_buf, &mut *tx_buf, Some(Duration::from_secs(5)))
                .await
            {
                Ok(mut client) => {
                    log::info!("Accepted client {:?}", client.remote_endpoint());
                    let _ = client.write_all(b"hello from esp-hal-air\r\n").await;
                    let _ = client.close().await;
                }
                Err(err) => log::info!("Listener accept finished without client: {:?}", err),
            }
        }
        Err(err) => log::warn!("tcp_listen failed: {:?}", err),
    }

    let _radio = wifi.stop().await.expect("wifi stop failed");
    log::info!(
        "Wi-Fi stopped cleanly; stale net.is_active()={}",
        net.is_active()
    );

    loop {
        Timer::after(Duration::from_secs(5)).await;
    }
}
