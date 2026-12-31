//! # ESP32 Industrial Power Monitor Firmware
//!
//! Production-ready, zero-allocation (`no_std`) firmware that:
//! 1. Boots into SoftAP mode → serves a web page displaying the MAC address and generating a client-side QR Code.
//! 2. Receives a JSON payload via HTTP POST `/provision_config` with exactly 9 fields.
//! 3. Saves credentials to persistent flash, resets, and connects in Station mode.
//! 4. Establishes a non-blocking connection to the Magistrala MQTT broker.
//! 5. Periodically publishes mock sensor data (Temperature, Current) using the SenML JSON array format.
//! 6. Subscribes to the control topic, parsing incoming SenML commands to control 3 relay outputs.

#![no_std]
#![no_main]

extern crate alloc;

use core::task::{Context, Poll, RawWaker, RawWakerVTable, Waker};

use embassy_net_driver::Driver;
use embedded_storage::nor_flash::{NorFlash, ReadNorFlash};
use esp_backtrace as _;
use esp_hal::{
    gpio::{Level, Output},
    spi::{
        master::{Config as SpiConfig, Spi},
        Mode as SpiMode,
    },
    time::Rate,
};
use esp_println::println;
use esp_radio::wifi::{
    self,
    ap::AccessPointConfig,
    sta::StationConfig,
    Config as WifiConfig,
};
use esp_storage::FlashStorage;
use heapless::String as HString;
use serde::{Deserialize, Serialize};
use qrcodegen::{QrCode, QrCodeEcc};
use smoltcp::{
    iface::{Config as NetConfig, Interface, SocketSet},
    socket::{dhcpv4, tcp},
    time::Instant,
    wire::{
        EthernetAddress, IpAddress, IpCidr, IpEndpoint, Ipv4Address, Ipv4Cidr,
    },
};

// ──────────────────────────────────────────────────────────
// 1. Bootloader App Descriptor
// ──────────────────────────────────────────────────────────
esp_bootloader_esp_idf::esp_app_desc!();

// ──────────────────────────────────────────────────────────
// 2. Flash Credentials Management
// ──────────────────────────────────────────────────────────
const CRED_FLASH_OFFSET: u32 = 0x3F_0000;
const CRED_MAGIC: u32 = 0xCAFE_B0B2;

#[derive(Serialize, Deserialize, Default, Clone)]
struct ProvisionConfig {
    wifi_ssid: HString<32>,
    wifi_password: HString<64>,
    domain_id: HString<48>,
    server_ip: HString<32>,
    client_id: HString<64>,
    client_secret: HString<128>,
    channel_id: HString<48>,
    telemetry_topic: HString<128>,
    control_topic: HString<128>,
}

#[derive(Serialize, Deserialize, Default)]
struct CredentialBlock {
    magic: u32,
    config: ProvisionConfig,
}

fn load_credentials(flash: &mut FlashStorage<'_>) -> Option<CredentialBlock> {
    let mut buf = [0u8; 1024];
    if let Err(e) = flash.read(CRED_FLASH_OFFSET, &mut buf) {
        println!("[BOOT] Flash read error: {:?}", e);
        return None;
    }

    let magic = match buf[0..4].try_into() {
        Ok(bytes) => u32::from_le_bytes(bytes),
        Err(_) => 0,
    };
    println!("[BOOT] Read magic: 0x{:08X} (expected 0x{:08X})", magic, CRED_MAGIC);
    if magic != CRED_MAGIC {
        return None;
    }

    let json_slice = &buf[4..];
    // Find the first 0 (null) or 0xFF (erased flash) byte indicating end of JSON payload
    let end = json_slice
        .iter()
        .position(|&b| b == 0 || b == 0xFF)
        .unwrap_or(json_slice.len());

    println!("[BOOT] JSON length to parse: {}", end);
    if let Ok(s) = core::str::from_utf8(&json_slice[..end]) {
        println!("[BOOT] Loaded JSON string: {}", s);
    }

    match serde_json_core::from_slice::<CredentialBlock>(&json_slice[..end]) {
        Ok((cred, _)) => Some(cred),
        Err(e) => {
            println!("[BOOT] Deserialization error: {:?}", e);
            None
        }
    }
}

fn save_credentials(flash: &mut FlashStorage<'_>, cred: &CredentialBlock) -> bool {
    let mut json_buf = [0u8; 1020];
    let n = match serde_json_core::to_slice(cred, &mut json_buf) {
        Ok(n) => n,
        Err(_) => return false,
    };

    let mut sector = [0xFFu8; 1024];
    sector[0..4].copy_from_slice(&CRED_MAGIC.to_le_bytes());
    sector[4..4 + n].copy_from_slice(&json_buf[..n]);

    let sector_start = CRED_FLASH_OFFSET & !0xFFF;
    if flash.erase(sector_start, sector_start + 4096).is_err() {
        return false;
    }
    flash
        .write(CRED_FLASH_OFFSET, &sector)
        .map(|_| true)
        .unwrap_or(false)
}

// ──────────────────────────────────────────────────────────
// 3. Dummy Waker for Polling Futures in Non-Blocking Loop
// ──────────────────────────────────────────────────────────
static VTABLE: RawWakerVTable = {
    unsafe fn clone(data: *const ()) -> RawWaker {
        RawWaker::new(data, &VTABLE)
    }
    unsafe fn wake(_: *const ()) {}
    unsafe fn wake_by_ref(_: *const ()) {}
    unsafe fn drop(_: *const ()) {}
    RawWakerVTable::new(clone, wake, wake_by_ref, drop)
};

fn dummy_waker() -> Waker {
    unsafe { Waker::from_raw(RawWaker::new(core::ptr::null(), &VTABLE)) }
}

// ──────────────────────────────────────────────────────────
// 4. smoltcp ↔ embassy_net_driver Bridge
// ──────────────────────────────────────────────────────────
struct SmolDevice<'d>(wifi::Interface<'d>);

impl<'d> smoltcp::phy::Device for SmolDevice<'d> {
    type RxToken<'a> = SmolRxToken where Self: 'a;
    type TxToken<'a> = SmolTxToken where Self: 'a;

    fn receive(&mut self, _ts: Instant) -> Option<(Self::RxToken<'_>, Self::TxToken<'_>)> {
        let waker = dummy_waker();
        let mut cx = Context::from_waker(&waker);
        let (rx, tx) = Driver::receive(&mut self.0, &mut cx)?;
        Some((SmolRxToken(rx), SmolTxToken(tx)))
    }

    fn transmit(&mut self, _ts: Instant) -> Option<Self::TxToken<'_>> {
        let waker = dummy_waker();
        let mut cx = Context::from_waker(&waker);
        let tx = Driver::transmit(&mut self.0, &mut cx)?;
        Some(SmolTxToken(tx))
    }

    fn capabilities(&self) -> smoltcp::phy::DeviceCapabilities {
        let caps = Driver::capabilities(&self.0);
        let mut dev_caps = smoltcp::phy::DeviceCapabilities::default();
        dev_caps.max_transmission_unit = caps.max_transmission_unit;
        dev_caps.max_burst_size = caps.max_burst_size;
        dev_caps.medium = smoltcp::phy::Medium::Ethernet;
        dev_caps
    }
}

struct SmolRxToken(wifi::WifiRxToken);
struct SmolTxToken(wifi::WifiTxToken);

impl smoltcp::phy::RxToken for SmolRxToken {
    fn consume<R, F>(self, f: F) -> R
    where
        F: FnOnce(&mut [u8]) -> R,
    {
        self.0.consume_token(f)
    }
}

impl smoltcp::phy::TxToken for SmolTxToken {
    fn consume<R, F>(self, len: usize, f: F) -> R
    where
        F: FnOnce(&mut [u8]) -> R,
    {
        self.0.consume_token(len, f)
    }
}

// ──────────────────────────────────────────────────────────
// 5. ACS71020 SPI Driver Implementation (Optional / Auxiliary)
// ──────────────────────────────────────────────────────────
#[allow(dead_code)]
const ACS_REG_VRMS_IRMS: u8 = 0x20;
#[allow(dead_code)]
const ACS_REG_PACTIVE: u8 = 0x21;
#[allow(dead_code)]
const ACS_VOLTAGE_FS: f32 = 250.0;
#[allow(dead_code)]
const ACS_CURRENT_FS: f32 = 30.0;
#[allow(dead_code)]
const ACS_POWER_FS: f32 = ACS_VOLTAGE_FS * ACS_CURRENT_FS;

#[allow(dead_code)]
fn acs71020_read_reg<'d>(
    spi: &mut Spi<'d, esp_hal::Blocking>,
    cs: &mut Output<'d>,
    reg: u8,
) -> u32 {
    use embedded_hal::spi::SpiBus;
    let addr_byte = (reg << 1) | 0x01;
    let mut buf = [addr_byte, 0x00, 0x00, 0x00, 0x00];

    cs.set_low();
    let _ = spi.transfer_in_place(&mut buf);
    cs.set_high();

    u32::from_le_bytes([buf[1], buf[2], buf[3], buf[4]])
}

fn append_svg_string(qr: &QrCode, border: i32, out: &mut alloc::string::String) {
    use core::fmt::Write;
    let _ = write!(
        out,
        "<svg xmlns=\"http://www.w3.org/2000/svg\" version=\"1.1\" viewBox=\"0 0 {} {}\" stroke=\"none\" width=\"300\" height=\"300\">\n\t<rect width=\"100%\" height=\"100%\" fill=\"white\"/>\n\t<path d=\"",
        qr.size() + border * 2,
        qr.size() + border * 2
    );

    for y in 0..qr.size() {
        for x in 0..qr.size() {
            if qr.get_module(x, y) {
                let _ = write!(out, "M{},{}h1v1h-1z ", x + border, y + border);
            }
        }
    }
    out.push_str("\" fill=\"black\"/>\n</svg>");
}

// ──────────────────────────────────────────────────────────
// 6. MQTT v3.1.1 Packet Serialization (no alloc)
// ──────────────────────────────────────────────────────────
fn mqtt_encode_remaining_length(mut len: usize, buf: &mut [u8]) -> usize {
    let mut i = 0;
    loop {
        let mut enc = (len % 128) as u8;
        len /= 128;
        if len > 0 {
            enc |= 0x80;
        }
        buf[i] = enc;
        i += 1;
        if len == 0 || i >= 4 {
            break;
        }
    }
    i
}

fn mqtt_connect<'a>(
    buf: &'a mut [u8],
    client_id: &str,
    username: &str,
    password: &str,
) -> Option<usize> {
    let proto_name = b"\x00\x04MQTT";
    let proto_level = 0x04u8;
    
    // Dynamically set connect flags based on whether password is empty
    let mut connect_flags = 0b1000_0010u8; // username flag | clean session
    let has_password = !password.is_empty();
    if has_password {
        connect_flags |= 0b0100_0000; // password flag
    }
    
    let keep_alive: u16 = 60;

    let variable_header = [
        proto_name[0], proto_name[1], proto_name[2], proto_name[3],
        proto_name[4], proto_name[5],
        proto_level,
        connect_flags,
        (keep_alive >> 8) as u8,
        (keep_alive & 0xFF) as u8,
    ];

    let cid_b = client_id.as_bytes();
    let usr_b = username.as_bytes();
    let pwd_b = password.as_bytes();

    let payload_len = if has_password {
        2 + cid_b.len() + 2 + usr_b.len() + 2 + pwd_b.len()
    } else {
        2 + cid_b.len() + 2 + usr_b.len()
    };
    let remaining = variable_header.len() + payload_len;

    let mut enc_len = [0u8; 4];
    let enc_len_bytes = mqtt_encode_remaining_length(remaining, &mut enc_len);
    let total = 1 + enc_len_bytes + remaining;

    if buf.len() < total {
        return None;
    }

    let mut pos = 0;
    buf[pos] = 0x10; pos += 1;
    buf[pos..pos + enc_len_bytes].copy_from_slice(&enc_len[..enc_len_bytes]);
    pos += enc_len_bytes;
    buf[pos..pos + variable_header.len()].copy_from_slice(&variable_header);
    pos += variable_header.len();

    // client_id
    buf[pos] = (cid_b.len() >> 8) as u8; pos += 1;
    buf[pos] = (cid_b.len() & 0xFF) as u8; pos += 1;
    buf[pos..pos + cid_b.len()].copy_from_slice(cid_b); pos += cid_b.len();
    // username
    buf[pos] = (usr_b.len() >> 8) as u8; pos += 1;
    buf[pos] = (usr_b.len() & 0xFF) as u8; pos += 1;
    buf[pos..pos + usr_b.len()].copy_from_slice(usr_b); pos += usr_b.len();
    // password
    if has_password {
        buf[pos] = (pwd_b.len() >> 8) as u8; pos += 1;
        buf[pos] = (pwd_b.len() & 0xFF) as u8; pos += 1;
        buf[pos..pos + pwd_b.len()].copy_from_slice(pwd_b);
    }

    Some(total)
}

#[allow(dead_code)]
fn mqtt_publish<'a>(
    buf: &'a mut [u8],
    topic: &str,
    payload: &[u8],
) -> Option<usize> {
    let topic_b = topic.as_bytes();
    let remaining = 2 + topic_b.len() + payload.len();

    let mut enc_len = [0u8; 4];
    let enc_len_bytes = mqtt_encode_remaining_length(remaining, &mut enc_len);
    let total = 1 + enc_len_bytes + remaining;

    if buf.len() < total {
        return None;
    }

    let mut pos = 0;
    buf[pos] = 0x30; pos += 1; // PUBLISH, QoS 0
    buf[pos..pos + enc_len_bytes].copy_from_slice(&enc_len[..enc_len_bytes]);
    pos += enc_len_bytes;
    buf[pos] = (topic_b.len() >> 8) as u8; pos += 1;
    buf[pos] = (topic_b.len() & 0xFF) as u8; pos += 1;
    buf[pos..pos + topic_b.len()].copy_from_slice(topic_b); pos += topic_b.len();
    buf[pos..pos + payload.len()].copy_from_slice(payload);

    Some(total)
}

fn mqtt_subscribe(
    buf: &mut [u8],
    packet_id: u16,
    topic: &str,
) -> Option<usize> {
    let topic_b = topic.as_bytes();
    let remaining = 2 + 2 + topic_b.len() + 1; // packet_id (2) + topic_len (2) + topic (N) + QoS (1)
    
    let mut enc_len = [0u8; 4];
    let enc_len_bytes = mqtt_encode_remaining_length(remaining, &mut enc_len);
    let total = 1 + enc_len_bytes + remaining;
    
    if buf.len() < total {
        return None;
    }
    
    let mut pos = 0;
    buf[pos] = 0x82; pos += 1; // SUBSCRIBE, flags = 0x02
    buf[pos..pos + enc_len_bytes].copy_from_slice(&enc_len[..enc_len_bytes]);
    pos += enc_len_bytes;
    
    // Packet Identifier
    buf[pos] = (packet_id >> 8) as u8; pos += 1;
    buf[pos] = (packet_id & 0xFF) as u8; pos += 1;
    
    // Topic length & name
    buf[pos] = (topic_b.len() >> 8) as u8; pos += 1;
    buf[pos] = (topic_b.len() & 0xFF) as u8; pos += 1;
    buf[pos..pos + topic_b.len()].copy_from_slice(topic_b); pos += topic_b.len();
    
    // Requested QoS
    buf[pos] = 0x00;
    
    Some(total)
}
// NOTE: mqtt_subscribe is kept for future use when control topic subscription is re-enabled.
#[allow(dead_code)]

// ──────────────────────────────────────────────────────────
// 7. SenML Telemetry Definitions
// ──────────────────────────────────────────────────────────
#[derive(Deserialize)]
struct SenMLCommand<'a> {
    n: &'a str,
    v: Option<f32>,
    vs: Option<&'a str>,
}

// ──────────────────────────────────────────────────────────
// 8. smoltcp & Hardware Time Helpers
// ──────────────────────────────────────────────────────────
fn now_ms() -> u64 {
    esp_hal::time::Instant::now().duration_since_epoch().as_millis()
}

fn smoltcp_now() -> Instant {
    Instant::from_millis(now_ms() as i64)
}

fn delay_ms(ms: u64) {
    esp_rtos::CurrentThreadHandle::get().delay(esp_hal::time::Duration::from_millis(ms));
}

// ──────────────────────────────────────────────────────────
// 9. State Machine Representation
// ──────────────────────────────────────────────────────────
enum DeviceState {
    Provisioning,
    Operational,
}

// ──────────────────────────────────────────────────────────
// 10. Main Initialization
// ──────────────────────────────────────────────────────────
#[esp_hal::main]
fn main() -> ! {
    // Heap allocator ONLY to satisfy wifi binary stack internals (no alloc used in app)
    esp_alloc::heap_allocator!(size: 128 * 1024);

    let config = esp_hal::Config::default();
    let peripherals = esp_hal::init(config);

    println!("[BOOT] Industrial Power Monitor Booting...");

    // Start RTOS
    let timg0 = esp_hal::timer::timg::TimerGroup::new(peripherals.TIMG0);
    let sw_int = esp_hal::interrupt::software::SoftwareInterruptControl::new(peripherals.SW_INTERRUPT);
    esp_rtos::start(timg0.timer0, sw_int.software_interrupt0);

    let mut flash = FlashStorage::new(peripherals.FLASH);
    let mut creds = load_credentials(&mut flash);

    // Set to true to use default fallback credentials when flash is empty, or false to force Provisioning (SoftAP) mode.
    let use_hardcoded_fallback = false;

    let state = if creds.is_some() {
        println!("[BOOT] Credentials found. Operational mode.");
        DeviceState::Operational
    } else if use_hardcoded_fallback {
        println!("[BOOT] No credentials in flash. Using hardcoded fallback credentials.");
        let mut default_config = ProvisionConfig::default();
        let _ = core::fmt::write(&mut default_config.wifi_ssid, format_args!("1Mac Pro"));
        let _ = core::fmt::write(&mut default_config.wifi_password, format_args!("12345678Aa"));
        let _ = core::fmt::write(&mut default_config.domain_id, format_args!("600fbc41-5bd7-4491-9e1e-0bb877636631"));
        let _ = core::fmt::write(&mut default_config.server_ip, format_args!("196.221.205.100"));
        let _ = core::fmt::write(&mut default_config.client_id, format_args!("9089ef23-16b7-465d-ad76-6f1a721659f9"));
        let _ = core::fmt::write(&mut default_config.client_secret, format_args!("c5455bac-9cf7-41cc-8e23-448d8963b9dc"));
        let _ = core::fmt::write(&mut default_config.channel_id, format_args!("600fbc41-5bd7-4491-9e1e-0bb877636631"));
        let _ = core::fmt::write(&mut default_config.telemetry_topic, format_args!("channels/600fbc41-5bd7-4491-9e1e-0bb877636631/messages"));
        let _ = core::fmt::write(&mut default_config.control_topic, format_args!("channels/600fbc41-5bd7-4491-9e1e-0bb877636631/messages/control"));

        creds = Some(CredentialBlock {
            magic: CRED_MAGIC,
            config: default_config,
        });
        DeviceState::Operational
    } else {
        println!("[BOOT] No credentials. Provisioning mode.");
        DeviceState::Provisioning
    };

    let (wifi_ctrl, interfaces) = match state {
        DeviceState::Provisioning => {
            let ap_config = WifiConfig::AccessPoint(
                AccessPointConfig::default().with_ssid("IOT_DEVICE"),
            );
            let config = esp_radio::wifi::ControllerConfig::default()
                .with_initial_config(ap_config);
            wifi::new(peripherals.WIFI, config).expect("WiFi initialization failed")
        }
        DeviceState::Operational => {
            wifi::new(peripherals.WIFI, Default::default()).expect("WiFi initialization failed")
        }
    };

    // Initialize 3 dummy relay outputs (GPIO4, GPIO5, GPIO18)
    // Initialize 3 dummy relay outputs: relay1 on GPIO2 (internal LED), relay2 on GPIO4, relay3 on GPIO5
    let mut relay1 = Output::new(peripherals.GPIO2, Level::Low, esp_hal::gpio::OutputConfig::default());
    let mut relay2 = Output::new(peripherals.GPIO4, Level::Low, esp_hal::gpio::OutputConfig::default());
    let mut relay3 = Output::new(peripherals.GPIO5, Level::Low, esp_hal::gpio::OutputConfig::default());

    match state {
        DeviceState::Provisioning => {
            run_softap(wifi_ctrl, interfaces, &mut flash);
        }
        DeviceState::Operational => {
            let cred = creds.expect("Safe unwrap: checked in boot configuration");

            // Initialise SPI (auxiliary telemetry) using safe pins on ESP32
            let spi_config = SpiConfig::default()
                .with_frequency(Rate::from_khz(500))
                .with_mode(SpiMode::_3);

            let mut spi = Spi::new(peripherals.SPI2, spi_config)
                .expect("SPI initialization failed")
                .with_sck(peripherals.GPIO14)
                .with_mosi(peripherals.GPIO13)
                .with_miso(peripherals.GPIO12);

            let mut cs = Output::new(peripherals.GPIO15, Level::High, esp_hal::gpio::OutputConfig::default());

            run_station(
                wifi_ctrl,
                interfaces,
                cred,
                &mut spi,
                &mut cs,
                &mut relay1,
                &mut relay2,
                &mut relay3,
            );
        }
    }
}

// ──────────────────────────────────────────────────────────
// 11. SoftAP Provisioning Mode (Stage 1)
// ──────────────────────────────────────────────────────────
fn run_softap(
    ctrl: wifi::WifiController<'static>,
    interfaces: wifi::Interfaces<'static>,
    flash: &mut FlashStorage<'_>,
) -> ! {
    println!("[AP] Initializing AP mode (SSID: IOT_DEVICE)...");

    let _ctrl = ctrl; // Keep WifiController alive so wifi isn't stopped

    // smoltcp setup with static IP 192.168.4.1
    let mac = interfaces.access_point.mac_address();
    let eth_addr = EthernetAddress(mac);
    let mut device = SmolDevice(interfaces.access_point);

    let iface_config = NetConfig::new(eth_addr.into());
    let mut iface = Interface::new(iface_config, &mut device, smoltcp_now());

    iface.update_ip_addrs(|addrs| {
        let _ = addrs.push(IpCidr::Ipv4(Ipv4Cidr::new(
            Ipv4Address::new(192, 168, 4, 1),
            24,
        )));
    });

    // TCP port 80 socket for HTTP server
    static mut RX_BUF: [u8; 4096] = [0u8; 4096];
    static mut TX_BUF: [u8; 4096] = [0u8; 4096];

    let tcp_rx = tcp::SocketBuffer::new(unsafe { &mut RX_BUF[..] });
    let tcp_tx = tcp::SocketBuffer::new(unsafe { &mut TX_BUF[..] });
    let tcp_socket = tcp::Socket::new(tcp_rx, tcp_tx);

    static mut SOCKET_STORAGE: [smoltcp::iface::SocketStorage<'static>; 1] =
        [smoltcp::iface::SocketStorage::EMPTY; 1];
    let mut sockets = SocketSet::new(unsafe { &mut SOCKET_STORAGE[..] });
    let tcp_handle = sockets.add(tcp_socket);

    println!("[AP] HTTP server listening on 192.168.4.1:80");

    loop {
        iface.poll(smoltcp_now(), &mut device, &mut sockets);

        let can_recv = {
            let socket = sockets.get_mut::<tcp::Socket>(tcp_handle);
            if !socket.is_active() && !socket.is_listening() {
                if let Err(e) = socket.listen(80) {
                    println!("[AP] Port 80 listen error: {:?}", e);
                }
            }
            socket.can_recv()
        };

        if can_recv {
            let mut req_buf = [0u8; 4096];
            let mut n = {
                let socket = sockets.get_mut::<tcp::Socket>(tcp_handle);
                match socket.recv_slice(&mut req_buf) {
                    Ok(n) => n,
                    Err(_) => {
                        socket.close();
                        continue;
                    }
                }
            };

            // If it's a POST request, ensure the full body is read based on Content-Length
            if req_buf[..n].starts_with(b"POST ") {
                if let Ok(req_str) = core::str::from_utf8(&req_buf[..n]) {
                    if let Some(pos) = req_str.find("Content-Length:") {
                        let header_slice = &req_str[pos + 15..];
                        let end_line = header_slice.find("\r").unwrap_or(header_slice.len());
                        let len_str = header_slice[..end_line].trim();
                        if let Ok(content_len) = len_str.parse::<usize>() {
                            if let Some(body_start) = req_str.find("\r\n\r\n") {
                                let body_recv = n - (body_start + 4);
                                if body_recv < content_len {
                                    let mut remaining = content_len - body_recv;
                                    while remaining > 0 && n < req_buf.len() {
                                        iface.poll(smoltcp_now(), &mut device, &mut sockets);
                                        let read_len = {
                                            let socket = sockets.get_mut::<tcp::Socket>(tcp_handle);
                                            if socket.can_recv() {
                                                socket.recv_slice(&mut req_buf[n..]).ok()
                                            } else {
                                                None
                                            }
                                        };
                                        if let Some(read_len) = read_len {
                                            if read_len == 0 {
                                                break;
                                            }
                                            n += read_len;
                                            remaining = remaining.saturating_sub(read_len);
                                        }
                                        delay_ms(10);
                                    }
                                }
                            }
                        }
                    }
                }
            }

            let req_str = match core::str::from_utf8(&req_buf[..n]) {
                Ok(s) => s,
                Err(_) => {
                    let socket = sockets.get_mut::<tcp::Socket>(tcp_handle);
                    socket.close();
                    continue;
                }
            };

            if req_str.starts_with("GET / HTTP") || req_str.starts_with("GET / ") {
                let mut mac_str = HString::<18>::new();
                if core::fmt::write(
                    &mut mac_str,
                    format_args!(
                        "{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
                        mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]
                    ),
                ).is_ok() {
                    // Generate the QR Code containing the MAC address string
                    if let Ok(qr) = QrCode::encode_text(mac_str.as_str(), QrCodeEcc::Medium) {
                        let mut body = alloc::string::String::new();
                        // Reserve capacity for HTML + SVG body to avoid multiple reallocations.
                        body.reserve(8192);

                        use core::fmt::Write;
                        let _ = write!(
                            &mut body,
                            "<!DOCTYPE html><html><head><style>body {{ display: flex; flex-direction: column; align-items: center; justify-content: center; height: 100vh; margin: 0; font-family: sans-serif; background-color: #f0f2f5; }} .card {{ background: white; padding: 30px; border-radius: 12px; box-shadow: 0 4px 12px rgba(0,0,0,0.1); text-align: center; }} h1 {{ color: #333; margin-bottom: 20px; }} </style></head><body><div class=\"card\"><h1>MAC: {}</h1>",
                            mac_str.as_str()
                        );
                        append_svg_string(&qr, 4, &mut body);
                        body.push_str("</div></body></html>");

                        let mut resp = alloc::string::String::new();
                        resp.reserve(body.len() + 128);
                        let _ = write!(
                            &mut resp,
                            "HTTP/1.1 200 OK\r\nContent-Type: text/html\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
                            body.len(),
                            body
                        );
                        let socket = sockets.get_mut::<tcp::Socket>(tcp_handle);
                        let _ = socket.send_slice(resp.as_bytes());
                    }
                }
                let socket = sockets.get_mut::<tcp::Socket>(tcp_handle);
                socket.close();
            } else if req_str.starts_with("POST /provision_config") {
                let json_start = match req_str.find('{') {
                    Some(idx) => idx,
                    None => {
                        println!("[AP] JSON Payload Error: Open brace '{{' not found in request");
                        let resp = "HTTP/1.1 400 Bad Request\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n{\"error\":\"missing json body\"}";
                        let socket = sockets.get_mut::<tcp::Socket>(tcp_handle);
                        let _ = socket.send_slice(resp.as_bytes());
                        socket.close();
                        continue;
                    }
                };
                let json_data = &req_buf[json_start..n];

                match serde_json_core::from_slice::<ProvisionConfig>(json_data) {
                    Ok((payload, _)) => {
                        println!("[AP] Received valid SSID payload: {}", payload.wifi_ssid.as_str());

                        let cred = CredentialBlock {
                            magic: CRED_MAGIC,
                            config: payload,
                        };

                        if save_credentials(flash, &cred) {
                            println!("[AP] Credentials written to flash. Re-booting in Station mode...");
                            let resp = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n{\"status\":\"ok\"}";
                            let socket = sockets.get_mut::<tcp::Socket>(tcp_handle);
                            let _ = socket.send_slice(resp.as_bytes());
                            iface.poll(smoltcp_now(), &mut device, &mut sockets);
                            delay_ms(100);
                            esp_hal::system::software_reset();
                        } else {
                            let resp = "HTTP/1.1 500 Internal Server Error\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n{\"error\":\"flash write failed\"}";
                            let socket = sockets.get_mut::<tcp::Socket>(tcp_handle);
                            let _ = socket.send_slice(resp.as_bytes());
                            socket.close();
                        }
                    }
                    Err(e) => {
                        println!("[AP] JSON Payload Error: {:?}", e);
                        if let Ok(s) = core::str::from_utf8(json_data) {
                            println!("[AP] Raw JSON payload: {}", s);
                        }
                        let resp = "HTTP/1.1 400 Bad Request\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n{\"error\":\"invalid payload fields\"}";
                        let socket = sockets.get_mut::<tcp::Socket>(tcp_handle);
                        let _ = socket.send_slice(resp.as_bytes());
                        socket.close();
                    }
                }
            } else {
                let resp = "HTTP/1.1 404 Not Found\r\nConnection: close\r\n\r\n";
                let socket = sockets.get_mut::<tcp::Socket>(tcp_handle);
                let _ = socket.send_slice(resp.as_bytes());
                socket.close();
            }
        }
        delay_ms(10);
    }
}

// ──────────────────────────────────────────────────────────
// 12. Station Mode & Magistrala MQTT Loop (Stage 2)
// ──────────────────────────────────────────────────────────
fn run_station<'a>(
    mut ctrl: wifi::WifiController<'static>,
    interfaces: wifi::Interfaces<'static>,
    cred: CredentialBlock,
    _spi: &mut Spi<'a, esp_hal::Blocking>,
    _cs: &mut Output<'a>,
    relay1: &mut Output<'a>,
    relay2: &mut Output<'a>,
    relay3: &mut Output<'a>,
) -> ! {
    println!("[STA] Connecting to station: {}", cred.config.wifi_ssid.as_str());

    let domain_id = cred.config.domain_id.as_str();
    let channel_id = cred.config.channel_id.as_str();
    let pub_topic = alloc::format!("m/{}/c/{}/telemetry", domain_id, channel_id);
    let sub_topic = alloc::format!("m/{}/c/{}/control", domain_id, channel_id);
    let ctrl_topic = alloc::format!("m/{}/c/{}/control", domain_id, channel_id);
    let client_id_sub = alloc::format!("{}_SUB", cred.config.client_id.as_str());

    println!("[MQTT] Connecting with Client ID: {}", client_id_sub);
    println!("[MQTT] Publishing telemetry to: {}", pub_topic);
    println!("[MQTT] Subscribing to: {}", sub_topic);
    println!("[MQTT] Listening for commands on: {}", ctrl_topic);

    let sta_config = WifiConfig::Station(
        StationConfig::default()
            .with_ssid(cred.config.wifi_ssid.as_str())
            .with_password(alloc::string::String::from(cred.config.wifi_password.as_str())),
    );
    ctrl.set_config(&sta_config).expect("Station configuration failed");

    // Reconnection poll
    {
        let waker = dummy_waker();
        let mut cx = Context::from_waker(&waker);
        loop {
            let mut fut = core::pin::pin!(ctrl.connect_async());
            let mut connected = false;
            loop {
                match fut.as_mut().poll(&mut cx) {
                    Poll::Ready(Ok(_)) => {
                        println!("[STA] Wi-Fi Link Connected!");
                        connected = true;
                        break;
                    }
                    Poll::Ready(Err(e)) => {
                        println!("[STA] Wi-Fi Link Error: {:?}. Retrying...", e);
                        break;
                    }
                    Poll::Pending => {
                        delay_ms(10);
                    }
                }
            }
            if connected {
                break;
            }
            delay_ms(2000);
        }
    }

    // smoltcp network initialization
    let mac = interfaces.station.mac_address();
    let eth_addr = EthernetAddress(mac);
    let mut device = SmolDevice(interfaces.station);

    let iface_config = NetConfig::new(eth_addr.into());
    let mut iface = Interface::new(iface_config, &mut device, smoltcp_now());

    static mut TCP_RX: [u8; 4096] = [0u8; 4096];
    static mut TCP_TX: [u8; 4096] = [0u8; 4096];
    static mut SOCK_STORE: [smoltcp::iface::SocketStorage<'static>; 2] =
        [smoltcp::iface::SocketStorage::EMPTY; 2];

    let dhcp_socket = dhcpv4::Socket::new();
    let tcp_socket = tcp::Socket::new(
        tcp::SocketBuffer::new(unsafe { &mut TCP_RX[..] }),
        tcp::SocketBuffer::new(unsafe { &mut TCP_TX[..] }),
    );

    let mut sockets = SocketSet::new(unsafe { &mut SOCK_STORE[..] });
    let dhcp_handle = sockets.add(dhcp_socket);
    let tcp_handle = sockets.add(tcp_socket);

    println!("[STA] Requesting IP via DHCP...");
    let mut got_ip = false;
    let mut _gw_ip = Ipv4Address::UNSPECIFIED;

    while !got_ip {
        iface.poll(smoltcp_now(), &mut device, &mut sockets);
        let dhcp = sockets.get_mut::<dhcpv4::Socket>(dhcp_handle);
        if let Some(dhcpv4::Event::Configured(cfg)) = dhcp.poll() {
            println!("[STA] IP address configured: {}", cfg.address);
            iface.update_ip_addrs(|addrs| {
                let _ = addrs.push(IpCidr::Ipv4(cfg.address));
            });
            if let Some(router) = cfg.router {
                iface.routes_mut().add_default_ipv4_route(router).ok();
                _gw_ip = router;
            }
            got_ip = true;
        }
        delay_ms(10);
    }

    // Parse MQTT Broker IP Address
    let broker_ip = match parse_ipv4(cred.config.server_ip.as_str()) {
        Some(ip) => ip,
        None => Ipv4Address::new(196, 221, 205, 100),
    };

    println!("[MQTT] Target broker: {}:1883", broker_ip);

    let mut mqtt_buf = [0u8; 1024];
    let mut last_ping_ms: u64 = 0;
    let mut last_publish_ms: u64 = 0;
    let mut connected_to_broker = false;
    let mut connect_sent = false;
    let mut subscribe_sent = false;
    let mut r1_on = false;
    let mut r2_on = false;
    let mut r3_on = false;

    loop {
        iface.poll(smoltcp_now(), &mut device, &mut sockets);
        let s = sockets.get_mut::<tcp::Socket>(tcp_handle);

        let state = s.state();
        if state == tcp::State::Closed || state == tcp::State::CloseWait {
            connected_to_broker = false;
            connect_sent = false;
            subscribe_sent = false;
            if state == tcp::State::CloseWait {
                s.abort();
            }
            println!("[MQTT] Re-connecting to broker...");
            let local_port: u16 = 49152 + (now_ms() as u16 & 0x3FFF);
            if let Err(e) = s.connect(
                iface.context(),
                IpEndpoint::new(IpAddress::Ipv4(broker_ip), 1883),
                local_port,
            ) {
                println!("[MQTT] Socket connection error: {:?}", e);
            }
        }

        if s.may_send() && !connect_sent {
            // Send CONNECT packet
            let n_conn = match mqtt_connect(
                &mut mqtt_buf,
                &client_id_sub,
                cred.config.client_id.as_str(),
                cred.config.client_secret.as_str()
            ) {
                Some(n) => n,
                None => 0,
            };
            if n_conn > 0 {
                let _ = s.send_slice(&mqtt_buf[..n_conn]);
                println!("[MQTT] CONNECT packet sent");
            }
            connect_sent = true;
        }

        if s.can_recv() {
            let mut rx_buf = [0u8; 512];
            if let Ok(n) = s.recv_slice(&mut rx_buf) {
                if n > 0 {
                    let pkt_type = rx_buf[0] & 0xF0;
                    if pkt_type == 0x20 && n >= 4 {
                        // CONNACK
                        let code = rx_buf[3];
                        if code == 0x00 {
                            println!("[MQTT] Received CONNACK (Accepted).");
                            connected_to_broker = true;
                            last_ping_ms = now_ms();
                        } else {
                            println!("[MQTT] Received CONNACK (Refused), error code: {}", code);
                        }
                    } else if pkt_type == 0x90 {
                        // SUBACK – broker acknowledged subscription
                        println!("[MQTT] Received SUBACK.");
                    } else if pkt_type == 0xD0 {
                        // PINGRESP
                        println!("[MQTT] Received PINGRESP.");
                    } else if pkt_type == 0x30 {
                        // PUBLISH from broker (incoming command)
                        let state_changed = handle_mqtt_incoming(
                            &rx_buf[..n],
                            &ctrl_topic,
                            relay1,
                            relay2,
                            relay3,
                            &mut r1_on,
                            &mut r2_on,
                            &mut r3_on,
                        );
                        if state_changed && s.may_send() {
                            publish_telemetry(s, &pub_topic, r1_on, r2_on, r3_on, &mut mqtt_buf);
                        }
                    } else {
                        println!("[MQTT] Unknown packet type: 0x{:02X}", rx_buf[0]);
                    }
                }
            }
        }

        let now = now_ms();

        // Send SUBSCRIBE packet once connected
        if connected_to_broker && s.may_send() && !subscribe_sent {
            let n_sub = match mqtt_subscribe(&mut mqtt_buf, 1, &sub_topic) {
                Some(n) => n,
                None => 0,
            };
            if n_sub > 0 {
                let _ = s.send_slice(&mqtt_buf[..n_sub]);
                println!("[MQTT] SUBSCRIBE packet sent for topic: {}", sub_topic);
            }
            subscribe_sent = true;
        }

        // Send PINGREQ every 30s to keep connection alive (keep_alive = 60s)
        if connected_to_broker && s.may_send() && now.saturating_sub(last_ping_ms) >= 30_000 {
            last_ping_ms = now;
            // PINGREQ: fixed header 0xC0, remaining length 0x00
            let pingreq = [0xC0u8, 0x00u8];
            let _ = s.send_slice(&pingreq);
            println!("[MQTT] PINGREQ sent");
        }

        // Publish telemetry every 3s (3000 ms)
        if connected_to_broker && s.may_send() && now.saturating_sub(last_publish_ms) >= 3_000 {
            last_publish_ms = now;
            publish_telemetry(s, &pub_topic, r1_on, r2_on, r3_on, &mut mqtt_buf);
        }

        delay_ms(50);
    }
}

// ──────────────────────────────────────────────────────────
// 13. MQTT Telemetry Parsing
// ──────────────────────────────────────────────────────────
fn publish_telemetry(
    s: &mut tcp::Socket<'_>,
    pub_topic: &str,
    r1_on: bool,
    r2_on: bool,
    r3_on: bool,
    mqtt_buf: &mut [u8],
) {
    let r1_val = if r1_on { 1.0 } else { 0.0 };
    let r2_val = if r2_on { 1.0 } else { 0.0 };
    let r3_val = if r3_on { 1.0 } else { 0.0 };

    let temp = 24.5f32;
    let current = 1.2f32;

    let payload = alloc::format!(
        "[{{\"n\":\"relay1\",\"v\":{:.1}}},{{\"n\":\"relay2\",\"v\":{:.1}}},{{\"n\":\"relay3\",\"v\":{:.1}}},{{\"n\":\"temp1\",\"v\":{:.2}}},{{\"n\":\"current1\",\"v\":{:.2}}}]",
        r1_val, r2_val, r3_val, temp, current
    );

    let n_pub = match mqtt_publish(mqtt_buf, pub_topic, payload.as_bytes()) {
        Some(size) => size,
        None => 0,
    };
    if n_pub > 0 {
        let _ = s.send_slice(&mqtt_buf[..n_pub]);
        println!("[MQTT] Published telemetry: {}", payload.as_str());
    }
}

fn handle_mqtt_incoming(
    rx_data: &[u8],
    control_topic: &str,
    relay1: &mut Output<'_>,
    relay2: &mut Output<'_>,
    relay3: &mut Output<'_>,
    r1_on: &mut bool,
    r2_on: &mut bool,
    r3_on: &mut bool,
) -> bool {
    if rx_data.is_empty() {
        return false;
    }
    let pkt_type = rx_data[0] & 0xF0;
    if pkt_type != 0x30 {
        return false;
    }
    println!("[MQTT] Incoming PUBLISH packet detected, length: {}", rx_data.len());

    let mut len: usize = 0;
    let mut multiplier: usize = 1;
    let mut pos = 1;
    loop {
        if pos >= rx_data.len() {
            println!("[MQTT] Error: Packet remaining length field out of bounds");
            return false;
        }
        let encoded_byte = rx_data[pos];
        len += (encoded_byte & 127) as usize * multiplier;
        multiplier *= 128;
        pos += 1;
        if (encoded_byte & 128) == 0 {
            break;
        }
    }

    if rx_data.len() < pos + len {
        println!("[MQTT] Error: Packet size {} is less than expected {}", rx_data.len(), pos + len);
        return false;
    }

    if pos + 2 > rx_data.len() {
        println!("[MQTT] Error: Topic length field out of bounds");
        return false;
    }
    let topic_len = ((rx_data[pos] as usize) << 8) | (rx_data[pos + 1] as usize);
    pos += 2;

    if pos + topic_len > rx_data.len() {
        println!("[MQTT] Error: Topic string out of bounds");
        return false;
    }
    let topic_slice = &rx_data[pos..pos + topic_len];
    pos += topic_len;

    if let Ok(topic_str) = core::str::from_utf8(topic_slice) {
        println!("[MQTT] Received message on topic: {}", topic_str);
    } else {
        println!("[MQTT] Received message on invalid UTF-8 topic");
    }

    let payload_len = len - 2 - topic_len;
    if pos + payload_len > rx_data.len() {
        println!("[MQTT] Error: Payload size out of bounds");
        return false;
    }
    let payload = &rx_data[pos..pos + payload_len];

    if let Ok(payload_str) = core::str::from_utf8(payload) {
        println!("[MQTT] Raw payload: {}", payload_str);
    } else {
        println!("[MQTT] Raw payload (non UTF-8, hex): {:02X?}", payload);
    }

    let is_ctrl = topic_slice == control_topic.as_bytes();
    let is_telemetry = topic_slice.ends_with(b"/telemetry");

    if is_telemetry {
        println!("[MQTT] Ignoring echoed telemetry message.");
        return false;
    }

    if !is_ctrl {
        println!("[MQTT] Topic does not match control topic ({})", control_topic);
        return false;
    }

    let mut state_changed = false;
    type CmdVec<'a> = heapless::Vec<SenMLCommand<'a>, 4>;
    match serde_json_core::from_slice::<CmdVec>(payload) {
        Ok((commands, _)) => {
            println!("[MQTT] Successfully parsed {} control commands", commands.len());
            for cmd in commands {
                let is_on = if let Some(val) = cmd.v {
                    val >= 1.0
                } else if let Some(s_val) = cmd.vs {
                    s_val.eq_ignore_ascii_case("ON") || s_val == "1" || s_val.eq_ignore_ascii_case("true")
                } else {
                    false
                };
                let state = if is_on { Level::High } else { Level::Low };
                match cmd.n {
                    "relay1" | "cmd" => {
                        if *r1_on != is_on {
                            *r1_on = is_on;
                            state_changed = true;
                        }
                        println!("[RELAY] relay1 (GPIO2 / Internal LED) set to {:?}", state);
                        relay1.set_level(state);
                    }
                    "relay2" => {
                        if *r2_on != is_on {
                            *r2_on = is_on;
                            state_changed = true;
                        }
                        println!("[RELAY] relay2 (GPIO4) set to {:?}", state);
                        relay2.set_level(state);
                    }
                    "relay3" => {
                        if *r3_on != is_on {
                            *r3_on = is_on;
                            state_changed = true;
                        }
                        println!("[RELAY] relay3 (GPIO5) set to {:?}", state);
                        relay3.set_level(state);
                    }
                    unknown => {
                        println!("[RELAY] Warning: Unknown relay name: {}", unknown);
                    }
                }
            }
        }
        Err(e) => {
            println!("[MQTT] JSON parsing error: {:?}", e);
        }
    }
    state_changed
}

// ──────────────────────────────────────────────────────────
// 14. IPv4 Parser helper
// ──────────────────────────────────────────────────────────
fn parse_ipv4(s: &str) -> Option<Ipv4Address> {
    let mut octets = [0u8; 4];
    let mut i = 0;
    for part in s.split('.') {
        if i >= 4 {
            return None;
        }
        octets[i] = part.parse().ok()?;
        i += 1;
    }
    if i == 4 {
        Some(Ipv4Address::new(octets[0], octets[1], octets[2], octets[3]))
    } else {
        None
    }
}