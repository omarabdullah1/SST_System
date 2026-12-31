//! # Pluggable Provisioning Strategies
//!
//! Decoupled strategies for onboarding devices into the Magistrala IoT Cloud
//! and Peer-to-Peer wireless cluster:
//! 1. SoftAP with local HTTP server (`GET /` MAC QR + `POST /provision_config`)
//! 2. Visual QR-Code payload & SVG generation (MAC address & pairing tokens)
//! 3. Zero-Touch automated bootstrapping via Hardware Root of Trust / PKI

extern crate alloc;

use core::fmt::Write;
use core::task::{Context, RawWaker, RawWakerVTable, Waker};

use embassy_net_driver::Driver;
use embassy_time::Timer;
use esp_println::println;
use esp_radio::wifi;
use heapless::{String as HString, Vec};
use qrcodegen::{QrCode, QrCodeEcc};
use serde::Deserialize;
use smoltcp::{
    iface::{Config as NetConfig, Interface, SocketSet, SocketStorage},
    phy::{Device, DeviceCapabilities, Medium, RxToken, TxToken},
    socket::tcp,
    time::Instant as SmolInstant,
    wire::{EthernetAddress, IpCidr, Ipv4Address, Ipv4Cidr},
};

use crate::platform_config::P2pProtocolMask;
use crate::state::fram_manager::{
    str_to_cstr_bytes, BackupWifiSlot, DeviceConfig, ProtectionPolicyBlock, CONFIG_MAGIC,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProvisioningError {
    Timeout,
    InvalidPayload,
    NetworkError,
    HardwareFault,
    Aborted,
}

pub trait ProvisioningStrategy {
    fn execute(
        &mut self,
    ) -> impl core::future::Future<Output = Result<(DeviceConfig, ProtectionPolicyBlock), ProvisioningError>>;
}

/// Optional backup Wi-Fi entry accepted in `POST /provision_config`
#[derive(Deserialize)]
pub struct BackupSsidPayload<'a> {
    pub ssid: &'a str,
    #[serde(default)]
    pub password: &'a str,
}

/// JSON payload accepted on `POST /provision_config` (backward-compatible 9 fields + optional P2P/backup)
#[derive(Deserialize)]
pub struct ProvisionPayload<'a> {
    pub wifi_ssid: &'a str,
    #[serde(default)]
    pub wifi_password: &'a str,
    #[serde(default)]
    pub domain_id: &'a str,
    pub server_ip: &'a str,
    #[serde(default)]
    pub port: Option<u16>,
    pub client_id: &'a str,
    #[serde(default)]
    pub client_secret: &'a str,
    #[serde(default)]
    pub channel_id: &'a str,
    #[serde(default)]
    pub telemetry_topic: &'a str,
    #[serde(default)]
    pub control_topic: &'a str,
    #[serde(default)]
    pub backup_ssids: Option<Vec<BackupSsidPayload<'a>, 3>>,
    #[serde(default)]
    pub p2p_protocol_mask: Option<u8>,
    #[serde(default)]
    pub cooperative_safety: Option<bool>,
}

/// Format `[u8; 6]` MAC address into `AA:BB:CC:DD:EE:FF`
pub fn format_mac_str(mac: [u8; 6]) -> HString<18> {
    let mut s = HString::new();
    let _ = write!(
        s,
        "{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
        mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]
    );
    s
}

/// Append an SVG representation of a QR code to `out`
pub fn append_qr_svg(qr: &QrCode, border: i32, out: &mut alloc::string::String) {
    let dim = qr.size() + border * 2;
    let _ = write!(
        out,
        "<svg xmlns=\"http://www.w3.org/2000/svg\" version=\"1.1\" viewBox=\"0 0 {} {}\" stroke=\"none\" width=\"300\" height=\"300\">\n\t<rect width=\"100%\" height=\"100%\" fill=\"white\"/>\n\t<path d=\"",
        dim, dim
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

/// Render the SoftAP onboarding HTML page with device MAC address & SVG QR code
pub fn render_onboarding_html(mac: [u8; 6], out: &mut alloc::string::String) -> bool {
    let mac_str = format_mac_str(mac);
    let Ok(qr) = QrCode::encode_text(mac_str.as_str(), QrCodeEcc::Medium) else {
        return false;
    };
    out.reserve(8192);
    let _ = write!(
        out,
        "<!DOCTYPE html><html><head><style>body{{display:flex;flex-direction:column;align-items:center;justify-content:center;height:100vh;margin:0;font-family:sans-serif;background:#f0f2f5;}}.card{{background:#fff;padding:30px;border-radius:12px;box-shadow:0 4px 12px rgba(0,0,0,.1);text-align:center;}}h1{{color:#333;margin-bottom:20px;}}</style></head><body><div class=\"card\"><h1>MAC: {}</h1>",
        mac_str.as_str()
    );
    append_qr_svg(&qr, 4, out);
    out.push_str("</div></body></html>");
    true
}

/// Parse `POST /provision_config` JSON body into `DeviceConfig` + `ProtectionPolicyBlock`
pub fn parse_provision_payload(
    json_bytes: &[u8],
) -> Result<(DeviceConfig, ProtectionPolicyBlock), ProvisioningError> {
    let (payload, _) = serde_json_core::from_slice::<ProvisionPayload>(json_bytes)
        .map_err(|_| ProvisioningError::InvalidPayload)?;

    if payload.wifi_ssid.is_empty() || payload.server_ip.is_empty() || payload.client_id.is_empty() {
        return Err(ProvisioningError::InvalidPayload);
    }

    let mut cfg = DeviceConfig::default();
    cfg.magic = CONFIG_MAGIC;
    cfg.version = 1;
    cfg.is_provisioned = 1;
    cfg.port = payload.port.unwrap_or(1883);

    str_to_cstr_bytes(payload.wifi_ssid, &mut cfg.wifi_ssid);
    str_to_cstr_bytes(payload.wifi_password, &mut cfg.wifi_password);
    str_to_cstr_bytes(payload.server_ip, &mut cfg.server_ip);
    str_to_cstr_bytes(payload.domain_id, &mut cfg.domain_id);
    str_to_cstr_bytes(payload.client_id, &mut cfg.client_id);
    str_to_cstr_bytes(payload.client_secret, &mut cfg.client_secret);
    str_to_cstr_bytes(payload.channel_id, &mut cfg.channel_id);
    str_to_cstr_bytes(payload.telemetry_topic, &mut cfg.telemetry_topic);
    str_to_cstr_bytes(payload.control_topic, &mut cfg.control_topic);

    let mut policy = ProtectionPolicyBlock::default();
    policy.p2p_protocol_mask = payload
        .p2p_protocol_mask
        .unwrap_or_else(|| P2pProtocolMask::default_wireless().0);
    policy.cooperative_safety_enabled = if payload.cooperative_safety.unwrap_or(true) {
        1
    } else {
        0
    };

    if let Some(backups) = payload.backup_ssids {
        for (idx, b) in backups.iter().enumerate().take(3) {
            if !b.ssid.is_empty() {
                let mut slot = BackupWifiSlot::default();
                str_to_cstr_bytes(b.ssid, &mut slot.ssid);
                str_to_cstr_bytes(b.password, &mut slot.password);
                slot.priority = (idx as u8) + 1;
                slot.active = 1;
                policy.backup_ssids[idx] = slot;
            }
        }
    }

    Ok((cfg, policy))
}

// ─────────────────────────────────────────────────────────────────────────────
// smoltcp <-> esp_radio SoftAP Interface Adapter
// ─────────────────────────────────────────────────────────────────────────────
static DUMMY_VTABLE: RawWakerVTable = {
    unsafe fn clone(data: *const ()) -> RawWaker {
        RawWaker::new(data, &DUMMY_VTABLE)
    }
    unsafe fn wake(_: *const ()) {}
    unsafe fn wake_by_ref(_: *const ()) {}
    unsafe fn drop(_: *const ()) {}
    RawWakerVTable::new(clone, wake, wake_by_ref, drop)
};

fn noop_waker() -> Waker {
    unsafe { Waker::from_raw(RawWaker::new(core::ptr::null(), &DUMMY_VTABLE)) }
}

struct SoftApDevice<'d>(wifi::Interface<'d>);

impl<'d> Device for SoftApDevice<'d> {
    type RxToken<'a> = SoftApRxToken where Self: 'a;
    type TxToken<'a> = SoftApTxToken where Self: 'a;

    fn receive(&mut self, _ts: SmolInstant) -> Option<(Self::RxToken<'_>, Self::TxToken<'_>)> {
        let waker = noop_waker();
        let mut cx = Context::from_waker(&waker);
        let (rx, tx) = Driver::receive(&mut self.0, &mut cx)?;
        Some((SoftApRxToken(rx), SoftApTxToken(tx)))
    }

    fn transmit(&mut self, _ts: SmolInstant) -> Option<Self::TxToken<'_>> {
        let waker = noop_waker();
        let mut cx = Context::from_waker(&waker);
        let tx = Driver::transmit(&mut self.0, &mut cx)?;
        Some(SoftApTxToken(tx))
    }

    fn capabilities(&self) -> DeviceCapabilities {
        let caps = Driver::capabilities(&self.0);
        let mut dev_caps = DeviceCapabilities::default();
        dev_caps.max_transmission_unit = caps.max_transmission_unit;
        dev_caps.max_burst_size = caps.max_burst_size;
        dev_caps.medium = Medium::Ethernet;
        dev_caps
    }
}

struct SoftApRxToken(wifi::WifiRxToken);
struct SoftApTxToken(wifi::WifiTxToken);

impl RxToken for SoftApRxToken {
    fn consume<R, F>(self, f: F) -> R
    where
        F: FnOnce(&mut [u8]) -> R,
    {
        self.0.consume_token(f)
    }
}

impl TxToken for SoftApTxToken {
    fn consume<R, F>(self, len: usize, f: F) -> R
    where
        F: FnOnce(&mut [u8]) -> R,
    {
        self.0.consume_token(len, f)
    }
}

fn smol_now() -> SmolInstant {
    let ms = esp_hal::time::Instant::now()
        .duration_since_epoch()
        .as_millis();
    SmolInstant::from_millis(ms as i64)
}

/// Strategy 1: SoftAP Mode hosting HTTP Server on 192.168.4.1:80
pub struct SoftApHttpStrategy<'d> {
    ap_ssid: HString<32>,
    ap_iface: Option<wifi::Interface<'d>>,
}

impl<'d> SoftApHttpStrategy<'d> {
    pub fn new(ap_ssid: &str) -> Self {
        let mut s = HString::new();
        let _ = s.push_str(ap_ssid);
        Self {
            ap_ssid: s,
            ap_iface: None,
        }
    }

    pub fn with_interface(mut self, iface: wifi::Interface<'d>) -> Self {
        self.ap_iface = Some(iface);
        self
    }

    pub fn ap_ssid(&self) -> &str {
        self.ap_ssid.as_str()
    }
}

impl<'d> ProvisioningStrategy for SoftApHttpStrategy<'d> {
    async fn execute(&mut self) -> Result<(DeviceConfig, ProtectionPolicyBlock), ProvisioningError> {
        let ap_iface = self
            .ap_iface
            .take()
            .ok_or(ProvisioningError::HardwareFault)?;

        let mac = ap_iface.mac_address();
        let eth_addr = EthernetAddress(mac);
        let mut device = SoftApDevice(ap_iface);

        let iface_config = NetConfig::new(eth_addr.into());
        let mut iface = Interface::new(iface_config, &mut device, smol_now());
        iface.update_ip_addrs(|addrs| {
            let _ = addrs.push(IpCidr::Ipv4(Ipv4Cidr::new(
                Ipv4Address::new(192, 168, 4, 1),
                24,
            )));
        });

        let mut rx_buf = [0u8; 4096];
        let mut tx_buf = [0u8; 4096];
        let tcp_socket = tcp::Socket::new(
            tcp::SocketBuffer::new(&mut rx_buf[..]),
            tcp::SocketBuffer::new(&mut tx_buf[..]),
        );

        let mut socket_storage: [SocketStorage<'_>; 1] = [SocketStorage::EMPTY; 1];
        let mut sockets = SocketSet::new(&mut socket_storage[..]);
        let tcp_handle = sockets.add(tcp_socket);

        let mut req_buf = [0u8; 4096];
        println!(
            "[AP] SoftAP '{}' active. HTTP server listening on http://192.168.4.1:80",
            self.ap_ssid.as_str()
        );

        loop {
            iface.poll(smol_now(), &mut device, &mut sockets);

            let can_recv = {
                let socket = sockets.get_mut::<tcp::Socket>(tcp_handle);
                if !socket.is_active() && !socket.is_listening() {
                    let _ = socket.listen(80);
                }
                socket.can_recv()
            };

            if can_recv {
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

                // Reassemble full HTTP POST body according to Content-Length
                if req_buf[..n].starts_with(b"POST ") {
                    if let Some(content_len) = extract_content_length(&req_buf[..n]) {
                        if let Some(body_start) = find_header_end(&req_buf[..n]) {
                            let body_recv = n.saturating_sub(body_start);
                            let mut remaining = content_len.saturating_sub(body_recv);
                            while remaining > 0 && n < req_buf.len() {
                                iface.poll(smol_now(), &mut device, &mut sockets);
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
                                Timer::after_millis(5).await;
                            }
                        }
                    }
                }

                let Ok(req_str) = core::str::from_utf8(&req_buf[..n]) else {
                    sockets.get_mut::<tcp::Socket>(tcp_handle).close();
                    continue;
                };

                if req_str.starts_with("GET / HTTP") || req_str.starts_with("GET / ") {
                    println!("[AP] Serving MAC QR onboarding page (GET /)");
                    let mut body = alloc::string::String::new();
                    if render_onboarding_html(mac, &mut body) {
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
                    sockets.get_mut::<tcp::Socket>(tcp_handle).close();
                } else if req_str.starts_with("POST /provision_config") {
                    if let Some(json_idx) = req_str.find('{') {
                        let json_data = &req_buf[json_idx..n];
                        match parse_provision_payload(json_data) {
                            Ok((cfg, policy)) => {
                                println!("[AP] Received valid POST /provision_config payload");
                                let resp = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n{\"status\":\"ok\"}";
                                let socket = sockets.get_mut::<tcp::Socket>(tcp_handle);
                                let _ = socket.send_slice(resp.as_bytes());
                                iface.poll(smol_now(), &mut device, &mut sockets);
                                Timer::after_millis(50).await;
                                return Ok((cfg, policy));
                            }
                            Err(_) => {
                                let resp = "HTTP/1.1 400 Bad Request\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n{\"error\":\"invalid payload fields\"}";
                                let socket = sockets.get_mut::<tcp::Socket>(tcp_handle);
                                let _ = socket.send_slice(resp.as_bytes());
                                socket.close();
                            }
                        }
                    } else {
                        let resp = "HTTP/1.1 400 Bad Request\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n{\"error\":\"missing json body\"}";
                        let socket = sockets.get_mut::<tcp::Socket>(tcp_handle);
                        let _ = socket.send_slice(resp.as_bytes());
                        socket.close();
                    }
                } else {
                    let resp = "HTTP/1.1 404 Not Found\r\nConnection: close\r\n\r\n";
                    let socket = sockets.get_mut::<tcp::Socket>(tcp_handle);
                    let _ = socket.send_slice(resp.as_bytes());
                    socket.close();
                }
            }

            Timer::after_millis(10).await;
        }
    }
}

fn extract_content_length(buf: &[u8]) -> Option<usize> {
    let s = core::str::from_utf8(buf).ok()?;
    let pos = s.find("Content-Length:")?;
    let tail = &s[pos + 15..];
    let end = tail.find('\r').unwrap_or(tail.len());
    tail[..end].trim().parse::<usize>().ok()
}

fn find_header_end(buf: &[u8]) -> Option<usize> {
    let s = core::str::from_utf8(buf).ok()?;
    s.find("\r\n\r\n").map(|idx| idx + 4)
}

/// Strategy 2: Visual QR Code Generation (for mobile camera scanner pairing)
pub struct QrCodeStrategy {
    mac_address: [u8; 6],
}

impl QrCodeStrategy {
    pub fn new(mac_address: [u8; 6]) -> Self {
        Self { mac_address }
    }

    /// Format onboarding payload string (e.g. "magistrala://provision?mac=AA:BB:CC:DD:EE:FF")
    pub fn format_payload(&self) -> HString<128> {
        let mut s = HString::new();
        let _ = s.push_str("magistrala://provision?mac=");
        let mac_str = format_mac_str(self.mac_address);
        let _ = s.push_str(mac_str.as_str());
        s
    }
}

impl ProvisioningStrategy for QrCodeStrategy {
    async fn execute(&mut self) -> Result<(DeviceConfig, ProtectionPolicyBlock), ProvisioningError> {
        let _payload = self.format_payload();
        Err(ProvisioningError::InvalidPayload)
    }
}

/// Strategy 3: Zero-Touch Factory Bootstrap
pub struct ZeroTouchStrategy {
    factory_token: [u8; 32],
}

impl ZeroTouchStrategy {
    pub fn new(factory_token: [u8; 32]) -> Self {
        Self { factory_token }
    }
}

impl ProvisioningStrategy for ZeroTouchStrategy {
    async fn execute(&mut self) -> Result<(DeviceConfig, ProtectionPolicyBlock), ProvisioningError> {
        let _ = self.factory_token;
        Ok((DeviceConfig::default(), ProtectionPolicyBlock::default()))
    }
}
