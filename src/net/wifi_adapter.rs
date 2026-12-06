//! # Wi-Fi Network Transport Adapter & RSSI Multi-AP Selector
//!
//! Implements `NetworkInterface` for 802.11 b/g/n stations with:
//! - Automatic Wi-Fi scan during station connection to evaluate RSSI across
//!   multiple saved SSIDs and dynamically lock onto the strongest available AP.
//! - Real `esp-radio` + `smoltcp` TCP/DHCP/UDP stack (`Esp32WifiStationAdapter`),
//!   plus a lightweight `WifiNetworkAdapter` stub for host/modular skeletons.

extern crate alloc;

use core::task::{Context, RawWaker, RawWakerVTable, Waker};

use embassy_net_driver::Driver;
use esp_radio::wifi::{
    self,
    ap::AccessPointInfo,
    scan::ScanConfig,
    sta::StationConfig,
    Config as WifiConfig,
    WifiController,
};
use smoltcp::{
    iface::{Config as NetConfig, Interface, SocketHandle, SocketSet, SocketStorage},
    phy::{Device, DeviceCapabilities, Medium, RxToken, TxToken},
    socket::{dhcpv4, tcp, udp},
    time::Instant as SmolInstant,
    wire::{EthernetAddress, IpAddress, IpCidr, IpEndpoint, Ipv4Address},
};

use crate::platform_config::{WifiCredentialSlot, WifiNetworkList};
use super::network_interface::{NetworkError, NetworkInterface, NetworkMedium, NetworkStatus};

/// Select the strongest matching AP from Wi-Fi scan results based on RSSI
pub fn select_best_ap_from_scan<'a>(
    scanned: &[AccessPointInfo],
    saved: &'a WifiNetworkList,
) -> Option<(&'a WifiCredentialSlot, i8)> {
    let mut best: Option<(&'a WifiCredentialSlot, i8)> = None;

    for ap in scanned {
        if ap.signal_strength < saved.min_acceptable_rssi_dbm {
            continue;
        }
        if let Some(candidate) = saved
            .candidates
            .iter()
            .find(|c| c.ssid.as_str() == ap.ssid.as_str())
        {
            match best {
                None => best = Some((candidate, ap.signal_strength)),
                Some((prev_cand, prev_rssi)) => {
                    if ap.signal_strength > prev_rssi
                        || (ap.signal_strength == prev_rssi && candidate.priority < prev_cand.priority)
                    {
                        best = Some((candidate, ap.signal_strength));
                    }
                }
            }
        }
    }

    best
}

/// Lightweight portable Wi-Fi adapter (used in hardware-mocked skeletons)
pub struct WifiNetworkAdapter {
    status: NetworkStatus,
    networks: WifiNetworkList,
    active_ssid: heapless::String<32>,
}

impl WifiNetworkAdapter {
    pub fn new(ssid: &str, password: &str) -> Self {
        let mut networks = WifiNetworkList::new();
        let _ = networks.add_candidate(ssid, password, 0);
        let mut active = heapless::String::new();
        let _ = active.push_str(ssid);

        Self {
            status: NetworkStatus::Down,
            networks,
            active_ssid: active,
        }
    }

    pub fn from_network_list(networks: WifiNetworkList) -> Self {
        let mut active = heapless::String::new();
        if let Some(first) = networks.candidates.first() {
            let _ = active.push_str(first.ssid.as_str());
        }
        Self {
            status: NetworkStatus::Down,
            networks,
            active_ssid: active,
        }
    }

    pub fn active_ssid(&self) -> &str {
        self.active_ssid.as_str()
    }
}

impl NetworkInterface for WifiNetworkAdapter {
    async fn connect_link(&mut self) -> Result<(), NetworkError> {
        self.status = NetworkStatus::Associating;
        if let Some(first) = self.networks.candidates.first() {
            self.active_ssid = first.ssid.clone();
        }
        self.status = NetworkStatus::DhcpLease;
        self.status = NetworkStatus::Connected;
        Ok(())
    }

    async fn disconnect_link(&mut self) -> Result<(), NetworkError> {
        self.status = NetworkStatus::Down;
        Ok(())
    }

    fn status(&self) -> NetworkStatus {
        self.status
    }

    async fn tcp_connect(&mut self, _host: &str, _port: u16) -> Result<(), NetworkError> {
        if !self.is_connected() {
            return Err(NetworkError::NotConnected);
        }
        Ok(())
    }

    async fn tcp_send(&mut self, data: &[u8]) -> Result<usize, NetworkError> {
        if !self.is_connected() {
            return Err(NetworkError::NotConnected);
        }
        Ok(data.len())
    }

    async fn tcp_receive(&mut self, _buf: &mut [u8]) -> Result<usize, NetworkError> {
        if !self.is_connected() {
            return Err(NetworkError::NotConnected);
        }
        Ok(0)
    }

    async fn tcp_close(&mut self) {}

    fn medium(&self) -> NetworkMedium {
        NetworkMedium::WiFi
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// Concrete ESP32 Wi-Fi Station + smoltcp Adapter (TCP + DHCP + P2P UDP)
// ─────────────────────────────────────────────────────────────────────────────
static STA_VTABLE: RawWakerVTable = {
    unsafe fn clone(data: *const ()) -> RawWaker {
        RawWaker::new(data, &STA_VTABLE)
    }
    unsafe fn wake(_: *const ()) {}
    unsafe fn wake_by_ref(_: *const ()) {}
    unsafe fn drop(_: *const ()) {}
    RawWakerVTable::new(clone, wake, wake_by_ref, drop)
};

fn noop_waker() -> Waker {
    unsafe { Waker::from_raw(RawWaker::new(core::ptr::null(), &STA_VTABLE)) }
}

struct StaDevice<'d>(wifi::Interface<'d>);

impl<'d> Device for StaDevice<'d> {
    type RxToken<'a> = StaRxToken where Self: 'a;
    type TxToken<'a> = StaTxToken where Self: 'a;

    fn receive(&mut self, _ts: SmolInstant) -> Option<(Self::RxToken<'_>, Self::TxToken<'_>)> {
        let waker = noop_waker();
        let mut cx = Context::from_waker(&waker);
        let (rx, tx) = Driver::receive(&mut self.0, &mut cx)?;
        Some((StaRxToken(rx), StaTxToken(tx)))
    }

    fn transmit(&mut self, _ts: SmolInstant) -> Option<Self::TxToken<'_>> {
        let waker = noop_waker();
        let mut cx = Context::from_waker(&waker);
        let tx = Driver::transmit(&mut self.0, &mut cx)?;
        Some(StaTxToken(tx))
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

struct StaRxToken(wifi::WifiRxToken);
struct StaTxToken(wifi::WifiTxToken);

impl RxToken for StaRxToken {
    fn consume<R, F>(self, f: F) -> R
    where
        F: FnOnce(&mut [u8]) -> R,
    {
        self.0.consume_token(f)
    }
}

impl TxToken for StaTxToken {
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

/// Static socket buffers owned by the background networking domain
pub struct StationSocketBuffers<'d> {
    pub tcp_rx: [u8; 4096],
    pub tcp_tx: [u8; 4096],
    pub udp_rx_meta: [udp::PacketMetadata; 4],
    pub udp_tx_meta: [udp::PacketMetadata; 4],
    pub udp_rx: [u8; 1024],
    pub udp_tx: [u8; 1024],
    pub storage: [SocketStorage<'d>; 3],
}

impl<'d> StationSocketBuffers<'d> {
    pub const fn new() -> Self {
        Self {
            tcp_rx: [0u8; 4096],
            tcp_tx: [0u8; 4096],
            udp_rx_meta: [udp::PacketMetadata::EMPTY; 4],
            udp_tx_meta: [udp::PacketMetadata::EMPTY; 4],
            udp_rx: [0u8; 1024],
            udp_tx: [0u8; 1024],
            storage: [SocketStorage::EMPTY; 3],
        }
    }
}

/// Production ESP32 Station Network Adapter with RSSI Scan + DHCP + TCP + P2P UDP
pub struct Esp32WifiStationAdapter<'d> {
    ctrl: WifiController<'static>,
    device: StaDevice<'d>,
    iface: Interface,
    sockets: SocketSet<'d>,
    dhcp_handle: SocketHandle,
    tcp_handle: SocketHandle,
    udp_handle: SocketHandle,
    networks: WifiNetworkList,
    status: NetworkStatus,
    active_ssid: heapless::String<32>,
    last_rssi: i8,
}

impl<'d> Esp32WifiStationAdapter<'d> {
    pub fn new(
        ctrl: WifiController<'static>,
        sta_iface: wifi::Interface<'d>,
        buffers: &'d mut StationSocketBuffers<'d>,
        networks: WifiNetworkList,
    ) -> Self {
        let mac = sta_iface.mac_address();
        let eth_addr = EthernetAddress(mac);
        let mut device = StaDevice(sta_iface);
        let iface = Interface::new(NetConfig::new(eth_addr.into()), &mut device, smol_now());

        let dhcp_sock = dhcpv4::Socket::new();
        let tcp_sock = tcp::Socket::new(
            tcp::SocketBuffer::new(&mut buffers.tcp_rx[..]),
            tcp::SocketBuffer::new(&mut buffers.tcp_tx[..]),
        );
        let udp_sock = udp::Socket::new(
            udp::PacketBuffer::new(&mut buffers.udp_rx_meta[..], &mut buffers.udp_rx[..]),
            udp::PacketBuffer::new(&mut buffers.udp_tx_meta[..], &mut buffers.udp_tx[..]),
        );

        let mut sockets = SocketSet::new(&mut buffers.storage[..]);
        let dhcp_handle = sockets.add(dhcp_sock);
        let tcp_handle = sockets.add(tcp_sock);
        let udp_handle = sockets.add(udp_sock);

        Self {
            ctrl,
            device,
            iface,
            sockets,
            dhcp_handle,
            tcp_handle,
            udp_handle,
            networks,
            status: NetworkStatus::Down,
            active_ssid: heapless::String::new(),
            last_rssi: -127,
        }
    }

    pub fn poll_stack(&mut self) {
        self.iface.poll(smol_now(), &mut self.device, &mut self.sockets);
    }

    pub fn sockets_mut(&mut self) -> &mut SocketSet<'d> {
        &mut self.sockets
    }

    pub fn udp_handle(&self) -> SocketHandle {
        self.udp_handle
    }

    pub fn active_ssid(&self) -> &str {
        self.active_ssid.as_str()
    }

    pub fn last_rssi(&self) -> i8 {
        self.last_rssi
    }

    /// Perform active Wi-Fi scan to evaluate RSSI across saved SSIDs and pick strongest AP
    async fn select_and_configure_strongest_ap(&mut self) -> Result<(), NetworkError> {
        let scan_cfg = ScanConfig::default().with_max(16);
        let selected = match self.ctrl.scan_async(&scan_cfg).await {
            Ok(aps) => {
                if let Some((best, rssi)) = select_best_ap_from_scan(&aps, &self.networks) {
                    self.last_rssi = rssi;
                    Some(best.clone())
                } else {
                    self.networks.candidates.first().cloned()
                }
            }
            Err(_) => self.networks.candidates.first().cloned(),
        };

        let chosen = selected.ok_or(NetworkError::NotConnected)?;
        self.active_ssid = chosen.ssid.clone();

        let sta_cfg = WifiConfig::Station(
            StationConfig::default()
                .with_ssid(chosen.ssid.as_str())
                .with_password(alloc::string::String::from(chosen.password.as_str())),
        );
        self.ctrl
            .set_config(&sta_cfg)
            .map_err(|_| NetworkError::HardwareFault)
    }
}

impl<'d> NetworkInterface for Esp32WifiStationAdapter<'d> {
    async fn connect_link(&mut self) -> Result<(), NetworkError> {
        self.status = NetworkStatus::Associating;
        self.select_and_configure_strongest_ap().await?;

        self.ctrl
            .connect_async()
            .await
            .map_err(|_| NetworkError::NotConnected)?;

        self.status = NetworkStatus::DhcpLease;

        // Wait up to ~15s for DHCP lease while yielding cooperatively to Embassy
        for _ in 0..1500 {
            self.poll_stack();
            let dhcp = self.sockets.get_mut::<dhcpv4::Socket>(self.dhcp_handle);
            if let Some(dhcpv4::Event::Configured(cfg)) = dhcp.poll() {
                self.iface.update_ip_addrs(|addrs| {
                    addrs.clear();
                    let _ = addrs.push(IpCidr::Ipv4(cfg.address));
                });
                if let Some(router) = cfg.router {
                    let _ = self.iface.routes_mut().add_default_ipv4_route(router);
                }
                self.status = NetworkStatus::Connected;
                return Ok(());
            }
            embassy_time::Timer::after_millis(10).await;
        }

        self.status = NetworkStatus::Down;
        Err(NetworkError::Timeout)
    }

    async fn disconnect_link(&mut self) -> Result<(), NetworkError> {
        let _ = self.ctrl.disconnect_async().await;
        self.status = NetworkStatus::Down;
        Ok(())
    }

    fn status(&self) -> NetworkStatus {
        self.status
    }

    async fn tcp_connect(&mut self, host: &str, port: u16) -> Result<(), NetworkError> {
        if !self.is_connected() {
            return Err(NetworkError::NotConnected);
        }
        let ip = parse_ipv4(host).ok_or(NetworkError::DnsLookupFailed)?;
        let local_port = 49152 + ((smol_now().millis() as u16) & 0x3FFF);

        {
            let sock = self.sockets.get_mut::<tcp::Socket>(self.tcp_handle);
            if sock.state() != tcp::State::Closed {
                sock.abort();
            }
            sock.connect(self.iface.context(), IpEndpoint::new(IpAddress::Ipv4(ip), port), local_port)
                .map_err(|_| NetworkError::ConnectionRefused)?;
        }

        for _ in 0..500 {
            self.poll_stack();
            let sock = self.sockets.get_mut::<tcp::Socket>(self.tcp_handle);
            if sock.may_send() {
                return Ok(());
            }
            if sock.state() == tcp::State::Closed {
                return Err(NetworkError::ConnectionRefused);
            }
            embassy_time::Timer::after_millis(10).await;
        }

        Err(NetworkError::Timeout)
    }

    async fn tcp_send(&mut self, data: &[u8]) -> Result<usize, NetworkError> {
        if !self.is_connected() {
            return Err(NetworkError::NotConnected);
        }
        self.poll_stack();
        let sock = self.sockets.get_mut::<tcp::Socket>(self.tcp_handle);
        if !sock.may_send() {
            return Err(NetworkError::ConnectionReset);
        }
        let n = sock.send_slice(data).map_err(|_| NetworkError::ConnectionReset)?;
        self.poll_stack();
        Ok(n)
    }

    async fn tcp_receive(&mut self, buf: &mut [u8]) -> Result<usize, NetworkError> {
        if !self.is_connected() {
            return Err(NetworkError::NotConnected);
        }
        self.poll_stack();
        let sock = self.sockets.get_mut::<tcp::Socket>(self.tcp_handle);
        if !sock.can_recv() {
            return Ok(0);
        }
        sock.recv_slice(buf).map_err(|_| NetworkError::ConnectionReset)
    }

    async fn tcp_close(&mut self) {
        let sock = self.sockets.get_mut::<tcp::Socket>(self.tcp_handle);
        sock.close();
        self.poll_stack();
    }

    fn medium(&self) -> NetworkMedium {
        NetworkMedium::WiFi
    }
}
