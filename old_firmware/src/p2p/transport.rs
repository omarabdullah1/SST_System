//! # Pluggable Wireless Peer-to-Peer Transports (100% Wireless)
//!
//! Provides transport adapters implementing inter-board frame delivery across
//! multiple wireless protocols:
//! 1. ESP-NOW (`EspNowPeerTransport`) - low-latency direct P2P without router
//! 2. Wi-Fi LAN UDP (`WifiUdpPeerCodec` / `smoltcp` UDP port 55220)
//! 3. MQTT Peer Topic (`MqttPeerCodec`) - cross-subnet peer sync via broker
//! 4. Extensible hook for BLE GATT/Advertising (`BlePeerTransport`)

use esp_radio::esp_now::{
    EspNow, EspNowWifiInterface, PeerInfo, BROADCAST_ADDRESS,
};
use smoltcp::{
    iface::SocketSet,
    socket::udp,
    wire::{IpAddress, IpEndpoint, Ipv4Address},
};

use crate::platform_config::P2pProtocolMask;
use super::protocol::{NodeId, WirelessProtocolKind, FRAME_MAX_WIRE_LEN};

pub const P2P_UDP_PORT: u16 = 55220;

/// Hardware-agnostic wireless peer transport contract
pub trait WirelessPeerTransport {
    fn protocol_kind(&self) -> WirelessProtocolKind;
    fn send_bytes(&mut self, dst: NodeId, data: &[u8]) -> impl core::future::Future<Output = Result<(), ()>>;
    fn recv_bytes(&mut self, buf: &mut [u8]) -> impl core::future::Future<Output = Option<(NodeId, usize)>>;
}

/// Transport 1: ESP-NOW Direct Wireless P2P (works even when Wi-Fi AP/router is down)
pub struct EspNowPeerTransport<'d> {
    esp_now: EspNow<'d>,
}

impl<'d> EspNowPeerTransport<'d> {
    pub fn new(esp_now: EspNow<'d>) -> Self {
        if !esp_now.peer_exists(&BROADCAST_ADDRESS) {
            let _ = esp_now.add_peer(PeerInfo {
                interface: EspNowWifiInterface::Station,
                peer_address: BROADCAST_ADDRESS,
                lmk: None,
                channel: None,
                encrypt: false,
            });
        }
        Self { esp_now }
    }

    pub fn ensure_peer(&self, mac: [u8; 6]) {
        if mac != [0x00; 6] && !self.esp_now.peer_exists(&mac) {
            let _ = self.esp_now.add_peer(PeerInfo {
                interface: EspNowWifiInterface::Station,
                peer_address: mac,
                lmk: None,
                channel: None,
                encrypt: false,
            });
        }
    }

    /// Non-blocking poll for incoming ESP-NOW frame
    pub fn try_recv(&mut self, buf: &mut [u8]) -> Option<(NodeId, usize)> {
        let (src_addr, n) = {
            let rx = self.esp_now.receive()?;
            let data = rx.data();
            let n = data.len().min(buf.len());
            buf[..n].copy_from_slice(&data[..n]);
            (rx.info.src_address, n)
        };
        self.ensure_peer(src_addr);
        Some((NodeId::from_mac(src_addr), n))
    }

    /// Async receive future for Embassy `select`
    pub async fn recv_async(&mut self, buf: &mut [u8]) -> Option<(NodeId, usize)> {
        let (src_addr, n) = {
            let rx = self.esp_now.receive_async().await;
            let data = rx.data();
            let n = data.len().min(buf.len());
            buf[..n].copy_from_slice(&data[..n]);
            (rx.info.src_address, n)
        };
        self.ensure_peer(src_addr);
        Some((NodeId::from_mac(src_addr), n))
    }
}

impl<'d> WirelessPeerTransport for EspNowPeerTransport<'d> {
    fn protocol_kind(&self) -> WirelessProtocolKind {
        WirelessProtocolKind::EspNow
    }

    async fn send_bytes(&mut self, dst: NodeId, data: &[u8]) -> Result<(), ()> {
        let target = if dst.is_broadcast() {
            BROADCAST_ADDRESS
        } else {
            self.ensure_peer(dst.0);
            dst.0
        };
        self.esp_now
            .send_async(&target, data)
            .await
            .map_err(|_| ())
    }

    async fn recv_bytes(&mut self, buf: &mut [u8]) -> Option<(NodeId, usize)> {
        self.recv_async(buf).await
    }
}

/// Transport 2: Wi-Fi LAN UDP Broadcast/Peer Socket Helper (via smoltcp)
pub struct WifiUdpPeerTransport {
    udp_handle: smoltcp::iface::SocketHandle,
    port: u16,
}

impl WifiUdpPeerTransport {
    pub fn new(udp_handle: smoltcp::iface::SocketHandle, port: u16) -> Self {
        Self { udp_handle, port }
    }

    pub fn ensure_bound(&self, sockets: &mut SocketSet<'_>) {
        let sock = sockets.get_mut::<udp::Socket>(self.udp_handle);
        if !sock.is_open() {
            let _ = sock.bind(self.port);
        }
    }

    pub fn send_broadcast(&self, sockets: &mut SocketSet<'_>, data: &[u8]) -> Result<(), ()> {
        self.ensure_bound(sockets);
        let sock = sockets.get_mut::<udp::Socket>(self.udp_handle);
        let endpoint = IpEndpoint::new(
            IpAddress::Ipv4(Ipv4Address::new(255, 255, 255, 255)),
            self.port,
        );
        sock.send_slice(data, endpoint).map_err(|_| ())
    }

    pub fn try_recv(&self, sockets: &mut SocketSet<'_>, buf: &mut [u8]) -> Option<usize> {
        self.ensure_bound(sockets);
        let sock = sockets.get_mut::<udp::Socket>(self.udp_handle);
        if let Ok((n, _meta)) = sock.recv_slice(buf) {
            if n > 0 {
                return Some(n);
            }
        }
        None
    }
}

/// Transport 3: MQTT Peer Frame Hex Codec (for `m/{domain}/c/{channel}/peers`)
pub struct MqttPeerCodec;

impl MqttPeerCodec {
    /// Encode binary `NodeFrame` bytes into lowercase hex ASCII for MQTT payload
    pub fn encode_hex(frame_bytes: &[u8], out: &mut [u8]) -> Option<usize> {
        const HEX: &[u8; 16] = b"0123456789abcdef";
        let need = frame_bytes.len() * 2;
        if out.len() < need {
            return None;
        }
        for (i, &b) in frame_bytes.iter().enumerate() {
            out[i * 2] = HEX[(b >> 4) as usize];
            out[i * 2 + 1] = HEX[(b & 0x0F) as usize];
        }
        Some(need)
    }

    /// Decode hex ASCII MQTT peer payload back into binary `NodeFrame` bytes
    pub fn decode_hex(hex_bytes: &[u8], out: &mut [u8; FRAME_MAX_WIRE_LEN]) -> Option<usize> {
        if hex_bytes.len() % 2 != 0 || hex_bytes.len() / 2 > FRAME_MAX_WIRE_LEN {
            return None;
        }
        let n = hex_bytes.len() / 2;
        for i in 0..n {
            let hi = hex_nibble(hex_bytes[i * 2])?;
            let lo = hex_nibble(hex_bytes[i * 2 + 1])?;
            out[i] = (hi << 4) | lo;
        }
        Some(n)
    }
}

fn hex_nibble(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'a'..=b'f' => Some(b - b'a' + 10),
        b'A'..=b'F' => Some(b - b'A' + 10),
        _ => None,
    }
}

/// Transport 4: Placeholder / Extension Hook for BLE GATT/Advertising P2P
pub struct BlePeerTransportStub {
    enabled: bool,
}

impl BlePeerTransportStub {
    pub const fn new(mask: P2pProtocolMask) -> Self {
        Self {
            enabled: mask.supports(P2pProtocolMask::BLE_GATT),
        }
    }

    pub fn is_enabled(&self) -> bool {
        self.enabled
    }
}
