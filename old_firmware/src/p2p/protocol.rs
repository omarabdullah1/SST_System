//! # Wireless Peer-to-Peer Binary Frame & Node Identity Protocol
//!
//! Hardware- and transport-agnostic wire format shared across ESP-NOW,
//! Wi-Fi UDP/TCP, MQTT Peer topics, and optional BLE GATT transports.
//!
//! Node IDs are derived automatically from the ESP32 eFuse/Wi-Fi MAC address.

use core::fmt::Write;
use heapless::String;
use crate::drivers::actuator::ActuatorState;
use crate::tasks::ipc::{GridStabilityState, TelemetrySnapshot};

pub const FRAME_MAGIC: [u8; 2] = [0x4E, 0x50]; // "NP" (Node Protocol)
pub const FRAME_VERSION: u8 = 1;
pub const MAX_FRAME_PAYLOAD: usize = 48;
pub const FRAME_HEADER_LEN: usize = 19; // magic(2)+ver(1)+type(1)+src(6)+dst(6)+seq(2)+len(1)
pub const FRAME_MAX_WIRE_LEN: usize = FRAME_HEADER_LEN + MAX_FRAME_PAYLOAD + 2; // +crc16(2)

/// Automatic Node Identity derived from the board's 6-byte MAC address
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct NodeId(pub [u8; 6]);

impl NodeId {
    pub const BROADCAST: Self = Self([0xFF; 6]);
    pub const ZERO: Self = Self([0x00; 6]);

    #[inline]
    pub const fn from_mac(mac: [u8; 6]) -> Self {
        Self(mac)
    }

    #[inline]
    pub const fn as_bytes(&self) -> &[u8; 6] {
        &self.0
    }

    #[inline]
    pub fn is_broadcast(&self) -> bool {
        self.0 == [0xFF; 6]
    }

    /// Format compact node identifier (e.g. "AABBCCDDEEFF") for SenML base names
    pub fn to_compact_hex(&self) -> String<12> {
        let mut s = String::new();
        for b in self.0 {
            let _ = write!(s, "{:02X}", b);
        }
        s
    }

    /// Format colon-separated MAC string
    pub fn to_mac_str(&self) -> String<18> {
        let mut s = String::new();
        let _ = write!(
            s,
            "{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
            self.0[0], self.0[1], self.0[2], self.0[3], self.0[4], self.0[5]
        );
        s
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum WirelessProtocolKind {
    EspNow = 0,
    WifiUdp = 1,
    MqttPeers = 2,
    BleGatt = 3,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum NodeMessageType {
    Beacon = 0x01,
    SensorReadReq = 0x02,
    SensorReadResp = 0x03,
    SafetySync = 0x04,
    ControlSync = 0x05,
}

impl NodeMessageType {
    pub fn from_u8(v: u8) -> Option<Self> {
        match v {
            0x01 => Some(Self::Beacon),
            0x02 => Some(Self::SensorReadReq),
            0x03 => Some(Self::SensorReadResp),
            0x04 => Some(Self::SafetySync),
            0x05 => Some(Self::ControlSync),
            _ => None,
        }
    }
}

/// Compact sensor telemetry payload exchanged between peer boards (24 bytes)
#[derive(Debug, Clone, Copy, Default)]
pub struct PeerSensorReading {
    pub v_rms: f32,
    pub i_rms: f32,
    pub p_active: f32,
    pub p_apparent: f32,
    pub power_factor: f32,
    pub grid_state: GridStabilityState,
    pub actuator_state: ActuatorState,
    pub fault_flags: u8, // bit0=OC, bit1=OV, bit2=UV, bit3=HoldAlert
}

impl PeerSensorReading {
    pub const WIRE_LEN: usize = 23;

    pub fn from_snapshot(snap: &TelemetrySnapshot) -> Self {
        let mut flags = 0u8;
        if snap.fault_overcurrent {
            flags |= 1 << 0;
        }
        if snap.fault_overvoltage {
            flags |= 1 << 1;
        }
        if snap.fault_undervoltage {
            flags |= 1 << 2;
        }
        if snap.stability_holdoff_alert {
            flags |= 1 << 3;
        }
        Self {
            v_rms: snap.v_rms,
            i_rms: snap.i_rms,
            p_active: snap.p_active,
            p_apparent: snap.p_apparent,
            power_factor: snap.power_factor,
            grid_state: snap.grid_state,
            actuator_state: snap.actuator_state,
            fault_flags: flags,
        }
    }

    pub fn encode(&self, out: &mut [u8]) -> Option<usize> {
        if out.len() < Self::WIRE_LEN {
            return None;
        }
        out[0..4].copy_from_slice(&self.v_rms.to_le_bytes());
        out[4..8].copy_from_slice(&self.i_rms.to_le_bytes());
        out[8..12].copy_from_slice(&self.p_active.to_le_bytes());
        out[12..16].copy_from_slice(&self.p_apparent.to_le_bytes());
        out[16..20].copy_from_slice(&self.power_factor.to_le_bytes());
        out[20] = self.grid_state as u8;
        out[21] = self.actuator_state as u8;
        out[22] = self.fault_flags;
        Some(Self::WIRE_LEN)
    }

    pub fn decode(data: &[u8]) -> Option<Self> {
        if data.len() < Self::WIRE_LEN {
            return None;
        }
        let v_rms = f32::from_le_bytes(data[0..4].try_into().ok()?);
        let i_rms = f32::from_le_bytes(data[4..8].try_into().ok()?);
        let p_active = f32::from_le_bytes(data[8..12].try_into().ok()?);
        let p_apparent = f32::from_le_bytes(data[12..16].try_into().ok()?);
        let power_factor = f32::from_le_bytes(data[16..20].try_into().ok()?);
        let grid_state = match data[20] {
            1 => GridStabilityState::Normal,
            2 => GridStabilityState::OutageEmergency,
            3 => GridStabilityState::FaultTrip,
            _ => GridStabilityState::StabilizingHoldOff,
        };
        let actuator_state = match data[21] {
            1 => ActuatorState::Closed,
            2 => ActuatorState::Fault,
            _ => ActuatorState::Open,
        };
        Some(Self {
            v_rms,
            i_rms,
            p_active,
            p_apparent,
            power_factor,
            grid_state,
            actuator_state,
            fault_flags: data[22],
        })
    }
}

/// Cooperative protection event shared across wireless peers
#[derive(Debug, Clone, Copy, Default)]
pub struct SafetySyncPayload {
    pub grid_state: GridStabilityState,
    pub emergency_trip: bool,
    pub holdoff_active: bool,
    pub fault_flags: u8,
}

impl SafetySyncPayload {
    pub const WIRE_LEN: usize = 4;

    pub fn from_snapshot(snap: &TelemetrySnapshot) -> Self {
        let mut flags = 0u8;
        if snap.fault_overcurrent {
            flags |= 1 << 0;
        }
        if snap.fault_overvoltage {
            flags |= 1 << 1;
        }
        if snap.fault_undervoltage {
            flags |= 1 << 2;
        }
        Self {
            grid_state: snap.grid_state,
            emergency_trip: snap.grid_state == GridStabilityState::FaultTrip,
            holdoff_active: snap.grid_state == GridStabilityState::StabilizingHoldOff
                || snap.grid_state == GridStabilityState::OutageEmergency,
            fault_flags: flags,
        }
    }

    pub fn encode(&self, out: &mut [u8]) -> Option<usize> {
        if out.len() < Self::WIRE_LEN {
            return None;
        }
        out[0] = self.grid_state as u8;
        out[1] = if self.emergency_trip { 1 } else { 0 };
        out[2] = if self.holdoff_active { 1 } else { 0 };
        out[3] = self.fault_flags;
        Some(Self::WIRE_LEN)
    }

    pub fn decode(data: &[u8]) -> Option<Self> {
        if data.len() < Self::WIRE_LEN {
            return None;
        }
        let grid_state = match data[0] {
            1 => GridStabilityState::Normal,
            2 => GridStabilityState::OutageEmergency,
            3 => GridStabilityState::FaultTrip,
            _ => GridStabilityState::StabilizingHoldOff,
        };
        Some(Self {
            grid_state,
            emergency_trip: data[1] != 0,
            holdoff_active: data[2] != 0,
            fault_flags: data[3],
        })
    }
}

/// Cooperative control command broadcast between peer boards
#[derive(Debug, Clone, Copy, Default)]
pub struct ControlSyncPayload {
    pub relay_closed: bool,
    pub emergency_trip: bool,
    pub clear_faults: bool,
}

impl ControlSyncPayload {
    pub const WIRE_LEN: usize = 3;

    pub fn encode(&self, out: &mut [u8]) -> Option<usize> {
        if out.len() < Self::WIRE_LEN {
            return None;
        }
        out[0] = if self.relay_closed { 1 } else { 0 };
        out[1] = if self.emergency_trip { 1 } else { 0 };
        out[2] = if self.clear_faults { 1 } else { 0 };
        Some(Self::WIRE_LEN)
    }

    pub fn decode(data: &[u8]) -> Option<Self> {
        if data.len() < Self::WIRE_LEN {
            return None;
        }
        Some(Self {
            relay_closed: data[0] != 0,
            emergency_trip: data[1] != 0,
            clear_faults: data[2] != 0,
        })
    }
}

/// Transport-independent binary peer frame with CRC16-CCITT verification
#[derive(Debug, Clone, Copy)]
pub struct NodeFrame {
    pub msg_type: NodeMessageType,
    pub src: NodeId,
    pub dst: NodeId,
    pub seq: u16,
    pub payload_len: u8,
    pub payload: [u8; MAX_FRAME_PAYLOAD],
}

impl NodeFrame {
    pub fn new(msg_type: NodeMessageType, src: NodeId, dst: NodeId, seq: u16) -> Self {
        Self {
            msg_type,
            src,
            dst,
            seq,
            payload_len: 0,
            payload: [0u8; MAX_FRAME_PAYLOAD],
        }
    }

    pub fn with_payload(mut self, data: &[u8]) -> Option<Self> {
        if data.len() > MAX_FRAME_PAYLOAD {
            return None;
        }
        self.payload_len = data.len() as u8;
        self.payload[..data.len()].copy_from_slice(data);
        Some(self)
    }

    pub fn payload_slice(&self) -> &[u8] {
        &self.payload[..(self.payload_len as usize).min(MAX_FRAME_PAYLOAD)]
    }

    pub fn encode(&self, out: &mut [u8]) -> Option<usize> {
        let plen = (self.payload_len as usize).min(MAX_FRAME_PAYLOAD);
        let total = FRAME_HEADER_LEN + plen + 2;
        if out.len() < total {
            return None;
        }
        out[0..2].copy_from_slice(&FRAME_MAGIC);
        out[2] = FRAME_VERSION;
        out[3] = self.msg_type as u8;
        out[4..10].copy_from_slice(&self.src.0);
        out[10..16].copy_from_slice(&self.dst.0);
        out[16..18].copy_from_slice(&self.seq.to_le_bytes());
        out[18] = plen as u8;
        out[19..19 + plen].copy_from_slice(&self.payload[..plen]);

        let crc = crc16_ccitt(&out[..19 + plen]);
        out[19 + plen..21 + plen].copy_from_slice(&crc.to_le_bytes());
        Some(total)
    }

    pub fn decode(bytes: &[u8]) -> Option<Self> {
        if bytes.len() < FRAME_HEADER_LEN + 2 {
            return None;
        }
        if bytes[0..2] != FRAME_MAGIC || bytes[2] != FRAME_VERSION {
            return None;
        }
        let msg_type = NodeMessageType::from_u8(bytes[3])?;
        let plen = bytes[18] as usize;
        if plen > MAX_FRAME_PAYLOAD || bytes.len() < FRAME_HEADER_LEN + plen + 2 {
            return None;
        }
        let expected_crc = crc16_ccitt(&bytes[..FRAME_HEADER_LEN + plen]);
        let wire_crc = u16::from_le_bytes([
            bytes[FRAME_HEADER_LEN + plen],
            bytes[FRAME_HEADER_LEN + plen + 1],
        ]);
        if expected_crc != wire_crc {
            return None;
        }

        let mut src = [0u8; 6];
        let mut dst = [0u8; 6];
        src.copy_from_slice(&bytes[4..10]);
        dst.copy_from_slice(&bytes[10..16]);
        let seq = u16::from_le_bytes([bytes[16], bytes[17]]);

        let mut payload = [0u8; MAX_FRAME_PAYLOAD];
        payload[..plen].copy_from_slice(&bytes[FRAME_HEADER_LEN..FRAME_HEADER_LEN + plen]);

        Some(Self {
            msg_type,
            src: NodeId(src),
            dst: NodeId(dst),
            seq,
            payload_len: plen as u8,
            payload,
        })
    }
}

/// Standard CRC-16/CCITT-FALSE (0x1021, init 0xFFFF)
pub fn crc16_ccitt(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}
