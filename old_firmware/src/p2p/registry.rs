//! # Wireless Peer Registry & Cooperative Safety Arbiter
//!
//! Tracks discovered peer boards (keyed automatically by MAC `NodeId`),
//! caches each board's latest sensor telemetry, deduplicates multi-protocol
//! frames, and computes cooperative protection overrides.

use core::fmt::Write;
use crate::drivers::actuator::ActuatorState;
use crate::platform_config::MAX_WIRELESS_PEERS;
use crate::tasks::ipc::TelemetrySnapshot;
use super::protocol::{
    NodeId, PeerSensorReading, SafetySyncPayload, WirelessProtocolKind,
};

#[derive(Debug, Clone, Copy)]
pub struct PeerEntry {
    pub occupied: bool,
    pub online: bool,
    pub node_id: NodeId,
    pub last_seen_ms: u64,
    pub last_seq: u16,
    pub active_protocol: WirelessProtocolKind,
    pub supported_proto_mask: u8,
    pub sensor: PeerSensorReading,
    pub safety: SafetySyncPayload,
}

impl PeerEntry {
    pub const fn empty() -> Self {
        Self {
            occupied: false,
            online: false,
            node_id: NodeId::ZERO,
            last_seen_ms: 0,
            last_seq: 0,
            active_protocol: WirelessProtocolKind::EspNow,
            supported_proto_mask: 0,
            sensor: PeerSensorReading {
                v_rms: 0.0,
                i_rms: 0.0,
                p_active: 0.0,
                p_apparent: 0.0,
                power_factor: 1.0,
                grid_state: crate::tasks::ipc::GridStabilityState::StabilizingHoldOff,
                actuator_state: ActuatorState::Open,
                fault_flags: 0,
            },
            safety: SafetySyncPayload {
                grid_state: crate::tasks::ipc::GridStabilityState::StabilizingHoldOff,
                emergency_trip: false,
                holdoff_active: false,
                fault_flags: 0,
            },
        }
    }
}

/// Fixed-size zero-allocation registry of peer boards in the wireless cluster
pub struct PeerRegistry {
    local_id: NodeId,
    peers: [PeerEntry; MAX_WIRELESS_PEERS],
}

impl PeerRegistry {
    pub const fn new(local_id: NodeId) -> Self {
        Self {
            local_id,
            peers: [PeerEntry::empty(); MAX_WIRELESS_PEERS],
        }
    }

    pub fn set_local_id(&mut self, local_id: NodeId) {
        self.local_id = local_id;
    }

    pub fn local_id(&self) -> NodeId {
        self.local_id
    }

    /// Check if incoming frame is a duplicate across multiple wireless transports
    pub fn accept_frame(
        &mut self,
        src: NodeId,
        seq: u16,
        now_ms: u64,
        proto: WirelessProtocolKind,
    ) -> Option<&mut PeerEntry> {
        if src == self.local_id || src == NodeId::ZERO || src.is_broadcast() {
            return None;
        }

        // Find existing slot
        if let Some(idx) = self
            .peers
            .iter()
            .position(|p| p.occupied && p.node_id == src)
        {
            let entry = &mut self.peers[idx];
            if entry.online && entry.last_seq == seq && now_ms.saturating_sub(entry.last_seen_ms) < 500 {
                // Duplicate frame received over secondary wireless protocol
                return None;
            }
            entry.last_seq = seq;
            entry.last_seen_ms = now_ms;
            entry.online = true;
            entry.active_protocol = proto;
            return Some(entry);
        }

        // Allocate free slot or evict oldest offline slot
        let free_idx = self
            .peers
            .iter()
            .position(|p| !p.occupied)
            .or_else(|| self.peers.iter().position(|p| !p.online))?;

        let mut entry = PeerEntry::empty();
        entry.occupied = true;
        entry.online = true;
        entry.node_id = src;
        entry.last_seen_ms = now_ms;
        entry.last_seq = seq;
        entry.active_protocol = proto;
        self.peers[free_idx] = entry;
        Some(&mut self.peers[free_idx])
    }

    pub fn update_beacon(&mut self, src: NodeId, seq: u16, now_ms: u64, proto: WirelessProtocolKind, proto_mask: u8) {
        if let Some(entry) = self.accept_frame(src, seq, now_ms, proto) {
            entry.supported_proto_mask = proto_mask;
        }
    }

    pub fn update_sensor(
        &mut self,
        src: NodeId,
        seq: u16,
        now_ms: u64,
        proto: WirelessProtocolKind,
        reading: PeerSensorReading,
    ) {
        if let Some(entry) = self.accept_frame(src, seq, now_ms, proto) {
            entry.sensor = reading;
            entry.safety.grid_state = reading.grid_state;
            entry.safety.fault_flags = reading.fault_flags;
            entry.safety.emergency_trip =
                reading.grid_state == crate::tasks::ipc::GridStabilityState::FaultTrip;
            entry.safety.holdoff_active =
                reading.grid_state == crate::tasks::ipc::GridStabilityState::StabilizingHoldOff
                    || reading.grid_state == crate::tasks::ipc::GridStabilityState::OutageEmergency;
        }
    }

    pub fn update_safety(
        &mut self,
        src: NodeId,
        seq: u16,
        now_ms: u64,
        proto: WirelessProtocolKind,
        safety: SafetySyncPayload,
    ) {
        if let Some(entry) = self.accept_frame(src, seq, now_ms, proto) {
            entry.safety = safety;
        }
    }

    /// Mark silent peers offline so stale faults do not lock local autonomous safety
    pub fn expire_stale_peers(&mut self, now_ms: u64, timeout_ms: u64) {
        for p in &mut self.peers {
            if p.occupied && p.online && now_ms.saturating_sub(p.last_seen_ms) > timeout_ms {
                p.online = false;
            }
        }
    }

    /// Evaluate cluster-wide cooperative safety state from online peers
    pub fn evaluate_cooperative_safety(&self, cooperative_enabled: bool) -> (bool, bool) {
        if !cooperative_enabled {
            return (false, false);
        }
        let mut peer_trip = false;
        let mut peer_hold = false;
        for p in &self.peers {
            if p.occupied && p.online {
                if p.safety.emergency_trip {
                    peer_trip = true;
                }
                if p.safety.holdoff_active {
                    peer_hold = true;
                }
            }
        }
        (peer_trip, peer_hold)
    }

    pub fn online_peers(&self) -> impl Iterator<Item = &PeerEntry> {
        self.peers.iter().filter(|p| p.occupied && p.online)
    }

    pub fn online_count(&self) -> usize {
        self.online_peers().count()
    }

    /// Format SenML JSON array containing local board + all online peer sensor readings
    pub fn format_cluster_senml(&self, local: &TelemetrySnapshot, out: &mut [u8]) -> usize {
        struct BufWriter<'a> {
            buf: &'a mut [u8],
            pos: usize,
        }
        impl<'a> Write for BufWriter<'a> {
            fn write_str(&mut self, s: &str) -> core::fmt::Result {
                let b = s.as_bytes();
                let rem = self.buf.len().saturating_sub(self.pos);
                let n = b.len().min(rem);
                self.buf[self.pos..self.pos + n].copy_from_slice(&b[..n]);
                self.pos += n;
                Ok(())
            }
        }

        let mut w = BufWriter { buf: out, pos: 0 };
        let local_hex = self.local_id.to_compact_hex();
        let _ = write!(
            w,
            "[{{\"bn\":\"node_{}:\",\"n\":\"v_rms\",\"v\":{:.2}}},{{\"n\":\"i_rms\",\"v\":{:.2}}},{{\"n\":\"p_act\",\"v\":{:.1}}},{{\"n\":\"relay\",\"v\":{}}},{{\"n\":\"grid_state\",\"v\":{}}}",
            local_hex.as_str(),
            local.v_rms,
            local.i_rms,
            local.p_active,
            if local.actuator_state == ActuatorState::Closed { 1 } else { 0 },
            local.grid_state as u8
        );

        for peer in self.online_peers() {
            let p_hex = peer.node_id.to_compact_hex();
            let _ = write!(
                w,
                ",{{\"bn\":\"node_{}:\",\"n\":\"v_rms\",\"v\":{:.2}}},{{\"n\":\"i_rms\",\"v\":{:.2}}},{{\"n\":\"p_act\",\"v\":{:.1}}},{{\"n\":\"relay\",\"v\":{}}},{{\"n\":\"grid_state\",\"v\":{}}}",
                p_hex.as_str(),
                peer.sensor.v_rms,
                peer.sensor.i_rms,
                peer.sensor.p_active,
                if peer.sensor.actuator_state == ActuatorState::Closed { 1 } else { 0 },
                peer.sensor.grid_state as u8
            );
        }

        let _ = w.write_str("]");
        w.pos
    }
}
