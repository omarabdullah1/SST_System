//! # Wireless Peer-to-Peer (P2P) Multi-Board Subsystem
//!
//! Enables boards of the same type to discover each other automatically via MAC
//! address, exchange sensor readings across multiple wireless protocols
//! (ESP-NOW, Wi-Fi LAN UDP, MQTT Peers), and share safety/control decisions.

pub mod protocol;
pub mod registry;
pub mod transport;

pub use protocol::*;
pub use registry::*;
pub use transport::*;

use crate::platform_config::P2pProtocolMask;
use crate::tasks::ipc::{ActuatorCommand, GridStabilityState, TelemetrySnapshot};

/// Coordinates multi-protocol frame generation, decoding, and cooperative safety
pub struct P2pNodeManager {
    pub local_id: NodeId,
    pub registry: PeerRegistry,
    pub proto_mask: P2pProtocolMask,
    pub cooperative_safety: bool,
    tx_seq: u16,
    last_grid_state: GridStabilityState,
}

impl P2pNodeManager {
    pub fn new(local_id: NodeId, proto_mask: P2pProtocolMask, cooperative_safety: bool) -> Self {
        Self {
            local_id,
            registry: PeerRegistry::new(local_id),
            proto_mask,
            cooperative_safety,
            tx_seq: 0,
            last_grid_state: GridStabilityState::StabilizingHoldOff,
        }
    }

    fn next_seq(&mut self) -> u16 {
        self.tx_seq = self.tx_seq.wrapping_add(1);
        self.tx_seq
    }

    /// Build a discovery beacon announcing this board's MAC NodeId and active wireless protocols
    pub fn build_beacon_frame(&mut self, out: &mut [u8]) -> Option<usize> {
        let seq = self.next_seq();
        let payload = [self.proto_mask.0];
        let frame = NodeFrame::new(NodeMessageType::Beacon, self.local_id, NodeId::BROADCAST, seq)
            .with_payload(&payload)?;
        frame.encode(out)
    }

    /// Build a sensor telemetry broadcast frame from local `TelemetrySnapshot`
    pub fn build_sensor_frame(&mut self, snap: &TelemetrySnapshot, out: &mut [u8]) -> Option<usize> {
        let seq = self.next_seq();
        let reading = PeerSensorReading::from_snapshot(snap);
        let mut pbuf = [0u8; PeerSensorReading::WIRE_LEN];
        let plen = reading.encode(&mut pbuf)?;
        let frame = NodeFrame::new(
            NodeMessageType::SensorReadResp,
            self.local_id,
            NodeId::BROADCAST,
            seq,
        )
        .with_payload(&pbuf[..plen])?;
        frame.encode(out)
    }

    /// Build a remote sensor query frame targeting a specific peer or broadcast
    pub fn build_sensor_query_frame(&mut self, target: NodeId, out: &mut [u8]) -> Option<usize> {
        let seq = self.next_seq();
        let frame = NodeFrame::new(NodeMessageType::SensorReadReq, self.local_id, target, seq);
        frame.encode(out)
    }

    /// Build a cooperative safety event frame if grid/fault state changed
    pub fn build_safety_sync_if_changed(
        &mut self,
        snap: &TelemetrySnapshot,
        out: &mut [u8],
    ) -> Option<usize> {
        if snap.grid_state == self.last_grid_state {
            return None;
        }
        self.last_grid_state = snap.grid_state;
        let seq = self.next_seq();
        let sync = SafetySyncPayload::from_snapshot(snap);
        let mut pbuf = [0u8; SafetySyncPayload::WIRE_LEN];
        let plen = sync.encode(&mut pbuf)?;
        let frame = NodeFrame::new(
            NodeMessageType::SafetySync,
            self.local_id,
            NodeId::BROADCAST,
            seq,
        )
        .with_payload(&pbuf[..plen])?;
        frame.encode(out)
    }

    /// Build a cooperative control sync frame (propagating relay/trip/clear commands)
    pub fn build_control_sync_frame(
        &mut self,
        ctrl: ControlSyncPayload,
        out: &mut [u8],
    ) -> Option<usize> {
        let seq = self.next_seq();
        let mut pbuf = [0u8; ControlSyncPayload::WIRE_LEN];
        let plen = ctrl.encode(&mut pbuf)?;
        let frame = NodeFrame::new(
            NodeMessageType::ControlSync,
            self.local_id,
            NodeId::BROADCAST,
            seq,
        )
        .with_payload(&pbuf[..plen])?;
        frame.encode(out)
    }

    /// Process a received raw wire frame from any wireless transport.
    /// Returns `(reply_needed_to_sender, optional_safety_or_control_command)`.
    pub fn handle_raw_frame(
        &mut self,
        raw: &[u8],
        now_ms: u64,
        proto: WirelessProtocolKind,
    ) -> (Option<NodeId>, Option<ActuatorCommand>) {
        let Some(frame) = NodeFrame::decode(raw) else {
            return (None, None);
        };
        if frame.src == self.local_id {
            return (None, None);
        }
        if !frame.dst.is_broadcast() && frame.dst != self.local_id {
            return (None, None);
        }

        let mut reply_target = None;
        let mut out_cmd = None;

        match frame.msg_type {
            NodeMessageType::Beacon => {
                let mask = frame.payload_slice().first().copied().unwrap_or(0);
                self.registry
                    .update_beacon(frame.src, frame.seq, now_ms, proto, mask);
            }
            NodeMessageType::SensorReadReq => {
                let _ = self.registry.accept_frame(frame.src, frame.seq, now_ms, proto);
                reply_target = Some(frame.src);
            }
            NodeMessageType::SensorReadResp => {
                if let Some(reading) = PeerSensorReading::decode(frame.payload_slice()) {
                    self.registry
                        .update_sensor(frame.src, frame.seq, now_ms, proto, reading);
                }
            }
            NodeMessageType::SafetySync => {
                if let Some(safety) = SafetySyncPayload::decode(frame.payload_slice()) {
                    self.registry
                        .update_safety(frame.src, frame.seq, now_ms, proto, safety);
                }
            }
            NodeMessageType::ControlSync => {
                if self.cooperative_safety {
                    if let Some(ctrl) = ControlSyncPayload::decode(frame.payload_slice()) {
                        let _ = self.registry.accept_frame(frame.src, frame.seq, now_ms, proto);
                        if ctrl.emergency_trip {
                            out_cmd = Some(ActuatorCommand::EmergencyTrip);
                        } else if ctrl.clear_faults {
                            out_cmd = Some(ActuatorCommand::ClearFaults);
                        } else {
                            use crate::drivers::actuator::ActuatorState;
                            out_cmd = Some(ActuatorCommand::SetRelay(if ctrl.relay_closed {
                                ActuatorState::Closed
                            } else {
                                ActuatorState::Open
                            }));
                        }
                    }
                }
            }
        }

        if out_cmd.is_none() && self.cooperative_safety {
            let (peer_trip, peer_hold) = self.registry.evaluate_cooperative_safety(true);
            out_cmd = Some(ActuatorCommand::PeerSafetyOverride {
                peer_trip,
                peer_unstable_hold: peer_hold,
            });
        }

        (reply_target, out_cmd)
    }

    /// Periodic maintenance: expire silent peers and compute updated cooperative safety override
    pub fn tick_maintenance(&mut self, now_ms: u64, peer_timeout_ms: u64) -> ActuatorCommand {
        self.registry.expire_stale_peers(now_ms, peer_timeout_ms);
        let (peer_trip, peer_hold) = self
            .registry
            .evaluate_cooperative_safety(self.cooperative_safety);
        ActuatorCommand::PeerSafetyOverride {
            peer_trip,
            peer_unstable_hold: peer_hold,
        }
    }
}
