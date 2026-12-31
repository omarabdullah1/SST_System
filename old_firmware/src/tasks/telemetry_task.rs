//! # Background Telemetry & Alert Task
//!
//! Handles network link maintenance, auto-reconnection backoff, real-time
//! grid-instability broker alerts, cluster SenML telemetry publishing, and
//! Magistrala MQTT control/peer message loops. Operates asynchronously in the
//! lower-priority Embassy executor domain.

use core::fmt::Write;
use crate::drivers::actuator::ActuatorState;
use crate::net::mqtt_client::{MagistralaMqttClient, MqttIncoming};
use crate::net::network_interface::NetworkInterface;
use crate::p2p::{MqttPeerCodec, P2pNodeManager, WirelessProtocolKind, FRAME_MAX_WIRE_LEN};
use super::ipc::{ActuatorCommand, GridStabilityState, LockFreeSnapshotCell, TelemetrySnapshot};

pub struct TelemetryTaskContext<'a, N: NetworkInterface> {
    pub mqtt_client: MagistralaMqttClient<N>,
    pub ipc_cell: &'a LockFreeSnapshotCell,
    pub publish_interval_ms: u32,
    pub reconnect_backoff_ms: u32,
    pub max_backoff_ms: u32,
    last_publish_ms: u64,
    last_ping_ms: u64,
    subscribed: bool,
}

impl<'a, N: NetworkInterface> TelemetryTaskContext<'a, N> {
    pub fn new(
        mqtt_client: MagistralaMqttClient<N>,
        ipc_cell: &'a LockFreeSnapshotCell,
        publish_interval_ms: u32,
    ) -> Self {
        Self {
            mqtt_client,
            ipc_cell,
            publish_interval_ms,
            reconnect_backoff_ms: 1000,
            max_backoff_ms: 30000,
            last_publish_ms: 0,
            last_ping_ms: 0,
            subscribed: false,
        }
    }

    pub fn transport_mut(&mut self) -> &mut N {
        self.mqtt_client.transport_mut()
    }

    pub fn is_mqtt_connected(&self) -> bool {
        self.mqtt_client.is_connected()
    }

    /// Execute single async iteration of background telemetry & broker alerts.
    /// Optionally accepts a `P2pNodeManager` to publish cluster-wide peer sensor readings
    /// and handle MQTT-bridged peer frames.
    pub async fn step_with_p2p(
        &mut self,
        now_ms: u64,
        mut p2p: Option<&mut P2pNodeManager>,
    ) -> Option<ActuatorCommand> {
        // 1. Maintain network & MQTT connection
        if !self.mqtt_client.is_connected() {
            self.subscribed = false;
            match self.mqtt_client.connect().await {
                Ok(()) => {
                    self.reconnect_backoff_ms = 1000;
                    self.last_ping_ms = now_ms;
                    if self.mqtt_client.subscribe_control().await.is_ok() {
                        self.subscribed = true;
                    }
                }
                Err(_) => {
                    self.ipc_cell.record_dropped_packet();
                    self.reconnect_backoff_ms =
                        (self.reconnect_backoff_ms * 2).min(self.max_backoff_ms);
                    return None;
                }
            }
        }

        // 2. Poll incoming MQTT packets (CONNACK, control commands, MQTT peer frames)
        let mut rx_buf = [0u8; 512];
        let mut pending_cmd = None;
        if let Ok(Some(incoming)) = self.mqtt_client.poll_incoming(&mut rx_buf).await {
            match incoming {
                MqttIncoming::Control(payload) => {
                    pending_cmd = Self::parse_senml_command(payload);
                }
                MqttIncoming::Peer(hex_payload) => {
                    if let Some(mgr) = p2p.as_deref_mut() {
                        let mut raw_frame = [0u8; FRAME_MAX_WIRE_LEN];
                        if let Some(n) = MqttPeerCodec::decode_hex(hex_payload, &mut raw_frame) {
                            let (_reply, p2p_cmd) = mgr.handle_raw_frame(
                                &raw_frame[..n],
                                now_ms,
                                WirelessProtocolKind::MqttPeers,
                            );
                            if pending_cmd.is_none() {
                                pending_cmd = p2p_cmd;
                            }
                        }
                    }
                }
                MqttIncoming::Other => {}
            }
        }

        if !self.subscribed && self.mqtt_client.is_connack_ready() {
            if self.mqtt_client.subscribe_control().await.is_ok() {
                self.subscribed = true;
            }
        }

        // 3. Fetch latest safety telemetry snapshot (zero wait states)
        let snapshot = self.ipc_cell.pull_latest();

        // 4. Real-time broker/app alert when voltage stability hold-off or fault triggers
        if self.ipc_cell.take_stability_alert() {
            let mut alert_buf = [0u8; 256];
            let alen = Self::format_alert_payload(snapshot.grid_state, &mut alert_buf);
            if self.mqtt_client.publish_senml(&alert_buf[..alen]).await.is_err() {
                self.ipc_cell.record_dropped_packet();
            }
        }

        // 5. Periodic cluster/node SenML telemetry publish
        if now_ms.saturating_sub(self.last_publish_ms) >= self.publish_interval_ms as u64 {
            self.last_publish_ms = now_ms;
            let mut senml_buf = [0u8; 1024];
            let len = match p2p.as_deref() {
                Some(mgr) => mgr.registry.format_cluster_senml(&snapshot, &mut senml_buf),
                None => Self::format_senml_payload(&snapshot, &mut senml_buf),
            };
            if self.mqtt_client.publish_senml(&senml_buf[..len]).await.is_err() {
                self.ipc_cell.record_dropped_packet();
            }
        }

        // 6. Keepalive PINGREQ every 30s
        if now_ms.saturating_sub(self.last_ping_ms) >= 30_000 {
            self.last_ping_ms = now_ms;
            let _ = self.mqtt_client.send_ping().await;
        }

        pending_cmd
    }

    /// Backward-compatible single-step helper
    pub async fn step(&mut self) -> Option<ActuatorCommand> {
        let now_ms = self.ipc_cell.pull_latest().timestamp_ms;
        self.step_with_p2p(now_ms, None).await
    }

    /// Format real-time grid stability / fault notification SenML payload
    pub fn format_alert_payload(state: GridStabilityState, out: &mut [u8]) -> usize {
        let msg = match state {
            GridStabilityState::StabilizingHoldOff => {
                "Grid voltage unstable, holding activation..."
            }
            GridStabilityState::OutageEmergency => {
                "Grid outage detected, emergency backup active"
            }
            GridStabilityState::FaultTrip => {
                "Critical overcurrent/overvoltage fault, load tripped"
            }
            GridStabilityState::Normal => "Grid voltage stable, normal activation enabled",
        };
        let mut w = BufferWriter { buf: out, cursor: 0 };
        let _ = write!(w, "[{{\"n\":\"alert\",\"vs\":\"{}\"}}]", msg);
        w.cursor
    }

    /// Formats single-node SenML JSON array without heap allocation
    pub fn format_senml_payload(snap: &TelemetrySnapshot, out: &mut [u8]) -> usize {
        let mut w = BufferWriter { buf: out, cursor: 0 };
        let _ = write!(
            w,
            "[{{\"n\":\"v_rms\",\"v\":{:.2}}},{{\"n\":\"i_rms\",\"v\":{:.2}}},{{\"n\":\"p_act\",\"v\":{:.1}}},{{\"n\":\"relay\",\"v\":{}}},{{\"n\":\"grid_state\",\"v\":{}}}]",
            snap.v_rms,
            snap.i_rms,
            snap.p_active,
            if snap.actuator_state == ActuatorState::Closed { 1 } else { 0 },
            snap.grid_state as u8
        );
        w.cursor
    }

    /// Parse SenML command format e.g. [{"n":"relay1","v":1.0}] or [{"n":"cmd","vs":"ON"}]
    pub fn parse_senml_command(payload: &[u8]) -> Option<ActuatorCommand> {
        let text = core::str::from_utf8(payload).ok()?;
        if text.contains("\"TRIP\"") {
            Some(ActuatorCommand::EmergencyTrip)
        } else if text.contains("\"CLEAR\"") {
            Some(ActuatorCommand::ClearFaults)
        } else if text.contains("\"ON\"") || text.contains("\"v\":1") {
            Some(ActuatorCommand::SetRelay(ActuatorState::Closed))
        } else if text.contains("\"OFF\"") || text.contains("\"v\":0") {
            Some(ActuatorCommand::SetRelay(ActuatorState::Open))
        } else {
            None
        }
    }
}

struct BufferWriter<'a> {
    buf: &'a mut [u8],
    cursor: usize,
}

impl<'a> Write for BufferWriter<'a> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let bytes = s.as_bytes();
        let remaining = self.buf.len().saturating_sub(self.cursor);
        let to_copy = bytes.len().min(remaining);
        self.buf[self.cursor..self.cursor + to_copy].copy_from_slice(&bytes[..to_copy]);
        self.cursor += to_copy;
        Ok(())
    }
}
