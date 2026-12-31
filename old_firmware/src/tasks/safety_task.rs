//! # High-Priority Deterministic Safety Task
//!
//! Dedicated strictly to deterministic sensor polling (ACS71020/STPM33),
//! voltage stability monitoring after grid transitions, cooperative peer
//! safety evaluation, and immediate actuator switching.
//!
//! Architectural Rules:
//! - ZERO heap allocations.
//! - ZERO blocking network calls.
//! - Sub-millisecond reaction time for overcurrent/overvoltage events.
//! - Holds off main relay/inverter activation until grid voltage is 100% stable.

use crate::drivers::actuator::{ActuatorDriver, ActuatorState};
use crate::drivers::PowerMeterSensor;
use crate::platform_config::VoltageProtectionPolicy;
use super::ipc::{ActuatorCommand, GridStabilityState, LockFreeSnapshotCell, TelemetrySnapshot};

pub struct SafetyTaskLimits {
    pub policy: VoltageProtectionPolicy,
}

impl Default for SafetyTaskLimits {
    fn default() -> Self {
        Self {
            policy: VoltageProtectionPolicy::default(),
        }
    }
}

pub struct SafetyTaskContext<'a, S: PowerMeterSensor> {
    pub sensor: &'a mut S,
    pub main_actuator: &'a mut ActuatorDriver,
    pub aux_actuator: Option<&'a mut ActuatorDriver>,
    pub ipc_cell: &'a LockFreeSnapshotCell,
    pub limits: SafetyTaskLimits,
    pub loop_counter: u64,
    grid_state: GridStabilityState,
    prev_v_rms: f32,
    stable_elapsed_ms: u32,
    last_timestamp_ms: u64,
    desired_relay_closed: bool,
    peer_trip_latched: bool,
    peer_hold_latched: bool,
    hold_alert_sent_for_cycle: bool,
}

impl<'a, S: PowerMeterSensor> SafetyTaskContext<'a, S> {
    pub fn new(
        sensor: &'a mut S,
        main_actuator: &'a mut ActuatorDriver,
        aux_actuator: Option<&'a mut ActuatorDriver>,
        ipc_cell: &'a LockFreeSnapshotCell,
        limits: SafetyTaskLimits,
    ) -> Self {
        Self {
            sensor,
            main_actuator,
            aux_actuator,
            ipc_cell,
            limits,
            loop_counter: 0,
            grid_state: GridStabilityState::StabilizingHoldOff,
            prev_v_rms: 0.0,
            stable_elapsed_ms: 0,
            last_timestamp_ms: 0,
            desired_relay_closed: false,
            peer_trip_latched: false,
            peer_hold_latched: false,
            hold_alert_sent_for_cycle: false,
        }
    }

    pub fn grid_state(&self) -> GridStabilityState {
        self.grid_state
    }

    /// Single deterministic execution step (runs on high-priority timer tick, e.g. 10ms)
    pub fn step(&mut self, timestamp_ms: u64, pending_cmd: Option<ActuatorCommand>) {
        self.loop_counter = self.loop_counter.wrapping_add(1);
        let dt_ms = timestamp_ms.saturating_sub(self.last_timestamp_ms).min(500) as u32;
        self.last_timestamp_ms = timestamp_ms;

        // 1. Process incoming commands (from MQTT or wireless peers)
        if let Some(cmd) = pending_cmd {
            match cmd {
                ActuatorCommand::SetRelay(target_state) => {
                    self.desired_relay_closed = target_state == ActuatorState::Closed;
                    if !self.desired_relay_closed {
                        let _ = self.main_actuator.set_state(ActuatorState::Open);
                    }
                }
                ActuatorCommand::EmergencyTrip => {
                    self.desired_relay_closed = false;
                    self.grid_state = GridStabilityState::FaultTrip;
                    self.main_actuator.emergency_trip();
                }
                ActuatorCommand::ClearFaults => {
                    let _ = self.sensor.clear_faults();
                    self.peer_trip_latched = false;
                    if self.grid_state == GridStabilityState::FaultTrip {
                        self.grid_state = GridStabilityState::StabilizingHoldOff;
                        self.stable_elapsed_ms = 0;
                        self.hold_alert_sent_for_cycle = false;
                    }
                }
                ActuatorCommand::UpdateThresholds {
                    overcurrent_a,
                    overvoltage_v,
                } => {
                    self.limits.policy.max_current_rms = overcurrent_a;
                    self.limits.policy.max_voltage_rms = overvoltage_v;
                    let _ = self.sensor.set_overcurrent_threshold(overcurrent_a);
                }
                ActuatorCommand::UpdatePolicy(new_policy) => {
                    self.limits.policy = new_policy;
                    let _ = self
                        .sensor
                        .set_overcurrent_threshold(new_policy.max_current_rms);
                }
                ActuatorCommand::PeerSafetyOverride {
                    peer_trip,
                    peer_unstable_hold,
                } => {
                    self.peer_trip_latched = peer_trip;
                    self.peer_hold_latched = peer_unstable_hold;
                }
            }
        }

        // 2. Poll sensor telemetry via C driver FFI
        let telemetry = match self.sensor.read_unified() {
            Ok(t) => t,
            Err(_) => {
                // Fail-safe on sensor communication loss
                self.grid_state = GridStabilityState::FaultTrip;
                self.main_actuator.emergency_trip();
                self.ipc_cell.raise_stability_alert();
                return;
            }
        };

        let policy = self.limits.policy;

        // 3. Evaluate instantaneous protection faults (local ALWAYS takes priority)
        let fault_oc = telemetry.fault_overcurrent || (telemetry.i_rms > policy.max_current_rms);
        let fault_ov = telemetry.fault_overvoltage || (telemetry.v_rms > policy.max_voltage_rms);
        let is_outage = telemetry.v_rms < policy.outage_voltage_rms;
        let is_undervoltage = !is_outage && (telemetry.v_rms < policy.min_stable_voltage_rms);
        let dv = if telemetry.v_rms >= self.prev_v_rms {
            telemetry.v_rms - self.prev_v_rms
        } else {
            self.prev_v_rms - telemetry.v_rms
        };
        let is_fluctuating = self.loop_counter > 1 && dv > policy.max_fluctuation_dv;
        self.prev_v_rms = telemetry.v_rms;

        // 4. Voltage Stability & Transition Hold-Off State Machine
        if fault_oc || fault_ov || self.peer_trip_latched {
            self.grid_state = GridStabilityState::FaultTrip;
            self.stable_elapsed_ms = 0;
            self.main_actuator.emergency_trip();
        } else if is_outage {
            // Grid outage: hold main relay open, activate emergency aux if fitted
            if self.grid_state != GridStabilityState::OutageEmergency {
                self.hold_alert_sent_for_cycle = false;
                self.ipc_cell.raise_stability_alert();
            }
            self.grid_state = GridStabilityState::OutageEmergency;
            self.stable_elapsed_ms = 0;
            let _ = self.main_actuator.set_state(ActuatorState::Open);
            if let Some(aux) = self.aux_actuator.as_deref_mut() {
                let _ = aux.set_state(ActuatorState::Closed);
            }
        } else if is_undervoltage || is_fluctuating || self.peer_hold_latched {
            // Grid present but unstable: reset stability timer & hold off activation
            if self.grid_state != GridStabilityState::StabilizingHoldOff {
                self.hold_alert_sent_for_cycle = false;
            }
            self.grid_state = GridStabilityState::StabilizingHoldOff;
            self.stable_elapsed_ms = 0;
            let _ = self.main_actuator.set_state(ActuatorState::Open);

            if !self.hold_alert_sent_for_cycle {
                self.hold_alert_sent_for_cycle = true;
                self.ipc_cell.raise_stability_alert();
            }
        } else {
            // Voltage is inside stable band without excessive step fluctuations
            match self.grid_state {
                GridStabilityState::Normal => {
                    // Grid 100% stable: honor requested relay state, disengage emergency aux
                    if let Some(aux) = self.aux_actuator.as_deref_mut() {
                        let _ = aux.set_state(ActuatorState::Open);
                    }
                    let target = if self.desired_relay_closed {
                        ActuatorState::Closed
                    } else {
                        ActuatorState::Open
                    };
                    let _ = self.main_actuator.set_state(target);
                }
                GridStabilityState::OutageEmergency | GridStabilityState::StabilizingHoldOff => {
                    // Transitioning back to grid: accumulate stability window before closing
                    self.grid_state = GridStabilityState::StabilizingHoldOff;
                    self.stable_elapsed_ms = self.stable_elapsed_ms.saturating_add(dt_ms);
                    let _ = self.main_actuator.set_state(ActuatorState::Open);

                    if !self.hold_alert_sent_for_cycle {
                        self.hold_alert_sent_for_cycle = true;
                        self.ipc_cell.raise_stability_alert();
                    }

                    if self.stable_elapsed_ms >= policy.stability_window_ms {
                        self.grid_state = GridStabilityState::Normal;
                        self.hold_alert_sent_for_cycle = false;
                        if let Some(aux) = self.aux_actuator.as_deref_mut() {
                            let _ = aux.set_state(ActuatorState::Open);
                        }
                        if self.desired_relay_closed {
                            let _ = self.main_actuator.set_state(ActuatorState::Closed);
                        }
                    }
                }
                GridStabilityState::FaultTrip => {
                    // Stay tripped until explicit ClearFaults command
                    self.main_actuator.emergency_trip();
                }
            }
        }

        let remaining_ms = if self.grid_state == GridStabilityState::StabilizingHoldOff {
            policy
                .stability_window_ms
                .saturating_sub(self.stable_elapsed_ms)
        } else {
            0
        };

        // 5. Capture & push non-blocking telemetry snapshot
        let snapshot = TelemetrySnapshot {
            timestamp_ms,
            v_rms: telemetry.v_rms,
            i_rms: telemetry.i_rms,
            p_active: telemetry.p_active,
            p_apparent: telemetry.p_apparent,
            power_factor: telemetry.power_factor,
            actuator_state: self.main_actuator.state(),
            grid_state: self.grid_state,
            fault_overcurrent: fault_oc,
            fault_overvoltage: fault_ov,
            fault_undervoltage: is_undervoltage || is_outage,
            stability_holdoff_alert: self.grid_state == GridStabilityState::StabilizingHoldOff,
            stability_remaining_ms: remaining_ms,
            dropped_telemetry_count: 0,
        };

        self.ipc_cell.try_push(snapshot);
    }
}
