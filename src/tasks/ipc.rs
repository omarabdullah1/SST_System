//! # Inter-Task Communication (IPC) Contracts
//!
//! Provides lock-free, deterministic channel and signal mechanisms bridging
//! the High-Priority Safety Task, the Background Telemetry Task, and the
//! Wireless P2P Peer Manager.
//!
//! Guarantees:
//! - The High-Priority task NEVER blocks or awaits when pushing telemetry.
//! - Network stalls (Wi-Fi roam, TCP retransmission, ESP-NOW bursts) have ZERO
//!   impact on safety loop timing.

use core::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};
use crate::drivers::actuator::ActuatorState;
use crate::platform_config::VoltageProtectionPolicy;

/// Grid power & voltage stabilization state machine
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum GridStabilityState {
    #[default]
    StabilizingHoldOff = 0,
    Normal = 1,
    OutageEmergency = 2,
    FaultTrip = 3,
}

/// High-resolution telemetry snapshot passed across task boundaries
#[derive(Debug, Clone, Copy, Default)]
pub struct TelemetrySnapshot {
    pub timestamp_ms: u64,
    pub v_rms: f32,
    pub i_rms: f32,
    pub p_active: f32,
    pub p_apparent: f32,
    pub power_factor: f32,
    pub actuator_state: ActuatorState,
    pub grid_state: GridStabilityState,
    pub fault_overcurrent: bool,
    pub fault_overvoltage: bool,
    pub fault_undervoltage: bool,
    pub stability_holdoff_alert: bool,
    pub stability_remaining_ms: u32,
    pub dropped_telemetry_count: u32,
}

impl Default for ActuatorState {
    fn default() -> Self {
        ActuatorState::Open
    }
}

/// Commands dispatched from Cloud/MQTT or Wireless Peers to the Safety Task
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ActuatorCommand {
    SetRelay(ActuatorState),
    EmergencyTrip,
    ClearFaults,
    UpdateThresholds {
        overcurrent_a: f32,
        overvoltage_v: f32,
    },
    UpdatePolicy(VoltageProtectionPolicy),
    PeerSafetyOverride {
        peer_trip: bool,
        peer_unstable_hold: bool,
    },
}

/// Lock-Free Single-Producer Single-Consumer Snapshot Buffer
/// Allows the safety producer to write continuously without ever locking or blocking.
pub struct LockFreeSnapshotCell {
    snapshots: [TelemetrySnapshot; 2],
    read_idx: AtomicUsize,
    write_idx: AtomicUsize,
    dropped_count: AtomicU32,
    alert_pending: AtomicBool,
    alert_seq: AtomicU32,
}

impl LockFreeSnapshotCell {
    pub const fn new() -> Self {
        const EMPTY: TelemetrySnapshot = TelemetrySnapshot {
            timestamp_ms: 0,
            v_rms: 0.0,
            i_rms: 0.0,
            p_active: 0.0,
            p_apparent: 0.0,
            power_factor: 1.0,
            actuator_state: ActuatorState::Open,
            grid_state: GridStabilityState::StabilizingHoldOff,
            fault_overcurrent: false,
            fault_overvoltage: false,
            fault_undervoltage: false,
            stability_holdoff_alert: false,
            stability_remaining_ms: 0,
            dropped_telemetry_count: 0,
        };
        Self {
            snapshots: [EMPTY, EMPTY],
            read_idx: AtomicUsize::new(0),
            write_idx: AtomicUsize::new(1),
            dropped_count: AtomicU32::new(0),
            alert_pending: AtomicBool::new(false),
            alert_seq: AtomicU32::new(0),
        }
    }

    /// Push latest snapshot (strictly non-blocking, zero wait states)
    #[inline]
    pub fn try_push(&self, mut snapshot: TelemetrySnapshot) {
        let widx = self.write_idx.load(Ordering::Relaxed) % 2;
        snapshot.dropped_telemetry_count = self.dropped_count.load(Ordering::Relaxed);

        unsafe {
            let ptr = self.snapshots.as_ptr() as *mut TelemetrySnapshot;
            *ptr.add(widx) = snapshot;
        }

        let next_read = widx;
        let next_write = 1 - widx;
        self.read_idx.store(next_read, Ordering::Release);
        self.write_idx.store(next_write, Ordering::Relaxed);
    }

    /// Consume latest available snapshot
    #[inline]
    pub fn pull_latest(&self) -> TelemetrySnapshot {
        let ridx = self.read_idx.load(Ordering::Acquire) % 2;
        unsafe {
            let ptr = self.snapshots.as_ptr();
            *ptr.add(ridx)
        }
    }

    /// Signal an urgent voltage-stability / fault notification to the background broker task
    #[inline]
    pub fn raise_stability_alert(&self) {
        self.alert_seq.fetch_add(1, Ordering::Relaxed);
        self.alert_pending.store(true, Ordering::Release);
    }

    /// Consume pending stability alert flag (returns true once per alert transition)
    #[inline]
    pub fn take_stability_alert(&self) -> bool {
        self.alert_pending.swap(false, Ordering::AcqRel)
    }

    #[inline]
    pub fn record_dropped_packet(&self) {
        self.dropped_count.fetch_add(1, Ordering::Relaxed);
    }
}
