//! # Bifurcated Deterministic Task Execution Subsystem

pub mod ipc;
pub mod safety_task;
pub mod telemetry_task;

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;

pub use ipc::{ActuatorCommand, GridStabilityState, LockFreeSnapshotCell, TelemetrySnapshot};
pub use safety_task::{SafetyTaskContext, SafetyTaskLimits};
pub use telemetry_task::TelemetryTaskContext;

/// Lock-free / critical-section command queue from Background Network/P2P Tasks
/// into the High-Priority Safety Task (always accessed via non-blocking `try_receive()`).
pub static SAFETY_CMD_CHANNEL: Channel<CriticalSectionRawMutex, ActuatorCommand, 16> =
    Channel::new();
