//! # Modular Industrial & Medical IoT Bare-Metal Firmware Architecture
//!
//! Provides decoupled, platform-agnostic subsystems:
//! - Hardware & Peripheral Abstraction (Drivers with injected bus interfaces & FFI)
//! - Protocol-Agnostic Network Abstraction Layer
//! - Isolated Provisioning State Machine
//! - Bifurcated Deterministic Embassy Async Execution
//! - Zero-Wear Persistent State Management (MB85RS64 FRAM)

#![no_std]

extern crate alloc;

pub mod platform_config;
pub mod drivers;
pub mod net;
pub mod p2p;
pub mod state;
pub mod provisioning;
pub mod tasks;
