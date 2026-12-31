//! # Drivers Subsystem Module
//!
//! Exposes standalone hardware drivers via safe Rust wrappers and C FFI bindings,
//! including target platform adapters (ESP32 `esp-hal`).

pub mod ffi;
pub mod bus;
pub mod acs71020;
pub mod stpm33;
pub mod fram;
pub mod actuator;
pub mod esp32;

pub use ffi::*;
pub use bus::*;
pub use acs71020::{Acs71020Driver, AcsConfig, AcsTelemetry};
pub use stpm33::{Stpm33Driver, StpmConfig, StpmTelemetry};
pub use fram::{FramDriver, FRAM_CAPACITY_BYTES};
pub use actuator::{ActuatorDriver, ActuatorState, ActuatorType};
pub use esp32::{Esp32GpioPin, Esp32SpiDevice};

/// Hardware-agnostic unified telemetry snapshot from any power/energy IC
#[derive(Debug, Clone, Copy, Default)]
pub struct UnifiedTelemetry {
    pub v_rms: f32,
    pub i_rms: f32,
    pub p_active: f32,
    pub p_apparent: f32,
    pub p_reactive: f32,
    pub power_factor: f32,
    pub fault_overcurrent: bool,
    pub fault_overvoltage: bool,
}

/// Common power metering sensor abstraction (ACS71020 over SPI/I2C or STPM33 over SPI)
pub trait PowerMeterSensor {
    fn read_unified(&mut self) -> Result<UnifiedTelemetry, i32>;
    fn set_overcurrent_threshold(&mut self, threshold_amps: f32) -> Result<(), i32>;
    fn clear_faults(&mut self) -> Result<(), i32>;
}

impl PowerMeterSensor for Acs71020Driver {
    #[inline]
    fn read_unified(&mut self) -> Result<UnifiedTelemetry, i32> {
        let t = self.read_telemetry()?;
        Ok(UnifiedTelemetry {
            v_rms: t.v_rms,
            i_rms: t.i_rms,
            p_active: t.p_active,
            p_apparent: t.p_apparent,
            p_reactive: t.p_reactive,
            power_factor: t.power_factor,
            fault_overcurrent: t.fault_overcurrent,
            fault_overvoltage: t.fault_overvoltage,
        })
    }

    #[inline]
    fn set_overcurrent_threshold(&mut self, threshold_amps: f32) -> Result<(), i32> {
        Acs71020Driver::set_overcurrent_threshold(self, threshold_amps)
    }

    #[inline]
    fn clear_faults(&mut self) -> Result<(), i32> {
        Acs71020Driver::clear_faults(self)
    }
}

impl PowerMeterSensor for Stpm33Driver {
    #[inline]
    fn read_unified(&mut self) -> Result<UnifiedTelemetry, i32> {
        let t = self.read_telemetry()?;
        let pf = if t.apparent_power > 0.001 {
            (t.active_power / t.apparent_power).clamp(-1.0, 1.0)
        } else {
            1.0
        };
        Ok(UnifiedTelemetry {
            v_rms: t.v1_rms,
            i_rms: t.i1_rms,
            p_active: t.active_power,
            p_apparent: t.apparent_power,
            p_reactive: t.reactive_power,
            power_factor: pf,
            fault_overcurrent: false,
            fault_overvoltage: false,
        })
    }

    #[inline]
    fn set_overcurrent_threshold(&mut self, _threshold_amps: f32) -> Result<(), i32> {
        Ok(())
    }

    #[inline]
    fn clear_faults(&mut self) -> Result<(), i32> {
        Ok(())
    }
}

/// Simulated nominal power sensor used only when external metering IC is absent on bench DevKits
pub struct BenchFallbackSensor {
    pub nominal_voltage_rms: f32,
}

impl Default for BenchFallbackSensor {
    fn default() -> Self {
        Self {
            nominal_voltage_rms: 220.0,
        }
    }
}

impl PowerMeterSensor for BenchFallbackSensor {
    fn read_unified(&mut self) -> Result<UnifiedTelemetry, i32> {
        Ok(UnifiedTelemetry {
            v_rms: self.nominal_voltage_rms,
            i_rms: 0.5,
            p_active: self.nominal_voltage_rms * 0.5,
            p_apparent: self.nominal_voltage_rms * 0.5,
            p_reactive: 0.0,
            power_factor: 1.0,
            fault_overcurrent: false,
            fault_overvoltage: false,
        })
    }

    fn set_overcurrent_threshold(&mut self, _threshold_amps: f32) -> Result<(), i32> {
        Ok(())
    }

    fn clear_faults(&mut self) -> Result<(), i32> {
        Ok(())
    }
}

/// Runtime-selected power sensor (real ACS71020 / STPM33 hardware or bench fallback)
pub enum ActivePowerSensor {
    Acs71020(Acs71020Driver),
    Stpm33(Stpm33Driver),
    BenchFallback(BenchFallbackSensor),
}

impl PowerMeterSensor for ActivePowerSensor {
    #[inline]
    fn read_unified(&mut self) -> Result<UnifiedTelemetry, i32> {
        match self {
            Self::Acs71020(d) => d.read_unified(),
            Self::Stpm33(d) => d.read_unified(),
            Self::BenchFallback(b) => b.read_unified(),
        }
    }

    #[inline]
    fn set_overcurrent_threshold(&mut self, threshold_amps: f32) -> Result<(), i32> {
        match self {
            Self::Acs71020(d) => d.set_overcurrent_threshold(threshold_amps),
            Self::Stpm33(d) => d.set_overcurrent_threshold(threshold_amps),
            Self::BenchFallback(b) => b.set_overcurrent_threshold(threshold_amps),
        }
    }

    #[inline]
    fn clear_faults(&mut self) -> Result<(), i32> {
        match self {
            Self::Acs71020(d) => d.clear_faults(),
            Self::Stpm33(d) => d.clear_faults(),
            Self::BenchFallback(b) => b.clear_faults(),
        }
    }
}
