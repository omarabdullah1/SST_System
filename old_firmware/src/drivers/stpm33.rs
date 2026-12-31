//! # Safe Rust Wrapper for STMicroelectronics STPM33 Metering IC

use super::ffi::{
    stpm33_init, stpm33_read_telemetry, SpiBusInterface, Stpm33ConfigRaw, Stpm33Handle,
    Stpm33TelemetryRaw, BUS_OK,
};

#[derive(Debug, Clone, Copy, Default)]
pub struct StpmTelemetry {
    pub v1_rms: f32,
    pub i1_rms: f32,
    pub v2_rms: f32,
    pub i2_rms: f32,
    pub active_power: f32,
    pub reactive_power: f32,
    pub apparent_power: f32,
    pub active_energy: u32,
    pub tamper_detected: bool,
}

#[derive(Debug, Clone, Copy)]
pub struct StpmConfig {
    pub v_scale: f32,
    pub i1_scale: f32,
    pub i2_scale: f32,
    pub p_scale: f32,
    pub enable_crc: bool,
}

impl Default for StpmConfig {
    fn default() -> Self {
        Self {
            v_scale: 0.0001,
            i1_scale: 0.00005,
            i2_scale: 0.00005,
            p_scale: 0.001,
            enable_crc: false,
        }
    }
}

pub struct Stpm33Driver {
    handle: Stpm33Handle,
}

impl Stpm33Driver {
    pub fn new(bus: SpiBusInterface, config: StpmConfig) -> Result<Self, i32> {
        let raw_cfg = Stpm33ConfigRaw {
            v_scale: config.v_scale,
            i1_scale: config.i1_scale,
            i2_scale: config.i2_scale,
            p_scale: config.p_scale,
            enable_crc: config.enable_crc,
        };

        let mut handle = Stpm33Handle {
            bus,
            config: raw_cfg,
            initialized: false,
        };

        let status = unsafe { stpm33_init(&mut handle, &bus, &raw_cfg) };
        if status == BUS_OK {
            Ok(Self { handle })
        } else {
            Err(status)
        }
    }

    #[inline]
    pub fn read_telemetry(&mut self) -> Result<StpmTelemetry, i32> {
        let mut raw = Stpm33TelemetryRaw::default();
        let status = unsafe { stpm33_read_telemetry(&mut self.handle, &mut raw) };
        if status == BUS_OK {
            Ok(StpmTelemetry {
                v1_rms: raw.v1_rms,
                i1_rms: raw.i1_rms,
                v2_rms: raw.v2_rms,
                i2_rms: raw.i2_rms,
                active_power: raw.active_power,
                reactive_power: raw.reactive_power,
                apparent_power: raw.apparent_power,
                active_energy: raw.active_energy,
                tamper_detected: raw.tamper_detected,
            })
        } else {
            Err(status)
        }
    }
}
