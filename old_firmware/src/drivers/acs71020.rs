//! # Safe Rust Wrapper for Allegro ACS71020 Power Metering IC

use super::ffi::{
    acs71020_clear_faults, acs71020_init, acs71020_init_i2c, acs71020_read_telemetry,
    acs71020_set_overcurrent_threshold, Acs71020ConfigRaw, Acs71020Handle,
    Acs71020TelemetryRaw, I2cBusInterface, SpiBusInterface, BUS_OK,
};

#[derive(Debug, Clone, Copy, Default)]
pub struct AcsTelemetry {
    pub v_rms: f32,
    pub i_rms: f32,
    pub p_active: f32,
    pub p_apparent: f32,
    pub p_reactive: f32,
    pub power_factor: f32,
    pub fault_overcurrent: bool,
    pub fault_overvoltage: bool,
}

#[derive(Debug, Clone, Copy)]
pub struct AcsConfig {
    pub full_scale_voltage: f32,
    pub full_scale_current: f32,
    pub v_gain: f32,
    pub i_gain: f32,
}

impl Default for AcsConfig {
    fn default() -> Self {
        Self {
            full_scale_voltage: 250.0,
            full_scale_current: 30.0,
            v_gain: 1.0,
            i_gain: 1.0,
        }
    }
}

pub struct Acs71020Driver {
    handle: Acs71020Handle,
}

impl Acs71020Driver {
    pub fn new(bus: SpiBusInterface, config: AcsConfig) -> Result<Self, i32> {
        let raw_cfg = Acs71020ConfigRaw {
            full_scale_voltage: config.full_scale_voltage,
            full_scale_current: config.full_scale_current,
            v_offset_correction: 0.0,
            i_offset_correction: 0.0,
            v_gain_correction: config.v_gain,
            i_gain_correction: config.i_gain,
        };

        let mut handle = Acs71020Handle {
            bus,
            i2c_bus: I2cBusInterface::default(),
            i2c_address: 0,
            use_i2c: false,
            config: raw_cfg,
            initialized: false,
        };

        let status = unsafe { acs71020_init(&mut handle, &bus, &raw_cfg) };
        if status == BUS_OK {
            Ok(Self { handle })
        } else {
            Err(status)
        }
    }

    pub fn new_i2c(bus: I2cBusInterface, dev_addr: u8, config: AcsConfig) -> Result<Self, i32> {
        let raw_cfg = Acs71020ConfigRaw {
            full_scale_voltage: config.full_scale_voltage,
            full_scale_current: config.full_scale_current,
            v_offset_correction: 0.0,
            i_offset_correction: 0.0,
            v_gain_correction: config.v_gain,
            i_gain_correction: config.i_gain,
        };

        let mut handle = Acs71020Handle {
            bus: SpiBusInterface {
                transfer: None,
                set_cs: None,
                delay_us: None,
                user_ctx: core::ptr::null_mut(),
            },
            i2c_bus: bus,
            i2c_address: dev_addr,
            use_i2c: true,
            config: raw_cfg,
            initialized: false,
        };

        let status = unsafe { acs71020_init_i2c(&mut handle, &bus, dev_addr, &raw_cfg) };
        if status == BUS_OK {
            Ok(Self { handle })
        } else {
            Err(status)
        }
    }

    #[inline]
    pub fn read_telemetry(&mut self) -> Result<AcsTelemetry, i32> {
        let mut raw = Acs71020TelemetryRaw::default();
        let status = unsafe { acs71020_read_telemetry(&mut self.handle, &mut raw) };
        if status == BUS_OK {
            Ok(AcsTelemetry {
                v_rms: raw.v_rms,
                i_rms: raw.i_rms,
                p_active: raw.p_active,
                p_apparent: raw.p_apparent,
                p_reactive: raw.p_reactive,
                power_factor: raw.power_factor,
                fault_overcurrent: raw.fault_overcurrent,
                fault_overvoltage: raw.fault_overvoltage,
            })
        } else {
            Err(status)
        }
    }

    #[inline]
    pub fn set_overcurrent_threshold(&mut self, threshold_amps: f32) -> Result<(), i32> {
        let status = unsafe { acs71020_set_overcurrent_threshold(&mut self.handle, threshold_amps) };
        if status == BUS_OK {
            Ok(())
        } else {
            Err(status)
        }
    }

    #[inline]
    pub fn clear_faults(&mut self) -> Result<(), i32> {
        let status = unsafe { acs71020_clear_faults(&mut self.handle) };
        if status == BUS_OK {
            Ok(())
        } else {
            Err(status)
        }
    }
}
