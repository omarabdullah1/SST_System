//! # C Driver FFI Declarations
//!
//! Exposes exact ABI layouts matching `bus_interface.h`, `sensor_driver_acs71020.h`,
//! `stpm33.h`, `fram_mb85rs64.h`, and `actuator_relay_triac.h`.

use core::ffi::c_void;

pub type BusStatus = i32;
pub const BUS_OK: BusStatus = 0;
pub const BUS_ERR_TIMEOUT: BusStatus = -1;
pub const BUS_ERR_BUSY: BusStatus = -2;
pub const BUS_ERR_NACK: BusStatus = -3;
pub const BUS_ERR_ARBITRATION: BusStatus = -4;
pub const BUS_ERR_INVALID_PARAM: BusStatus = -5;
pub const BUS_ERR_IO: BusStatus = -6;

pub type SpiTransferFn = unsafe extern "C" fn(
    user_ctx: *mut c_void,
    tx_buf: *const u8,
    rx_buf: *mut u8,
    len: usize,
) -> BusStatus;

pub type SpiCsControlFn = unsafe extern "C" fn(user_ctx: *mut c_void, assert: bool);
pub type DelayUsFn = unsafe extern "C" fn(us: u32);
pub type I2cWriteReadFn = unsafe extern "C" fn(
    user_ctx: *mut c_void,
    dev_addr: u8,
    tx_buf: *const u8,
    tx_len: usize,
    rx_buf: *mut u8,
    rx_len: usize,
) -> BusStatus;
pub type GpioSetFn = unsafe extern "C" fn(user_ctx: *mut c_void, high: bool);
pub type GpioGetFn = unsafe extern "C" fn(user_ctx: *mut c_void) -> bool;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct SpiBusInterface {
    pub transfer: Option<SpiTransferFn>,
    pub set_cs: Option<SpiCsControlFn>,
    pub delay_us: Option<DelayUsFn>,
    pub user_ctx: *mut c_void,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct I2cBusInterface {
    pub write_read: Option<I2cWriteReadFn>,
    pub delay_us: Option<DelayUsFn>,
    pub user_ctx: *mut c_void,
}

impl Default for I2cBusInterface {
    fn default() -> Self {
        Self {
            write_read: None,
            delay_us: None,
            user_ctx: core::ptr::null_mut(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct GpioInterface {
    pub set_level: Option<GpioSetFn>,
    pub get_level: Option<GpioGetFn>,
    pub user_ctx: *mut c_void,
}

/* ============================================================================
 * ACS71020 FFI
 * ============================================================================ */

#[repr(C)]
#[derive(Default, Debug, Clone, Copy)]
pub struct Acs71020TelemetryRaw {
    pub v_rms: f32,
    pub i_rms: f32,
    pub p_active: f32,
    pub p_apparent: f32,
    pub p_reactive: f32,
    pub power_factor: f32,
    pub raw_status: u32,
    pub fault_overcurrent: bool,
    pub fault_overvoltage: bool,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Acs71020ConfigRaw {
    pub full_scale_voltage: f32,
    pub full_scale_current: f32,
    pub v_offset_correction: f32,
    pub i_offset_correction: f32,
    pub v_gain_correction: f32,
    pub i_gain_correction: f32,
}

#[repr(C)]
pub struct Acs71020Handle {
    pub bus: SpiBusInterface,
    pub i2c_bus: I2cBusInterface,
    pub i2c_address: u8,
    pub use_i2c: bool,
    pub config: Acs71020ConfigRaw,
    pub initialized: bool,
}

unsafe extern "C" {
    pub fn acs71020_init(
        handle: *mut Acs71020Handle,
        bus: *const SpiBusInterface,
        config: *const Acs71020ConfigRaw,
    ) -> BusStatus;

    pub fn acs71020_init_i2c(
        handle: *mut Acs71020Handle,
        bus: *const I2cBusInterface,
        dev_addr: u8,
        config: *const Acs71020ConfigRaw,
    ) -> BusStatus;

    pub fn acs71020_read_telemetry(
        handle: *mut Acs71020Handle,
        telemetry: *mut Acs71020TelemetryRaw,
    ) -> BusStatus;

    pub fn acs71020_set_overcurrent_threshold(
        handle: *mut Acs71020Handle,
        threshold_amps: f32,
    ) -> BusStatus;

    pub fn acs71020_clear_faults(handle: *mut Acs71020Handle) -> BusStatus;
}

/* ============================================================================
 * STPM33 FFI
 * ============================================================================ */

#[repr(C)]
#[derive(Default, Debug, Clone, Copy)]
pub struct Stpm33TelemetryRaw {
    pub v1_rms: f32,
    pub i1_rms: f32,
    pub v2_rms: f32,
    pub i2_rms: f32,
    pub active_power: f32,
    pub reactive_power: f32,
    pub apparent_power: f32,
    pub active_energy: u32,
    pub tamper_detected: bool,
    pub crc_error: bool,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Stpm33ConfigRaw {
    pub v_scale: f32,
    pub i1_scale: f32,
    pub i2_scale: f32,
    pub p_scale: f32,
    pub enable_crc: bool,
}

#[repr(C)]
pub struct Stpm33Handle {
    pub bus: SpiBusInterface,
    pub config: Stpm33ConfigRaw,
    pub initialized: bool,
}

unsafe extern "C" {
    pub fn stpm33_init(
        handle: *mut Stpm33Handle,
        bus: *const SpiBusInterface,
        config: *const Stpm33ConfigRaw,
    ) -> BusStatus;

    pub fn stpm33_read_telemetry(
        handle: *mut Stpm33Handle,
        telemetry: *mut Stpm33TelemetryRaw,
    ) -> BusStatus;
}

/* ============================================================================
 * MB85RS64 FRAM FFI
 * ============================================================================ */

#[repr(C)]
pub struct FramMb85rs64Handle {
    pub bus: SpiBusInterface,
    pub initialized: bool,
}

unsafe extern "C" {
    pub fn fram_mb85rs64_init(
        handle: *mut FramMb85rs64Handle,
        bus: *const SpiBusInterface,
    ) -> BusStatus;

    pub fn fram_mb85rs64_read(
        handle: *mut FramMb85rs64Handle,
        address: u16,
        buffer: *mut u8,
        len: usize,
    ) -> BusStatus;

    pub fn fram_mb85rs64_write(
        handle: *mut FramMb85rs64Handle,
        address: u16,
        data: *const u8,
        len: usize,
    ) -> BusStatus;

    pub fn fram_mb85rs64_read_id(
        handle: *mut FramMb85rs64Handle,
        id_bytes: *mut u8,
    ) -> BusStatus;
}

/* ============================================================================
 * Actuator (Relay / Triac) FFI
 * ============================================================================ */

#[repr(C)]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ActuatorType {
    RelayStatic = 0,
    RelayLatching = 1,
    TriacFast = 2,
}

#[repr(C)]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ActuatorState {
    Open = 0,
    Closed = 1,
    Fault = 2,
}

#[repr(C)]
pub struct ActuatorHandle {
    pub actuator_type: ActuatorType,
    pub pin_primary: GpioInterface,
    pub pin_secondary: GpioInterface,
    pub pulse_width_ms: u32,
    pub active_high: bool,
    pub current_state: ActuatorState,
}

unsafe extern "C" {
    pub fn actuator_init(
        handle: *mut ActuatorHandle,
        actuator_type: ActuatorType,
        pin_primary: *const GpioInterface,
        pin_secondary: *const GpioInterface,
        active_high: bool,
    ) -> BusStatus;

    pub fn actuator_set_state(handle: *mut ActuatorHandle, state: ActuatorState) -> BusStatus;
    pub fn actuator_emergency_trip(handle: *mut ActuatorHandle);
    pub fn actuator_get_state(handle: *const ActuatorHandle) -> ActuatorState;
}
