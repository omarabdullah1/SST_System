//! # Safe Rust Wrapper for Actuators (Relays & Triacs)

pub use super::ffi::{ActuatorState, ActuatorType};
use super::ffi::{
    actuator_emergency_trip, actuator_get_state, actuator_init, actuator_set_state,
    ActuatorHandle, GpioInterface, BUS_OK,
};

pub struct ActuatorDriver {
    handle: ActuatorHandle,
}

impl ActuatorDriver {
    pub fn new(
        actuator_type: ActuatorType,
        pin_primary: GpioInterface,
        pin_secondary: Option<GpioInterface>,
        active_high: bool,
    ) -> Result<Self, i32> {
        let sec_ptr = match pin_secondary {
            Some(ref s) => s as *const GpioInterface,
            None => core::ptr::null(),
        };

        let mut handle = ActuatorHandle {
            actuator_type,
            pin_primary,
            pin_secondary: pin_secondary.unwrap_or(GpioInterface {
                set_level: None,
                get_level: None,
                user_ctx: core::ptr::null_mut(),
            }),
            pulse_width_ms: 25,
            active_high,
            current_state: ActuatorState::Open,
        };

        let status = unsafe {
            actuator_init(
                &mut handle,
                actuator_type,
                &pin_primary,
                sec_ptr,
                active_high,
            )
        };

        if status == BUS_OK {
            Ok(Self { handle })
        } else {
            Err(status)
        }
    }

    #[inline]
    pub fn set_state(&mut self, state: ActuatorState) -> Result<(), i32> {
        let status = unsafe { actuator_set_state(&mut self.handle, state) };
        if status == BUS_OK {
            Ok(())
        } else {
            Err(status)
        }
    }

    #[inline]
    pub fn emergency_trip(&mut self) {
        unsafe { actuator_emergency_trip(&mut self.handle) };
    }

    #[inline]
    pub fn state(&self) -> ActuatorState {
        unsafe { actuator_get_state(&self.handle) }
    }
}
