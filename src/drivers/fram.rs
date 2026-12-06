//! # Safe Rust Wrapper for Fujitsu MB85RS64 SPI FRAM

use super::ffi::{
    fram_mb85rs64_init, fram_mb85rs64_read, fram_mb85rs64_read_id, fram_mb85rs64_write,
    FramMb85rs64Handle, SpiBusInterface, BUS_OK,
};

pub const FRAM_CAPACITY_BYTES: usize = 8192;

pub struct FramDriver {
    handle: FramMb85rs64Handle,
}

impl FramDriver {
    pub fn new(bus: SpiBusInterface) -> Result<Self, i32> {
        let mut handle = FramMb85rs64Handle {
            bus,
            initialized: false,
        };

        let status = unsafe { fram_mb85rs64_init(&mut handle, &bus) };
        if status == BUS_OK {
            Ok(Self { handle })
        } else {
            Err(status)
        }
    }

    pub fn read(&mut self, address: u16, buf: &mut [u8]) -> Result<(), i32> {
        if (address as usize) + buf.len() > FRAM_CAPACITY_BYTES {
            return Err(-5); // BUS_ERR_INVALID_PARAM
        }
        let status = unsafe {
            fram_mb85rs64_read(&mut self.handle, address, buf.as_mut_ptr(), buf.len())
        };
        if status == BUS_OK {
            Ok(())
        } else {
            Err(status)
        }
    }

    pub fn write(&mut self, address: u16, data: &[u8]) -> Result<(), i32> {
        if (address as usize) + data.len() > FRAM_CAPACITY_BYTES {
            return Err(-5);
        }
        let status = unsafe {
            fram_mb85rs64_write(&mut self.handle, address, data.as_ptr(), data.len())
        };
        if status == BUS_OK {
            Ok(())
        } else {
            Err(status)
        }
    }

    pub fn read_device_id(&mut self) -> Result<[u8; 4], i32> {
        let mut id = [0u8; 4];
        let status = unsafe { fram_mb85rs64_read_id(&mut self.handle, id.as_mut_ptr()) };
        if status == BUS_OK {
            Ok(id)
        } else {
            Err(status)
        }
    }
}
