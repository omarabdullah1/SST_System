//! # Hardware Bus Adapters
//!
//! Provides bridges connecting Rust `embedded-hal` or hardware drivers
//! to C driver function pointer interfaces (`SpiBusInterface`, `GpioInterface`).

use core::ffi::c_void;
use super::ffi::{BusStatus, GpioInterface, I2cBusInterface, SpiBusInterface, BUS_ERR_IO, BUS_OK};

/// Helper trait for platforms providing a synchronous raw SPI transfer
pub trait RawSpiDevice {
    fn transfer(&mut self, tx: *const u8, rx: *mut u8, len: usize) -> Result<(), ()>;
    fn set_cs(&mut self, assert: bool);
    fn delay_us(&mut self, us: u32);
}

/// Helper trait for platforms providing a synchronous raw I2C write-read transaction
pub trait RawI2cDevice {
    fn write_read(
        &mut self,
        addr: u8,
        tx: *const u8,
        tx_len: usize,
        rx: *mut u8,
        rx_len: usize,
    ) -> Result<(), ()>;
    fn delay_us(&mut self, us: u32);
}

/// Helper trait for platforms providing raw GPIO switching
pub trait RawGpioPin {
    fn set_level(&mut self, high: bool);
    fn get_level(&self) -> bool;
}

/// Generic trampoline for SPI transfer
unsafe extern "C" fn spi_transfer_trampoline<D: RawSpiDevice>(
    user_ctx: *mut c_void,
    tx_buf: *const u8,
    rx_buf: *mut u8,
    len: usize,
) -> BusStatus {
    let dev = unsafe { &mut *(user_ctx as *mut D) };
    match dev.transfer(tx_buf, rx_buf, len) {
        Ok(()) => BUS_OK,
        Err(()) => BUS_ERR_IO,
    }
}

unsafe extern "C" fn spi_cs_trampoline<D: RawSpiDevice>(user_ctx: *mut c_void, assert: bool) {
    let dev = unsafe { &mut *(user_ctx as *mut D) };
    dev.set_cs(assert);
}

unsafe extern "C" fn spi_delay_trampoline<D: RawSpiDevice>(_us: u32) {
    // Platform delay hook or busy wait
}

/// Construct a `SpiBusInterface` from any `RawSpiDevice` reference
pub fn create_spi_interface<D: RawSpiDevice>(device: &mut D) -> SpiBusInterface {
    SpiBusInterface {
        transfer: Some(spi_transfer_trampoline::<D>),
        set_cs: Some(spi_cs_trampoline::<D>),
        delay_us: Some(spi_delay_trampoline::<D>),
        user_ctx: device as *mut D as *mut c_void,
    }
}

unsafe extern "C" fn gpio_set_trampoline<P: RawGpioPin>(user_ctx: *mut c_void, high: bool) {
    let pin = unsafe { &mut *(user_ctx as *mut P) };
    pin.set_level(high);
}

unsafe extern "C" fn gpio_get_trampoline<P: RawGpioPin>(user_ctx: *mut c_void) -> bool {
    let pin = unsafe { &*(user_ctx as *const P) };
    pin.get_level()
}

/// Construct a `GpioInterface` from any `RawGpioPin` reference
pub fn create_gpio_interface<P: RawGpioPin>(pin: &mut P) -> GpioInterface {
    GpioInterface {
        set_level: Some(gpio_set_trampoline::<P>),
        get_level: Some(gpio_get_trampoline::<P>),
        user_ctx: pin as *mut P as *mut c_void,
    }
}

unsafe extern "C" fn i2c_write_read_trampoline<I: RawI2cDevice>(
    user_ctx: *mut c_void,
    dev_addr: u8,
    tx_buf: *const u8,
    tx_len: usize,
    rx_buf: *mut u8,
    rx_len: usize,
) -> BusStatus {
    let dev = unsafe { &mut *(user_ctx as *mut I) };
    match dev.write_read(dev_addr, tx_buf, tx_len, rx_buf, rx_len) {
        Ok(()) => BUS_OK,
        Err(()) => BUS_ERR_IO,
    }
}

unsafe extern "C" fn i2c_delay_trampoline<I: RawI2cDevice>(_us: u32) {}

/// Construct an `I2cBusInterface` from any `RawI2cDevice` reference
pub fn create_i2c_interface<I: RawI2cDevice>(device: &mut I) -> I2cBusInterface {
    I2cBusInterface {
        write_read: Some(i2c_write_read_trampoline::<I>),
        delay_us: Some(i2c_delay_trampoline::<I>),
        user_ctx: device as *mut I as *mut c_void,
    }
}
