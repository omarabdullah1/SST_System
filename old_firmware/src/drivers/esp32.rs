//! # ESP32 Hardware Adapter (`esp-hal 1.1.1`)
//!
//! Maps concrete ESP32 SPI and GPIO peripherals into the hardware-agnostic
//! `RawSpiDevice` and `RawGpioPin` traits used by the C driver FFI bridges.

use embedded_hal::spi::SpiBus;
use esp_hal::gpio::Output;
use esp_hal::spi::master::Spi;
use super::bus::{RawGpioPin, RawSpiDevice};

/// Bridges an ESP32 hardware SPI bus + dedicated Chip Select GPIO to `RawSpiDevice`
pub struct Esp32SpiDevice<'d, 'a> {
    spi: &'a mut Spi<'d, esp_hal::Blocking>,
    cs: &'a mut Output<'d>,
}

impl<'d, 'a> Esp32SpiDevice<'d, 'a> {
    pub fn new(spi: &'a mut Spi<'d, esp_hal::Blocking>, cs: &'a mut Output<'d>) -> Self {
        cs.set_high(); // Ensure deasserted initially
        Self { spi, cs }
    }
}

impl<'d, 'a> RawSpiDevice for Esp32SpiDevice<'d, 'a> {
    fn transfer(&mut self, tx: *const u8, rx: *mut u8, len: usize) -> Result<(), ()> {
        if len == 0 {
            return Ok(());
        }

        if !tx.is_null() && !rx.is_null() {
            // Full-duplex transfer
            let tx_slice = unsafe { core::slice::from_raw_parts(tx, len) };
            let rx_slice = unsafe { core::slice::from_raw_parts_mut(rx, len) };

            // Copy tx to rx then transfer in-place, or transfer directly
            rx_slice.copy_from_slice(tx_slice);
            self.spi.transfer_in_place(rx_slice).map_err(|_| ())?;
        } else if !tx.is_null() {
            // Write only
            let tx_slice = unsafe { core::slice::from_raw_parts(tx, len) };
            self.spi.write(tx_slice).map_err(|_| ())?;
        } else if !rx.is_null() {
            // Read only
            let rx_slice = unsafe { core::slice::from_raw_parts_mut(rx, len) };
            self.spi.read(rx_slice).map_err(|_| ())?;
        }

        Ok(())
    }

    #[inline]
    fn set_cs(&mut self, assert: bool) {
        if assert {
            self.cs.set_low(); // Active low
        } else {
            self.cs.set_high();
        }
    }

    #[inline]
    fn delay_us(&mut self, us: u32) {
        // Microsecond busy-wait loop using CPU cycle counts on ESP32 (240MHz / 160MHz)
        let loops = us.saturating_mul(40);
        for _ in 0..loops {
            core::hint::spin_loop();
        }
    }
}

/// Bridges an ESP32 GPIO `Output` pin to `RawGpioPin`
pub struct Esp32GpioPin<'d, 'a> {
    pin: &'a mut Output<'d>,
}

impl<'d, 'a> Esp32GpioPin<'d, 'a> {
    pub fn new(pin: &'a mut Output<'d>) -> Self {
        Self { pin }
    }
}

impl<'d, 'a> RawGpioPin for Esp32GpioPin<'d, 'a> {
    #[inline]
    fn set_level(&mut self, high: bool) {
        if high {
            self.pin.set_high();
        } else {
            self.pin.set_low();
        }
    }

    #[inline]
    fn get_level(&self) -> bool {
        self.pin.is_set_high()
    }
}
