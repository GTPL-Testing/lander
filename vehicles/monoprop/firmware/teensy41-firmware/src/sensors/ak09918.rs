//! AK09918C register driver, independent of Teensy pins and task scheduling.
//!
//! Register sequence and scaling: AKM AK09918 datasheet 016014242-E-00,
//! sections 8.3, 9.3, 10.1 and 11.3.

use embedded_hal::blocking::{
    delay::DelayUs,
    i2c::{Write, WriteRead},
};

pub const AK09918_I2C_ADDRESS: u8 = 0x0C;
pub const AK09918_COMPANY_ID: u8 = 0x48;
pub const AK09918_DEVICE_ID: u8 = 0x0C;

const WIA1: u8 = 0x00;
const ST1: u8 = 0x10;
const HXL: u8 = 0x11;
const CNTL2: u8 = 0x31;
const CNTL3: u8 = 0x32;
const DATA_READY: u8 = 0x01;
const DATA_OVERRUN: u8 = 0x02;
const MAGNETIC_OVERFLOW: u8 = 0x08;
const UT_PER_LSB: f32 = 0.15;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum Ak09918Rate {
    Hz10 = 0x02,
    Hz20 = 0x04,
    Hz50 = 0x06,
    #[default]
    Hz100 = 0x08,
}

/// Device settings; I2C timing and pins belong to the board layer.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Ak09918Config {
    pub rate: Ak09918Rate,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ak09918Sample {
    pub raw: [i16; 3],
    /// Uncalibrated microtesla in the sensor's X/Y/Z axes, not the vehicle axes.
    pub magnetic_field_ut: [f32; 3],
    /// At least one preceding conversion was skipped; this sample is still valid.
    pub overrun: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ak09918Error<E> {
    Transport { register: u8, source: E },
    UnexpectedId { company: u8, device: u8 },
    ResetIncomplete(u8),
    ModeMismatch { expected: u8, actual: u8 },
    NotInitialized,
    MagneticOverflow { status: u8 },
}

pub struct Ak09918<I2C> {
    i2c: I2C,
    config: Ak09918Config,
    initialized: bool,
}

impl<I2C, E> Ak09918<I2C>
where
    I2C: Write<Error = E> + WriteRead<Error = E>,
{
    pub fn new(i2c: I2C, config: Ak09918Config) -> Self {
        Self {
            i2c,
            config,
            initialized: false,
        }
    }

    /// Reset, verify identity, and start continuous measurements.
    /// The caller must allow the sensor supply to settle before initialization.
    pub fn init(&mut self, delay: &mut impl DelayUs<u32>) -> Result<[u8; 2], Ak09918Error<E>> {
        self.initialized = false;
        let mut id = [0; 2];
        self.read_registers(WIA1, &mut id)?;
        if id != [AK09918_COMPANY_ID, AK09918_DEVICE_ID] {
            return Err(Ak09918Error::UnexpectedId {
                company: id[0],
                device: id[1],
            });
        }

        self.write_register(CNTL3, 0x01)?;
        delay.delay_us(1_000);
        let reset = self.read_register(CNTL3)?;
        if reset & 0x01 != 0 {
            return Err(Ak09918Error::ResetIncomplete(reset));
        }

        // All mode changes must pass through power-down for at least 100 us.
        self.write_register(CNTL2, 0x00)?;
        delay.delay_us(100);
        let expected = self.config.rate as u8;
        self.write_register(CNTL2, expected)?;
        let actual = self.read_register(CNTL2)?;
        if actual != expected {
            return Err(Ak09918Error::ModeMismatch { expected, actual });
        }

        self.initialized = true;
        Ok(id)
    }

    /// Read one fresh conversion, or return `None` without waiting for data ready.
    /// I2C transactions themselves use the supplied bus's blocking implementation.
    pub fn sample(&mut self) -> Result<Option<Ak09918Sample>, Ak09918Error<E>> {
        if !self.initialized {
            return Err(Ak09918Error::NotInitialized);
        }

        let status = self.read_register(ST1)?;
        if status & DATA_READY == 0 {
            return Ok(None);
        }

        // HXL..HZH, dummy TMPS, then ST2. Reading ST2 releases the data latch,
        // even when the sample must be rejected for magnetic overflow.
        let mut data = [0; 8];
        self.read_registers(HXL, &mut data)?;
        if data[7] & MAGNETIC_OVERFLOW != 0 {
            return Err(Ak09918Error::MagneticOverflow { status: data[7] });
        }

        let raw = [
            i16::from_le_bytes([data[0], data[1]]),
            i16::from_le_bytes([data[2], data[3]]),
            i16::from_le_bytes([data[4], data[5]]),
        ];
        Ok(Some(Ak09918Sample {
            raw,
            magnetic_field_ut: raw.map(|value| value as f32 * UT_PER_LSB),
            overrun: status & DATA_OVERRUN != 0,
        }))
    }

    /// Return the settings supplied at construction; modifying a copy does not reconfigure hardware.
    pub fn config(&self) -> Ak09918Config {
        self.config
    }

    /// Access the bus for board-specific recovery. Call `init` again afterwards.
    pub fn bus_mut(&mut self) -> &mut I2C {
        self.initialized = false;
        &mut self.i2c
    }

    pub fn release(self) -> I2C {
        self.i2c
    }

    fn read_register(&mut self, register: u8) -> Result<u8, Ak09918Error<E>> {
        let mut value = [0];
        self.read_registers(register, &mut value)?;
        Ok(value[0])
    }

    fn read_registers(&mut self, register: u8, data: &mut [u8]) -> Result<(), Ak09918Error<E>> {
        self.i2c
            .write_read(AK09918_I2C_ADDRESS, &[register], data)
            .map_err(|source| {
                self.initialized = false;
                Ak09918Error::Transport { register, source }
            })
    }

    fn write_register(&mut self, register: u8, value: u8) -> Result<(), Ak09918Error<E>> {
        self.i2c
            .write(AK09918_I2C_ADDRESS, &[register, value])
            .map_err(|source| {
                self.initialized = false;
                Ak09918Error::Transport { register, source }
            })
    }
}

#[cfg(test)]
mod tests;
