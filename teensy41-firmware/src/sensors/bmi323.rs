//! BMI323 SPI driver. Configuration and samples are independent of Teensy wiring.

use embedded_hal::blocking::spi::{Transfer, Write};
use monoprop_common::ImuData;

pub const BMI323_CHIP_ID_REG: u8 = 0x00;
pub const BMI323_STATUS_REG: u8 = 0x02;
pub const BMI323_ACCEL_X_REG: u8 = 0x03;
pub const BMI323_GYRO_X_REG: u8 = 0x06;
pub const BMI323_TEMP_REG: u8 = 0x09;
pub const BMI323_ACC_CONF_REG: u8 = 0x20;
pub const BMI323_GYRO_CONF_REG: u8 = 0x21;
pub const BMI323_CHIP_ID: u8 = 0x43;
pub const BMI323_SPI_READ_BIT: u8 = 0x80;

const BMI323_MODE_CONTINUOUS: u16 = 0x4;
const BMI323_ODR_100_HZ: u16 = 0x8;
const BMI323_CONF_MODE_SHIFT: u16 = 12;
const BMI323_ACCEL_CONF_DEFAULT: u16 =
    (BMI323_MODE_CONTINUOUS << BMI323_CONF_MODE_SHIFT) | BMI323_ODR_100_HZ;
const BMI323_GYRO_CONF_DEFAULT: u16 =
    (BMI323_MODE_CONTINUOUS << BMI323_CONF_MODE_SHIFT) | BMI323_ODR_100_HZ;

const STD_GRAVITY_MPS2: f32 = 9.80665;
const BMI323_ACCEL_RANGE_G: f32 = 2.0;
const BMI323_GYRO_RANGE_DPS: f32 = 125.0;
const ACCEL_LSB_TO_MPS2: f32 = (BMI323_ACCEL_RANGE_G * STD_GRAVITY_MPS2) / 32768.0;
const GYRO_LSB_TO_RPS: f32 = (BMI323_GYRO_RANGE_DPS * core::f32::consts::PI / 180.0) / 32768.0;
const TEMP_LSB_TO_C: f32 = 1.0 / 512.0;
const TEMP_OFFSET_C: f32 = 23.0;

/// Device register settings. The current sample scaling assumes the default ranges.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bmi323Config {
    pub accel_conf: u16,
    pub gyro_conf: u16,
}

impl Default for Bmi323Config {
    fn default() -> Self {
        Self {
            accel_conf: BMI323_ACCEL_CONF_DEFAULT,
            gyro_conf: BMI323_GYRO_CONF_DEFAULT,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Bmi323Sample {
    pub imu: ImuData,
    pub raw_accel: [i16; 3],
    pub raw_gyro: [i16; 3],
    pub raw_temp: i16,
    pub status: u16,
    pub chip_id_word: u16,
    pub ready: bool,
    pub temperature_c: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bmi323Error {
    Transport,
    UnexpectedChipId(u16),
}

pub struct Bmi323<SPI> {
    spi: SPI,
    config: Bmi323Config,
    initialized: bool,
}

impl<SPI, E> Bmi323<SPI>
where
    SPI: Transfer<u8, Error = E> + Write<u8, Error = E>,
{
    pub fn new(spi: SPI, config: Bmi323Config) -> Self {
        Self {
            spi,
            config,
            initialized: false,
        }
    }

    pub fn init(&mut self) -> Result<u16, Bmi323Error> {
        let _ = self.read_word(BMI323_CHIP_ID_REG);
        let chip_id_word = self
            .read_word(BMI323_CHIP_ID_REG)
            .map_err(|_| Bmi323Error::Transport)?;

        if (chip_id_word & 0x00FF) != BMI323_CHIP_ID as u16 {
            return Err(Bmi323Error::UnexpectedChipId(chip_id_word));
        }

        self.write_word(BMI323_ACC_CONF_REG, self.config.accel_conf)
            .map_err(|_| Bmi323Error::Transport)?;
        self.write_word(BMI323_GYRO_CONF_REG, self.config.gyro_conf)
            .map_err(|_| Bmi323Error::Transport)?;
        self.initialized = true;
        Ok(chip_id_word)
    }

    pub fn sample(&mut self) -> Result<Bmi323Sample, Bmi323Error> {
        if !self.initialized {
            let _ = self.init()?;
        }

        let chip_id_word = self
            .read_word(BMI323_CHIP_ID_REG)
            .map_err(|_| Bmi323Error::Transport)?;
        let status = self
            .read_word(BMI323_STATUS_REG)
            .map_err(|_| Bmi323Error::Transport)?;
        let raw_accel = [
            self.read_word(BMI323_ACCEL_X_REG)
                .map_err(|_| Bmi323Error::Transport)? as i16,
            self.read_word(BMI323_ACCEL_X_REG + 1)
                .map_err(|_| Bmi323Error::Transport)? as i16,
            self.read_word(BMI323_ACCEL_X_REG + 2)
                .map_err(|_| Bmi323Error::Transport)? as i16,
        ];
        let raw_gyro = [
            self.read_word(BMI323_GYRO_X_REG)
                .map_err(|_| Bmi323Error::Transport)? as i16,
            self.read_word(BMI323_GYRO_X_REG + 1)
                .map_err(|_| Bmi323Error::Transport)? as i16,
            self.read_word(BMI323_GYRO_X_REG + 2)
                .map_err(|_| Bmi323Error::Transport)? as i16,
        ];
        let raw_temp = self
            .read_word(BMI323_TEMP_REG)
            .map_err(|_| Bmi323Error::Transport)? as i16;

        Ok(Bmi323Sample {
            imu: ImuData {
                accel_mps2: raw_accel.map(|raw| raw as f32 * ACCEL_LSB_TO_MPS2),
                gyro_rps: raw_gyro.map(|raw| raw as f32 * GYRO_LSB_TO_RPS),
                mag_ut: [0.0; 3],
            },
            raw_accel,
            raw_gyro,
            raw_temp,
            status,
            chip_id_word,
            ready: status & 0x0003 != 0,
            temperature_c: raw_temp as f32 * TEMP_LSB_TO_C + TEMP_OFFSET_C,
        })
    }

    /// Return the settings supplied at construction; modifying a copy does not reconfigure hardware.
    pub fn config(&self) -> Bmi323Config {
        self.config
    }

    pub fn release(self) -> SPI {
        self.spi
    }

    fn read_word(&mut self, register: u8) -> Result<u16, E> {
        let mut frame = [register | BMI323_SPI_READ_BIT, 0x00, 0x00, 0x00];
        self.spi.transfer(&mut frame)?;
        Ok(u16::from_le_bytes([frame[2], frame[3]]))
    }

    fn write_word(&mut self, register: u8, value: u16) -> Result<(), E> {
        let [lo, hi] = value.to_le_bytes();
        self.spi.write(&[register & !BMI323_SPI_READ_BIT, lo, hi])
    }
}
