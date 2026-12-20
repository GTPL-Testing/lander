//! BMI323 SPI driver. Configuration and samples are independent of Teensy wiring.

use super::board::delay_approx_us;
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

const BMI323_MODE_HIGH_PERF: u16 = 0x7;
const BMI323_BW_ODR_QUARTER: u16 = 1 << 7;
const BMI323_ACCEL_RANGE_8G_BITS: u16 = 0x2 << 4;
const BMI323_GYRO_RANGE_2000DPS_BITS: u16 = 0x4 << 4;
const BMI323_ODR_100_HZ: u16 = 0x8;
const BMI323_CONF_MODE_SHIFT: u16 = 12;
const BMI323_ACCEL_CONF_DEFAULT: u16 = (BMI323_MODE_HIGH_PERF << BMI323_CONF_MODE_SHIFT)
    | BMI323_BW_ODR_QUARTER
    | BMI323_ACCEL_RANGE_8G_BITS
    | BMI323_ODR_100_HZ;
const BMI323_GYRO_CONF_DEFAULT: u16 = (BMI323_MODE_HIGH_PERF << BMI323_CONF_MODE_SHIFT)
    | BMI323_BW_ODR_QUARTER
    | BMI323_GYRO_RANGE_2000DPS_BITS
    | BMI323_ODR_100_HZ;

const STD_GRAVITY_MPS2: f32 = 9.80665;
const BMI323_ACCEL_RANGE_G: f32 = 8.0;
const BMI323_GYRO_RANGE_DPS: f32 = 2000.0;
const ACCEL_LSB_TO_MPS2: f32 = (BMI323_ACCEL_RANGE_G * STD_GRAVITY_MPS2) / 32768.0;
const GYRO_LSB_TO_RPS: f32 = (BMI323_GYRO_RANGE_DPS * core::f32::consts::PI / 180.0) / 32768.0;
const TEMP_LSB_TO_C: f32 = 1.0 / 512.0;
const TEMP_OFFSET_C: f32 = 23.0;
const BMI323_INVALID_DATA_WORD: i16 = i16::MIN;
const BMI323_IMU_READY_MASK: u16 = (1 << 7) | (1 << 6);
/// Words in the accel + gyro + temperature burst (registers 0x03..=0x09).
pub const BURST_WORDS: usize = (BMI323_TEMP_REG - BMI323_ACCEL_X_REG + 1) as usize;
const BURST_FRAME_BYTES: usize = 2 + 2 * BURST_WORDS;
const _: () = assert!(BMI323_GYRO_X_REG == BMI323_ACCEL_X_REG + 3);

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
        // Allow the dummy read to switch the device from I2C/I3C to SPI.
        let _ = self.read_word(BMI323_CHIP_ID_REG);
        delay_approx_us(250);
        let chip_id_word = self
            .read_word(BMI323_CHIP_ID_REG)
            .map_err(|_| Bmi323Error::Transport)?;

        if (chip_id_word & 0x00FF) != BMI323_CHIP_ID as u16 {
            return Err(Bmi323Error::UnexpectedChipId(chip_id_word));
        }

        self.write_word(BMI323_ACC_CONF_REG, self.config.accel_conf)
            .map_err(|_| Bmi323Error::Transport)?;
        delay_approx_us(500);
        self.write_word(BMI323_GYRO_CONF_REG, self.config.gyro_conf)
            .map_err(|_| Bmi323Error::Transport)?;
        delay_approx_us(500);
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
        if (chip_id_word & 0x00FF) != BMI323_CHIP_ID as u16 {
            return Err(Bmi323Error::UnexpectedChipId(chip_id_word));
        }
        let status = self
            .read_word(BMI323_STATUS_REG)
            .map_err(|_| Bmi323Error::Transport)?;
        if status & BMI323_IMU_READY_MASK != BMI323_IMU_READY_MASK {
            // Axis reads clear readiness: wait for both halves of a fresh IMU sample.
            return Ok(Bmi323Sample {
                status,
                chip_id_word,
                raw_accel: [BMI323_INVALID_DATA_WORD; 3],
                raw_gyro: [BMI323_INVALID_DATA_WORD; 3],
                ready: false,
                ..Bmi323Sample::default()
            });
        }
        // One burst over accel X..Z, gyro X..Z and temperature (0x03..=0x09)
        // so all six axes come from the same sample. Separate reads could
        // straddle a data-register update and mix two samples.
        let words = self
            .read_burst::<BURST_WORDS>(BMI323_ACCEL_X_REG)
            .map_err(|_| Bmi323Error::Transport)?;
        let raw_accel = [words[0] as i16, words[1] as i16, words[2] as i16];
        let raw_gyro = [words[3] as i16, words[4] as i16, words[5] as i16];
        let raw_temp = words[6] as i16;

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
            ready: raw_accel
                .iter()
                .chain(raw_gyro.iter())
                .all(|&w| w != BMI323_INVALID_DATA_WORD),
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

    /// Read `N` consecutive 16-bit registers in one SPI transaction: address
    /// byte, one dummy byte, then little-endian words (BMI323 auto-increment).
    fn read_burst<const N: usize>(&mut self, start: u8) -> Result<[u16; N], E> {
        let mut frame = [0u8; BURST_FRAME_BYTES];
        debug_assert!(2 + 2 * N <= BURST_FRAME_BYTES);
        let frame = &mut frame[..2 + 2 * N];
        frame[0] = start | BMI323_SPI_READ_BIT;
        self.spi.transfer(frame)?;
        let mut words = [0u16; N];
        for (i, word) in words.iter_mut().enumerate() {
            *word = u16::from_le_bytes([frame[2 + 2 * i], frame[3 + 2 * i]]);
        }
        Ok(words)
    }

    fn write_word(&mut self, register: u8, value: u16) -> Result<(), E> {
        let [lo, hi] = value.to_le_bytes();
        self.spi.write(&[register & !BMI323_SPI_READ_BIT, lo, hi])
    }
}
