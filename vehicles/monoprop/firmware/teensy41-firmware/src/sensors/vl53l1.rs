//! VL53L1 I2C driver with scheduler-driven calibration and fresh range samples.
//!
//! Uses the incoming board configuration. Raw range status 9 maps to valid
//! status 0 in ST's VL53L1X ULD; other statuses are retained for diagnostics.

use embedded_hal::blocking::i2c::{Write, WriteRead};

pub const VL53L1_I2C_ADDRESS: u8 = 0x29;
pub const VL53L1_BOOT_STATE_REG: u16 = 0x0006;
pub const VL53L1_VHV_CONFIG_TIMEOUT_REG: u16 = 0x0008;
pub const VL53L1_VHV_CONFIG_INIT_REG: u16 = 0x000B;
pub const VL53L1_PAD_I2C_HV_CONFIG_REG: u16 = 0x002D;
pub const VL53L1_PAD_I2C_HV_EXTSUP_CONFIG_REG: u16 = 0x002E;
pub const VL53L1_GPIO_HV_PAD_CTRL_REG: u16 = 0x002F;
pub const VL53L1_GPIO_STATUS_REG: u16 = 0x0031;
pub const VL53L1_INTERRUPT_CLEAR_REG: u16 = 0x0086;
pub const VL53L1_MODE_START_REG: u16 = 0x0087;
pub const VL53L1_RANGE_STATUS_REG: u16 = 0x0089;
pub const VL53L1_RANGE_MM_REG: u16 = 0x0096;
pub const VL53L1_MODEL_ID_REG: u16 = 0x010F;
pub const VL53L1_EXPECTED_MODEL_ID: u8 = 0xEA;
pub const VL53L1_START_RANGING: u8 = 0x40;

pub const VL53L1_DEFAULT_CONFIG: [u8; 88] = [
    0x01, /* 0x30 : set bit 4 to 0 for active high interrupt and 1 for active low */
    0x02, /* 0x31 : bit 1 = interrupt depending on the polarity */
    0x00, /* 0x32 */
    0x02, /* 0x33 */
    0x08, /* 0x34 */
    0x00, /* 0x35 */
    0x08, /* 0x36 */
    0x10, /* 0x37 */
    0x01, /* 0x38 */
    0x01, /* 0x39 */
    0x00, /* 0x3a */
    0x00, /* 0x3b */
    0x00, /* 0x3c */
    0x00, /* 0x3d */
    0xff, /* 0x3e */
    0x00, /* 0x3f */
    0x0F, /* 0x40 */
    0x00, /* 0x41 */
    0x00, /* 0x42 */
    0x00, /* 0x43 */
    0x00, /* 0x44 */
    0x00, /* 0x45 */
    0x20, /* 0x46 : interrupt configuration -> 0x20: New sample ready */
    0x0b, /* 0x47 */
    0x00, /* 0x48 */
    0x00, /* 0x49 */
    0x02, /* 0x4a */
    0x0a, /* 0x4b */
    0x21, /* 0x4c */
    0x00, /* 0x4d */
    0x00, /* 0x4e */
    0x05, /* 0x4f */
    0x00, /* 0x50 */
    0x00, /* 0x51 */
    0x00, /* 0x52 */
    0x00, /* 0x53 */
    0xc8, /* 0x54 */
    0x00, /* 0x55 */
    0x00, /* 0x56 */
    0x38, /* 0x57 */
    0xff, /* 0x58 */
    0x01, /* 0x59 */
    0x00, /* 0x5a */
    0x08, /* 0x5b */
    0x00, /* 0x5c */
    0x00, /* 0x5d */
    0x01, /* 0x5e */
    0xcc, /* 0x5f */
    0x0f, /* 0x60 */
    0x01, /* 0x61 */
    0xf1, /* 0x62 */
    0x0d, /* 0x63 */
    0x01, /* 0x64 : Sigma threshold MSB (90 mm default) */
    0x68, /* 0x65 : Sigma threshold LSB */
    0x00, /* 0x66 : Min count Rate MSB */
    0x80, /* 0x67 : Min count Rate LSB */
    0x08, /* 0x68 */
    0xb8, /* 0x69 */
    0x00, /* 0x6a */
    0x00, /* 0x6b */
    0x00, /* 0x6c : Intermeasurement period MSB */
    0x00, /* 0x6d */
    0x0f, /* 0x6e */
    0x89, /* 0x6f : Intermeasurement period LSB */
    0x00, /* 0x70 */
    0x00, /* 0x71 */
    0x00, /* 0x72 : distance threshold high MSB */
    0x00, /* 0x73 */
    0x00, /* 0x74 : distance threshold low MSB */
    0x00, /* 0x75 */
    0x00, /* 0x76 */
    0x01, /* 0x77 */
    0x0f, /* 0x78 */
    0x0d, /* 0x79 */
    0x0e, /* 0x7a */
    0x0e, /* 0x7b */
    0x00, /* 0x7c */
    0x00, /* 0x7d */
    0x02, /* 0x7e */
    0xc7, /* 0x7f : ROI center */
    0xff, /* 0x80 : XY ROI */
    0x9B, /* 0x81 */
    0x00, /* 0x82 */
    0x00, /* 0x83 */
    0x00, /* 0x84 */
    0x01, /* 0x85 */
    0x00, /* 0x86 : clear interrupt */
    0x00, /* 0x87 : start ranging */
];

/// Device settings; I2C timing and pins belong to the board layer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vl53l1Config {
    /// Existing seven-bit address; changing this does not program the device.
    pub address: u8,
    /// Maximum not-ready calibration polls. The scheduler determines elapsed time.
    pub calibration_max_polls: u16,
}

impl Default for Vl53l1Config {
    fn default() -> Self {
        Self {
            address: VL53L1_I2C_ADDRESS,
            calibration_max_polls: 50,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Vl53l1Sample {
    pub model_id: u8,
    pub boot_state: u8,
    pub gpio_status: u8,
    /// Raw hardware range status, not ST's translated API status.
    pub status: u8,
    /// Present only for a fresh, valid, successfully acknowledged measurement.
    pub distance_m: Option<f32>,
    pub raw_distance_mm: Option<u16>,
    pub data_ready: bool,
    pub calibrating: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Vl53l1Error {
    Transport,
    UnexpectedModelId(u8),
    NotBooted(u8),
    CalibrationTimeout,
}

#[derive(Clone, Copy)]
enum State {
    Uninitialized,
    Calibrating { polls_remaining: u16 },
    Ranging,
}

pub struct Vl53l1<I2C> {
    i2c: I2C,
    config: Vl53l1Config,
    state: State,
}

impl<I2C, E> sensors::Lidar for Vl53l1<I2C>
where
    I2C: Write<Error = E> + WriteRead<Error = E>,
{
    type Error = Vl53l1Error;

    /// The VL53L1X's limits. config/monoprop.toml has the range the vehicle may use.
    fn info(&self) -> sensors::LidarInfo {
        sensors::LidarInfo {
            model: "ST VL53L1X",
            min_range_m: 0.04,
            max_range_m: 4.0,
        }
    }

    fn read(&mut self, now_s: f64) -> Result<Option<sensors::LidarSample>, Vl53l1Error> {
        Ok(self.sample()?.distance_m.map(|range| sensors::LidarSample {
            measured_s: now_s,
            range_m: range.into(),
            sigma_m: None,
        }))
    }
}

impl<I2C, E> Vl53l1<I2C>
where
    I2C: Write<Error = E> + WriteRead<Error = E>,
{
    pub fn new(i2c: I2C, config: Vl53l1Config) -> Self {
        Self {
            i2c,
            config,
            state: State::Uninitialized,
        }
    }

    /// Select an already-addressed device. This does not write its address register.
    pub fn set_address(&mut self, address: u8) {
        self.config.address = address;
        self.state = State::Uninitialized;
    }

    /// Configure the device and begin calibration. Subsequent sample calls finish
    /// calibration one poll at a time so the scheduler can service commands.
    pub fn init(&mut self) -> Result<Vl53l1Sample, Vl53l1Error> {
        self.state = State::Uninitialized;
        let boot_state = self.read_u8(VL53L1_BOOT_STATE_REG)?;
        if boot_state & 0x01 == 0 {
            return Err(Vl53l1Error::NotBooted(boot_state));
        }
        let model_id = self.read_u8(VL53L1_MODEL_ID_REG)?;
        if model_id != VL53L1_EXPECTED_MODEL_ID {
            return Err(Vl53l1Error::UnexpectedModelId(model_id));
        }

        self.write_u8(VL53L1_PAD_I2C_HV_CONFIG_REG, 0x00)?;
        self.write_u8(VL53L1_GPIO_HV_PAD_CTRL_REG, 0x01)?;
        self.write_u8(VL53L1_PAD_I2C_HV_EXTSUP_CONFIG_REG, 0x01)?;
        for (index, &byte) in VL53L1_DEFAULT_CONFIG.iter().enumerate() {
            self.write_u8(0x0030 + index as u16, byte)?;
        }
        self.write_u8(VL53L1_MODE_START_REG, VL53L1_START_RANGING)?;
        self.state = State::Calibrating {
            polls_remaining: self.config.calibration_max_polls,
        };
        Ok(Vl53l1Sample {
            model_id,
            boot_state,
            calibrating: true,
            ..Vl53l1Sample::default()
        })
    }

    pub fn sample(&mut self) -> Result<Vl53l1Sample, Vl53l1Error> {
        let result = self.sample_inner();
        if result.is_err() {
            self.state = State::Uninitialized;
        }
        result
    }

    fn sample_inner(&mut self) -> Result<Vl53l1Sample, Vl53l1Error> {
        if matches!(self.state, State::Uninitialized) {
            return self.init();
        }
        let model_id = self.read_u8(VL53L1_MODEL_ID_REG)?;
        if model_id != VL53L1_EXPECTED_MODEL_ID {
            return Err(Vl53l1Error::UnexpectedModelId(model_id));
        }
        let boot_state = self.read_u8(VL53L1_BOOT_STATE_REG)?;
        if boot_state & 0x01 == 0 {
            return Err(Vl53l1Error::NotBooted(boot_state));
        }
        let gpio_status = self.read_u8(VL53L1_GPIO_STATUS_REG)?;
        // Configuration byte 0x0030 = 0x01 selects an active-high interrupt.
        let ready = gpio_status & 0x01 != 0;
        let mut sample = Vl53l1Sample {
            model_id,
            boot_state,
            gpio_status,
            ..Vl53l1Sample::default()
        };

        if let State::Calibrating { polls_remaining } = self.state {
            sample.calibrating = true;
            if ready {
                self.write_u8(VL53L1_INTERRUPT_CLEAR_REG, 0x01)?;
                self.write_u8(VL53L1_MODE_START_REG, 0x00)?;
                self.write_u8(VL53L1_VHV_CONFIG_TIMEOUT_REG, 0x09)?;
                self.write_u8(VL53L1_VHV_CONFIG_INIT_REG, 0x00)?;
                self.write_u8(VL53L1_INTERRUPT_CLEAR_REG, 0x01)?;
                self.write_u8(VL53L1_MODE_START_REG, VL53L1_START_RANGING)?;
                self.state = State::Ranging;
                sample.calibrating = false;
            } else if polls_remaining <= 1 {
                return Err(Vl53l1Error::CalibrationTimeout);
            } else {
                self.state = State::Calibrating {
                    polls_remaining: polls_remaining - 1,
                };
            }
            // The calibration conversion is never an estimator measurement.
            return Ok(sample);
        }

        if ready {
            sample.status = self.read_u8(VL53L1_RANGE_STATUS_REG)? & 0x1F;
            let mm = self.read_u16(VL53L1_RANGE_MM_REG)?;
            self.write_u8(VL53L1_INTERRUPT_CLEAR_REG, 0x01)?;
            sample.data_ready = true;
            sample.raw_distance_mm = Some(mm);
            if sample.status == 9 && mm > 0 && mm < 65_000 {
                sample.distance_m = Some(mm as f32 * 1.0e-3);
            }
        }
        Ok(sample)
    }

    /// Probe by model ID, not an empty write or an arbitrary device's ACK.
    pub fn probe_address(&mut self, address: u8) -> Result<(), Vl53l1Error> {
        let mut response = [0];
        self.i2c
            .write_read(address, &VL53L1_MODEL_ID_REG.to_be_bytes(), &mut response)
            .map_err(|_| Vl53l1Error::Transport)?;
        if response[0] != VL53L1_EXPECTED_MODEL_ID {
            return Err(Vl53l1Error::UnexpectedModelId(response[0]));
        }
        Ok(())
    }

    pub fn config(&self) -> Vl53l1Config {
        self.config
    }

    pub fn bus(&self) -> &I2C {
        &self.i2c
    }

    /// Borrow for board recovery. The next sample reinitializes the device.
    pub fn bus_mut(&mut self) -> &mut I2C {
        self.state = State::Uninitialized;
        &mut self.i2c
    }

    pub fn release(self) -> I2C {
        self.i2c
    }

    fn read_u8(&mut self, register: u16) -> Result<u8, Vl53l1Error> {
        let mut response = [0];
        self.i2c
            .write_read(self.config.address, &register.to_be_bytes(), &mut response)
            .map_err(|_| Vl53l1Error::Transport)?;
        Ok(response[0])
    }

    fn read_u16(&mut self, register: u16) -> Result<u16, Vl53l1Error> {
        let mut response = [0; 2];
        self.i2c
            .write_read(self.config.address, &register.to_be_bytes(), &mut response)
            .map_err(|_| Vl53l1Error::Transport)?;
        Ok(u16::from_be_bytes(response))
    }

    fn write_u8(&mut self, register: u16, value: u8) -> Result<(), Vl53l1Error> {
        let [high, low] = register.to_be_bytes();
        self.i2c
            .write(self.config.address, &[high, low, value])
            .map_err(|_| Vl53l1Error::Transport)
    }
}

#[cfg(test)]
mod tests;
