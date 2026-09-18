use embedded_hal::blocking::i2c::{Write as I2cWrite, WriteRead};
use embedded_hal::blocking::spi::{Transfer, Write as SpiWrite};
use embedded_hal::spi::MODE_0;
use monoprop_common::{ImuData, SensorData};
use teensy4_bsp as bsp;

use bsp::board;
use bsp::hal::lpspi::SamplePoint;
use bsp::pins::common::{P0, P1, P24, P25, P26, P27};

pub const MONOPROP_IMU_SPI_BAUD_HZ: u32 = 100_000;
pub const MONOPROP_LIDAR_I2C_ADDRESS: u8 = 0x29;
pub const BMI323_CHIP_ID_REG: u8 = 0x00;
pub const BMI323_STATUS_REG: u8 = 0x02;
pub const BMI323_ACCEL_X_REG: u8 = 0x03;
pub const BMI323_GYRO_X_REG: u8 = 0x06;
pub const BMI323_TEMP_REG: u8 = 0x09;
pub const BMI323_ACC_CONF_REG: u8 = 0x20;
pub const BMI323_GYRO_CONF_REG: u8 = 0x21;
pub const BMI323_CHIP_ID: u8 = 0x43;
pub const BMI323_SPI_READ_BIT: u8 = 0x80;
pub const VL53L1_BOOT_STATE_REG: u16 = 0x0006;
pub const VL53L1_MODEL_ID_REG: u16 = 0x010F;
pub const VL53L1_GPIO_STATUS_REG: u16 = 0x0031;
pub const VL53L1_INTERRUPT_CLEAR_REG: u16 = 0x0086;
pub const VL53L1_MODE_START_REG: u16 = 0x0087;
pub const VL53L1_RANGE_MM_REG: u16 = 0x0096;
pub const VL53L1_EXPECTED_MODEL_ID: u8 = 0xEA;
pub const VL53L1_START_RANGING: u8 = 0x40;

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
const GYRO_LSB_TO_RPS: f32 =
    (BMI323_GYRO_RANGE_DPS * core::f32::consts::PI / 180.0) / 32768.0;
const TEMP_LSB_TO_C: f32 = 1.0 / 512.0;
const TEMP_OFFSET_C: f32 = 23.0;

pub type MonopropImuSpi = board::Lpspi3<P1, P0>;
pub type MonopropLidarI2c = bsp::hal::lpi2c::Lpi2c<bsp::hal::lpi2c::Pins<P24, P25>, 4>;

pub trait SensorSuite {
    fn init(&mut self) {}
    fn read(&mut self, now_s: f32) -> SensorData;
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

#[derive(Clone, Copy, Debug)]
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

pub struct Bmi323<SPI> {
    spi: SPI,
    config: Bmi323Config,
    initialized: bool,
}

impl<SPI, E> Bmi323<SPI>
where
    SPI: Transfer<u8, Error = E> + SpiWrite<u8, Error = E>,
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
            self.read_word(BMI323_ACCEL_X_REG).map_err(|_| Bmi323Error::Transport)? as i16,
            self.read_word(BMI323_ACCEL_X_REG + 1)
                .map_err(|_| Bmi323Error::Transport)? as i16,
            self.read_word(BMI323_ACCEL_X_REG + 2)
                .map_err(|_| Bmi323Error::Transport)? as i16,
        ];
        let raw_gyro = [
            self.read_word(BMI323_GYRO_X_REG).map_err(|_| Bmi323Error::Transport)? as i16,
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

pub struct Bmi323Sensors<SPI> {
    imu: Bmi323<SPI>,
    last_imu: Option<ImuData>,
    last_sample: Option<Bmi323Sample>,
}

impl<SPI, E> Bmi323Sensors<SPI>
where
    SPI: Transfer<u8, Error = E> + SpiWrite<u8, Error = E>,
{
    pub fn new(spi: SPI) -> Self {
        Self {
            imu: Bmi323::new(spi, Bmi323Config::default()),
            last_imu: None,
            last_sample: None,
        }
    }

    pub fn latest_sample(&self) -> Option<Bmi323Sample> {
        self.last_sample
    }
}

impl<SPI, E> SensorSuite for Bmi323Sensors<SPI>
where
    SPI: Transfer<u8, Error = E> + SpiWrite<u8, Error = E>,
{
    fn init(&mut self) {
        if let Ok(sample) = self.imu.sample() {
            self.last_imu = Some(sample.imu);
            self.last_sample = Some(sample);
        }
    }

    fn read(&mut self, now_s: f32) -> SensorData {
        let imu_data = match self.imu.sample() {
            Ok(sample) => {
                self.last_imu = Some(sample.imu);
                self.last_sample = Some(sample);
                Some(sample.imu)
            }
            Err(_) => self.last_imu,
        };

        SensorData {
            timestamp_s: now_s,
            imu_data,
            gps_data: None,
            gps_velocity_mps: None,
            lidar_range_m: None,
            uwb_data: None,
            chamber_pressure_pa: None,
            tank_pressure_pa: None,
        }
    }
}

pub fn monoprop_bmi323_spi(
    lpspi3: bsp::ral::lpspi::Instance<3>,
    p26: P26,
    p1: P1,
    p27: P27,
    p0: P0,
) -> MonopropImuSpi {
    let mut spi: MonopropImuSpi = board::lpspi(
        lpspi3,
        board::LpspiPins {
            sdo: p26,
            sdi: p1,
            sck: p27,
            pcs0: p0,
        },
        MONOPROP_IMU_SPI_BAUD_HZ,
    );
    spi.set_mode(MODE_0);
    spi.disabled(|spi| {
        spi.set_sample_point(SamplePoint::Edge);
    });
    spi
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Vl53l1Sample {
    pub model_id: u8,
    pub boot_state: u8,
    pub gpio_status: u8,
    pub distance_m: Option<f32>,
    pub raw_distance_mm: Option<u16>,
    pub data_ready: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Vl53l1Error {
    Transport,
    UnexpectedModelId(u8),
    NotBooted(u8),
}

pub struct Vl53l1<I2C> {
    i2c: I2C,
    address: u8,
    initialized: bool,
}

impl<I2C, E> Vl53l1<I2C>
where
    I2C: I2cWrite<Error = E> + WriteRead<Error = E>,
{
    pub fn new(i2c: I2C, address: u8) -> Self {
        Self {
            i2c,
            address,
            initialized: false,
        }
    }

    pub fn init(&mut self) -> Result<Vl53l1Sample, Vl53l1Error> {
        let boot_state = self
            .read_u8(VL53L1_BOOT_STATE_REG)
            .map_err(|_| Vl53l1Error::Transport)?;
        if boot_state & 0x01 == 0 {
            return Err(Vl53l1Error::NotBooted(boot_state));
        }

        let model_id = self
            .read_u8(VL53L1_MODEL_ID_REG)
            .map_err(|_| Vl53l1Error::Transport)?;
        if model_id != VL53L1_EXPECTED_MODEL_ID {
            return Err(Vl53l1Error::UnexpectedModelId(model_id));
        }

        self.write_u8(VL53L1_MODE_START_REG, VL53L1_START_RANGING)
            .map_err(|_| Vl53l1Error::Transport)?;
        self.initialized = true;

        Ok(Vl53l1Sample {
            model_id,
            boot_state,
            gpio_status: 0,
            distance_m: None,
            raw_distance_mm: None,
            data_ready: false,
        })
    }

    pub fn sample(&mut self) -> Result<Vl53l1Sample, Vl53l1Error> {
        if !self.initialized {
            let _ = self.init()?;
        }

        let model_id = self
            .read_u8(VL53L1_MODEL_ID_REG)
            .map_err(|_| Vl53l1Error::Transport)?;
        if model_id != VL53L1_EXPECTED_MODEL_ID {
            return Err(Vl53l1Error::UnexpectedModelId(model_id));
        }

        let boot_state = self
            .read_u8(VL53L1_BOOT_STATE_REG)
            .map_err(|_| Vl53l1Error::Transport)?;
        let gpio_status = self
            .read_u8(VL53L1_GPIO_STATUS_REG)
            .map_err(|_| Vl53l1Error::Transport)?;
        let data_ready = gpio_status & 0x01 == 0;

        let (raw_distance_mm, distance_m) = if data_ready {
            let distance_mm = self
                .read_u16(VL53L1_RANGE_MM_REG)
                .map_err(|_| Vl53l1Error::Transport)?;
            let _ = self.write_u8(VL53L1_INTERRUPT_CLEAR_REG, 0x01);
            (Some(distance_mm), Some(distance_mm as f32 * 1.0e-3))
        } else {
            (None, None)
        };

        Ok(Vl53l1Sample {
            model_id,
            boot_state,
            gpio_status,
            distance_m,
            raw_distance_mm,
            data_ready,
        })
    }

    pub fn probe_address(&mut self, address: u8) -> Result<(), Vl53l1Error> {
        self.i2c.write(address, &[]).map_err(|_| Vl53l1Error::Transport)
    }

    fn read_u8(&mut self, register: u16) -> Result<u8, E> {
        let mut rx = [0u8; 1];
        self.i2c
            .write_read(self.address, &register.to_be_bytes(), &mut rx)?;
        Ok(rx[0])
    }

    fn read_u16(&mut self, register: u16) -> Result<u16, E> {
        let mut rx = [0u8; 2];
        self.i2c
            .write_read(self.address, &register.to_be_bytes(), &mut rx)?;
        Ok(u16::from_be_bytes(rx))
    }

    fn write_u8(&mut self, register: u16, value: u8) -> Result<(), E> {
        let reg = register.to_be_bytes();
        self.i2c.write(self.address, &[reg[0], reg[1], value])
    }
}

pub struct MonopropSensors<SPI, I2C> {
    imu: Bmi323<SPI>,
    lidar: Vl53l1<I2C>,
    last_imu: Option<ImuData>,
    last_lidar_range_m: Option<f32>,
}

impl<SPI, I2C, ESpi, EI2c> MonopropSensors<SPI, I2C>
where
    SPI: Transfer<u8, Error = ESpi> + SpiWrite<u8, Error = ESpi>,
    I2C: I2cWrite<Error = EI2c> + WriteRead<Error = EI2c>,
{
    pub fn new(spi: SPI, i2c: I2C) -> Self {
        Self {
            imu: Bmi323::new(spi, Bmi323Config::default()),
            lidar: Vl53l1::new(i2c, MONOPROP_LIDAR_I2C_ADDRESS),
            last_imu: None,
            last_lidar_range_m: None,
        }
    }
}

impl<SPI, I2C, ESpi, EI2c> SensorSuite for MonopropSensors<SPI, I2C>
where
    SPI: Transfer<u8, Error = ESpi> + SpiWrite<u8, Error = ESpi>,
    I2C: I2cWrite<Error = EI2c> + WriteRead<Error = EI2c>,
{
    fn init(&mut self) {
        if let Ok(sample) = self.imu.sample() {
            self.last_imu = Some(sample.imu);
        }
        if let Ok(sample) = self.lidar.init() {
            self.last_lidar_range_m = sample.distance_m;
        }
    }

    fn read(&mut self, now_s: f32) -> SensorData {
        let imu_data = match self.imu.sample() {
            Ok(sample) => {
                self.last_imu = Some(sample.imu);
                Some(sample.imu)
            }
            Err(_) => self.last_imu,
        };

        let lidar_range_m = match self.lidar.sample() {
            Ok(sample) => {
                if let Some(distance_m) = sample.distance_m {
                    self.last_lidar_range_m = Some(distance_m);
                }
                self.last_lidar_range_m
            }
            Err(_) => self.last_lidar_range_m,
        };

        SensorData {
            timestamp_s: now_s,
            imu_data,
            gps_data: None,
            gps_velocity_mps: None,
            lidar_range_m,
            uwb_data: None,
            chamber_pressure_pa: None,
            tank_pressure_pa: None,
        }
    }
}

pub fn monoprop_vl53l1_i2c(
    lpi2c4: bsp::ral::lpi2c::Instance<4>,
    p24: P24,
    p25: P25,
) -> MonopropLidarI2c {
    monoprop_vl53l1_i2c_with_speed(lpi2c4, p24, p25, board::Lpi2cClockSpeed::KHz100)
}

pub fn monoprop_vl53l1_i2c_with_speed(
    lpi2c4: bsp::ral::lpi2c::Instance<4>,
    p24: P24,
    p25: P25,
    clock_speed: board::Lpi2cClockSpeed,
) -> MonopropLidarI2c {
    board::lpi2c(lpi2c4, p24, p25, clock_speed)
}

#[derive(Default)]
pub struct NullSensors {
    ticks: u32,
}

impl SensorSuite for NullSensors {
    fn read(&mut self, now_s: f32) -> SensorData {
        self.ticks = self.ticks.wrapping_add(1);
        let gps_due = self.ticks.is_multiple_of(20);

        SensorData {
            timestamp_s: now_s,
            imu_data: Some(ImuData {
                accel_mps2: [0.0, 0.0, 9.80665],
                gyro_rps: [0.0, 0.0, 0.0],
                mag_ut: [15.0, 0.0, 40.0],
            }),
            gps_data: gps_due.then_some([0.0, 0.0, 0.0]),
            gps_velocity_mps: gps_due.then_some([0.0, 0.0, 0.0]),
            lidar_range_m: Some(0.0),
            uwb_data: None,
            chamber_pressure_pa: None,
            tank_pressure_pa: None,
        }
    }
}
