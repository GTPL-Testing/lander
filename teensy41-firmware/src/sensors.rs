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
    pub status: u8,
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

    pub fn set_address(&mut self, address: u8) {
        self.address = address;
        self.initialized = false;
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

        // IO configuration (2.8V IO default)
        self.write_u8(VL53L1_PAD_I2C_HV_CONFIG_REG, 0x00)
            .map_err(|_| Vl53l1Error::Transport)?;
        self.write_u8(VL53L1_GPIO_HV_PAD_CTRL_REG, 0x01)
            .map_err(|_| Vl53l1Error::Transport)?;
        self.write_u8(VL53L1_PAD_I2C_HV_EXTSUP_CONFIG_REG, 0x01)
            .map_err(|_| Vl53l1Error::Transport)?;

        // Write 88-byte default configuration (0x0030..=0x0087)
        for (idx, &byte) in VL53L1_DEFAULT_CONFIG.iter().enumerate() {
            self.write_u8(0x0030 + idx as u16, byte)
                .map_err(|_| Vl53l1Error::Transport)?;
        }

        // VHV calibration cycle: start ranging, wait for first data ready
        self.write_u8(VL53L1_MODE_START_REG, VL53L1_START_RANGING)
            .map_err(|_| Vl53l1Error::Transport)?;

        // Wait up to ~100ms for data ready (active high interrupt: bit 0 != 0)
        for _ in 0..500 {
            if let Ok(gpio) = self.read_u8(VL53L1_GPIO_STATUS_REG) {
                if gpio & 0x01 != 0 {
                    break;
                }
            }
            for _ in 0..10_000 {
                core::hint::spin_loop();
            }
        }

        let _ = self.write_u8(VL53L1_INTERRUPT_CLEAR_REG, 0x01);
        let _ = self.write_u8(VL53L1_MODE_START_REG, 0x00);

        self.write_u8(VL53L1_VHV_CONFIG_TIMEOUT_REG, 0x09)
            .map_err(|_| Vl53l1Error::Transport)?;
        self.write_u8(VL53L1_VHV_CONFIG_INIT_REG, 0x00)
            .map_err(|_| Vl53l1Error::Transport)?;

        // Start continuous ranging
        let _ = self.write_u8(VL53L1_INTERRUPT_CLEAR_REG, 0x01);
        self.write_u8(VL53L1_MODE_START_REG, VL53L1_START_RANGING)
            .map_err(|_| Vl53l1Error::Transport)?;

        self.initialized = true;

        Ok(Vl53l1Sample {
            model_id,
            boot_state,
            gpio_status: 0,
            status: 0,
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
        let data_ready = gpio_status & 0x01 != 0;

        let status = self.read_u8(VL53L1_RANGE_STATUS_REG).unwrap_or(0) & 0x1F;
        let raw_distance_mm = self.read_u16(VL53L1_RANGE_MM_REG).ok();

        if data_ready {
            let _ = self.write_u8(VL53L1_INTERRUPT_CLEAR_REG, 0x01);
        }

        let distance_m = match raw_distance_mm {
            Some(mm) if mm > 0 && mm < 65000 => Some(mm as f32 * 1.0e-3),
            _ => None,
        };

        Ok(Vl53l1Sample {
            model_id,
            boot_state,
            gpio_status,
            status,
            distance_m,
            raw_distance_mm,
            data_ready,
        })
    }


    pub fn probe_address(&mut self, address: u8) -> Result<(), Vl53l1Error> {
        let mut rx = [0u8; 1];
        self.i2c
            .write_read(address, &VL53L1_MODEL_ID_REG.to_be_bytes(), &mut rx)
            .map_err(|_| Vl53l1Error::Transport)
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
