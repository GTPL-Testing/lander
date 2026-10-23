//! Sensor-suite adapters that assemble the existing control-loop SensorData.
//!
//! Drivers own their buses; scheduling and sample retention stay in this layer.

use embedded_hal::blocking::i2c::{Write as I2cWrite, WriteRead};
use embedded_hal::blocking::spi::{Transfer, Write as SpiWrite};
use monoprop_common::{ImuData, SensorData};

use super::{Bmi323, Bmi323Config, Bmi323Sample, Vl53l1, Vl53l1Config};

pub trait SensorSuite {
    fn init(&mut self) {}
    fn read(&mut self, now_s: f32) -> SensorData;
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
        Self::from_driver(Bmi323::new(spi, Bmi323Config::default()))
    }

    /// Assemble the suite with an explicitly configured driver.
    pub fn from_driver(imu: Bmi323<SPI>) -> Self {
        Self {
            imu,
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

pub struct MonopropSensors<SPI, I2C> {
    imu: Bmi323<SPI>,
    lidar: Vl53l1<I2C>,
    last_imu: Option<ImuData>,
}

impl<SPI, I2C, ESpi, EI2c> MonopropSensors<SPI, I2C>
where
    SPI: Transfer<u8, Error = ESpi> + SpiWrite<u8, Error = ESpi>,
    I2C: I2cWrite<Error = EI2c> + WriteRead<Error = EI2c>,
{
    pub fn new(spi: SPI, i2c: I2C) -> Self {
        Self::from_drivers(
            Bmi323::new(spi, Bmi323Config::default()),
            Vl53l1::new(i2c, Vl53l1Config::default()),
        )
    }

    /// Assemble the existing control-loop adapter from independently configured drivers.
    pub fn from_drivers(imu: Bmi323<SPI>, lidar: Vl53l1<I2C>) -> Self {
        Self {
            imu,
            lidar,
            last_imu: None,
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
        let _ = self.lidar.init();
    }

    fn read(&mut self, now_s: f32) -> SensorData {
        let imu_data = match self.imu.sample() {
            Ok(sample) => {
                self.last_imu = Some(sample.imu);
                Some(sample.imu)
            }
            Err(_) => self.last_imu,
        };

        // A repeated cached range would be fused again as a new observation.
        let lidar_range_m = self
            .lidar
            .sample()
            .ok()
            .and_then(|sample| sample.distance_m);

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
