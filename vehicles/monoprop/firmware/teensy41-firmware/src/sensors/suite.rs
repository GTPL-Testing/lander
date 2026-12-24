//! Sensor-suite adapters that assemble the existing control-loop SensorData.
//!
//! Drivers own their buses; this layer timestamps only fresh observations.

use embedded_hal::blocking::i2c::{Write as I2cWrite, WriteRead};
use embedded_hal::blocking::spi::{Transfer, Write as SpiWrite};
use monoprop_common::{ImuData, SensorData};
use sensors::Lidar;

use super::{Bmi323, Bmi323Config, Bmi323Sample, Vl53l1, Vl53l1Config, Vl53l1Error};

pub trait SensorSuite {
    fn init(&mut self) {}
    fn read(&mut self, now_us: u64) -> SensorData;
}

pub struct Bmi323Sensors<SPI> {
    imu: Bmi323<SPI>,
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
        let _ = self.imu.init();
    }

    fn read(&mut self, now_us: u64) -> SensorData {
        self.last_sample = self.imu.sample().ok();
        let imu_data = self
            .last_sample
            .filter(|sample| sample.ready)
            .map(|sample| sample.imu);

        SensorData {
            timestamp_us: now_us,
            imu_data,
            gps_data: None,
            gps_velocity_mps: None,
            lidar_range_m: None,
            chamber_pressure_pa: None,
            tank_pressure_pa: None,
        }
    }
}

pub struct MonopropSensors<SPI, I2C> {
    imu: Bmi323<SPI>,
    lidar: Vl53l1<I2C>,
    lidar_enabled: bool,
    last_lidar_range_m: Option<f32>,
    recover_lidar_bus: Option<fn(&mut I2C)>,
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
            lidar_enabled: true,
            last_lidar_range_m: None,
            recover_lidar_bus: None,
        }
    }

    /// Select board-specific controller recovery without tying generic drivers to Teensy registers.
    pub fn set_lidar_recovery(&mut self, recover: fn(&mut I2C)) {
        self.recover_lidar_bus = Some(recover);
    }

    /// Configure before init; disabled LiDAR performs no bus transactions or recovery.
    /// The board also holds XSHUT low while disabled.
    pub fn set_lidar_enabled(&mut self, enabled: bool) {
        self.lidar_enabled = enabled;
        self.last_lidar_range_m = None;
    }

    /// Last valid range for diagnostics only; it is never replayed into SensorData.
    pub fn last_lidar_range_m(&self) -> Option<f32> {
        self.last_lidar_range_m
    }

    fn recover_lidar(&mut self) {
        if let Some(recover) = self.recover_lidar_bus {
            recover(self.lidar.bus_mut());
        }
    }
}

impl<SPI, I2C, ESpi, EI2c> SensorSuite for MonopropSensors<SPI, I2C>
where
    SPI: Transfer<u8, Error = ESpi> + SpiWrite<u8, Error = ESpi>,
    I2C: I2cWrite<Error = EI2c> + WriteRead<Error = EI2c>,
{
    fn init(&mut self) {
        let _ = self.imu.init();
        if self.lidar_enabled && matches!(self.lidar.init(), Err(Vl53l1Error::Transport)) {
            self.recover_lidar();
            let _ = self.lidar.init();
        }
    }

    fn read(&mut self, now_us: u64) -> SensorData {
        let imu_data = self
            .imu
            .sample()
            .ok()
            .filter(|sample| sample.ready)
            .map(|sample| sample.imu);

        // A repeated cached range would be fused again as a new observation.
        let lidar_range_m = if !self.lidar_enabled {
            None
        } else {
            match self.lidar.read(now_us as f64 * 1e-6) {
                Ok(sample) => {
                    let range_m = sample.map(|s| s.range_m as f32);
                    self.last_lidar_range_m = range_m.or(self.last_lidar_range_m);
                    range_m
                }
                Err(Vl53l1Error::Transport) => {
                    self.recover_lidar();
                    None
                }
                Err(_) => None,
            }
        };

        SensorData {
            timestamp_us: now_us,
            imu_data,
            gps_data: None,
            gps_velocity_mps: None,
            lidar_range_m,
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
    fn read(&mut self, now_us: u64) -> SensorData {
        self.ticks = self.ticks.wrapping_add(1);
        let gps_due = self.ticks.is_multiple_of(20);

        SensorData {
            timestamp_us: now_us,
            imu_data: Some(ImuData {
                accel_mps2: [0.0, 0.0, 9.80665],
                gyro_rps: [0.0, 0.0, 0.0],
                mag_ut: [15.0, 0.0, 40.0],
            }),
            gps_data: gps_due.then_some([0.0, 0.0, 0.0]),
            gps_velocity_mps: gps_due.then_some([0.0, 0.0, 0.0]),
            lidar_range_m: Some(0.0),
            chamber_pressure_pa: None,
            tank_pressure_pa: None,
        }
    }
}

#[cfg(test)]
#[path = "suite_tests.rs"]
mod tests;
