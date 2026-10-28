extern crate std;
use super::super::{
    BMI323_ACC_CONF_REG, BMI323_ACCEL_X_REG, BMI323_CHIP_ID, BMI323_CHIP_ID_REG,
    BMI323_GYRO_CONF_REG, BMI323_GYRO_X_REG, BMI323_SPI_READ_BIT, BMI323_STATUS_REG,
    BMI323_TEMP_REG, VL53L1_BOOT_STATE_REG, VL53L1_EXPECTED_MODEL_ID, VL53L1_MODEL_ID_REG,
};
use super::*;
use std::collections::VecDeque;

#[derive(Default)]
struct ScriptedSpi {
    reads: VecDeque<Result<(u8, u16), ()>>,
}

impl ScriptedSpi {
    fn read(&mut self, register: u8, value: u16) {
        self.reads.push_back(Ok((register, value)));
    }

    fn status(&mut self, status: u16) {
        self.read(BMI323_CHIP_ID_REG, BMI323_CHIP_ID as u16);
        self.read(BMI323_STATUS_REG, status);
    }

    fn sample(&mut self, valid: bool) {
        self.status((1 << 7) | (1 << 6));
        for (register, value) in [
            (BMI323_ACCEL_X_REG, if valid { 0 } else { 0x8000 }),
            (BMI323_ACCEL_X_REG + 1, 0),
            (BMI323_ACCEL_X_REG + 2, 4096),
            (BMI323_GYRO_X_REG, 0),
            (BMI323_GYRO_X_REG + 1, 0),
            (BMI323_GYRO_X_REG + 2, 0),
            (BMI323_TEMP_REG, 0),
        ] {
            self.read(register, value);
        }
    }

    fn outage_sequence() -> Self {
        let mut spi = Self::default();
        // Initialize through the public driver API after the module split.
        spi.read(BMI323_CHIP_ID_REG, BMI323_CHIP_ID as u16);
        spi.read(BMI323_CHIP_ID_REG, BMI323_CHIP_ID as u16);
        spi.sample(true);
        // These polls must not consume the axis registers: doing so would
        // clear the ready flag before the other half of the sample arrives.
        spi.status(0);
        spi.status(1 << 7);
        spi.status(1 << 6);
        spi.sample(false);
        spi.reads.push_back(Err(()));
        // A disconnected SPI device can return all ones without a bus error.
        spi.read(BMI323_CHIP_ID_REG, 0xffff);
        spi.sample(true);
        spi
    }
}

impl Transfer<u8> for ScriptedSpi {
    type Error = ();

    fn transfer<'w>(&mut self, words: &'w mut [u8]) -> Result<&'w [u8], Self::Error> {
        let (register, value) = self.reads.pop_front().expect("unexpected SPI read")?;
        assert_eq!(words, &[register | BMI323_SPI_READ_BIT, 0, 0, 0]);
        words[2..4].copy_from_slice(&value.to_le_bytes());
        Ok(words)
    }
}

impl SpiWrite<u8> for ScriptedSpi {
    type Error = ();
    fn write(&mut self, words: &[u8]) -> Result<(), Self::Error> {
        assert!(
            words == [BMI323_ACC_CONF_REG, 0xa8, 0x70]
                || words == [BMI323_GYRO_CONF_REG, 0xc8, 0x70]
        );
        Ok(())
    }
}

struct IdleLidar;
impl I2cWrite for IdleLidar {
    type Error = ();
    fn write(&mut self, _address: u8, _bytes: &[u8]) -> Result<(), Self::Error> {
        Ok(())
    }
}
impl WriteRead for IdleLidar {
    type Error = ();
    fn write_read(
        &mut self,
        _address: u8,
        bytes: &[u8],
        buffer: &mut [u8],
    ) -> Result<(), Self::Error> {
        buffer.fill(0); // No new LiDAR measurement.
        if bytes == VL53L1_MODEL_ID_REG.to_be_bytes() {
            buffer[0] = VL53L1_EXPECTED_MODEL_ID;
        } else if bytes == VL53L1_BOOT_STATE_REG.to_be_bytes() {
            buffer[0] = 1;
        }
        Ok(())
    }
}

fn assert_fresh_samples_only(sensors: &mut impl SensorSuite) {
    let first = sensors.read(1_000_000);
    assert_eq!(first.timestamp_us, 1_000_000);
    assert!((first.imu_data.unwrap().accel_mps2[2] - 9.80665).abs() < 0.0001);
    for tick in 1..=6 {
        assert!(sensors.read(1_000_000 + tick * 10_000).imu_data.is_none());
    }
    assert!(sensors.read(1_070_000).imu_data.is_some());
}

#[test]
fn imu_only_suite_does_not_replay_samples_after_faults_or_no_data() {
    let mut sensors = Bmi323Sensors::new(ScriptedSpi::outage_sequence());
    sensors.init();
    assert_fresh_samples_only(&mut sensors);
}

#[test]
fn flight_sensor_suite_does_not_replay_samples_after_faults_or_no_data() {
    let mut sensors = MonopropSensors::new(ScriptedSpi::outage_sequence(), IdleLidar);
    sensors.init();
    assert_fresh_samples_only(&mut sensors);
}

struct DisabledLidar;
impl I2cWrite for DisabledLidar {
    type Error = ();
    fn write(&mut self, _: u8, _: &[u8]) -> Result<(), Self::Error> {
        panic!("disabled LiDAR must not write I2C");
    }
}
impl WriteRead for DisabledLidar {
    type Error = ();
    fn write_read(&mut self, _: u8, _: &[u8], _: &mut [u8]) -> Result<(), Self::Error> {
        panic!("disabled LiDAR must not read I2C");
    }
}

#[test]
fn disabled_lidar_never_accesses_bus_and_keeps_imu_running() {
    let mut sensors = MonopropSensors::new(ScriptedSpi::outage_sequence(), DisabledLidar);
    sensors.set_lidar_enabled(false);
    sensors.set_lidar_recovery(|_| panic!("disabled LiDAR must not recover I2C"));
    sensors.init();
    for tick in 0..=7 {
        let data = sensors.read(1_000_000 + tick * 10_000);
        assert_eq!(data.imu_data.is_some(), tick == 0 || tick == 7);
        assert_eq!(data.lidar_range_m, None);
    }
    assert_eq!(sensors.last_lidar_range_m(), None);
}
