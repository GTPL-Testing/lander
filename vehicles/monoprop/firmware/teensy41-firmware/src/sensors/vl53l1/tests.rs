extern crate std;

use super::*;
use std::{collections::VecDeque, vec::Vec};

#[derive(Debug)]
enum Step {
    Read(u16, &'static [u8]),
    Write(u16, u8),
    ReadError(u16),
    WriteError(u16, u8),
}

struct MockI2c {
    address: u8,
    steps: VecDeque<Step>,
}

impl MockI2c {
    fn new(steps: impl IntoIterator<Item = Step>) -> Self {
        Self {
            address: 0x29,
            steps: steps.into_iter().collect(),
        }
    }

    fn done(self) {
        assert!(self.steps.is_empty(), "unconsumed I2C operations");
    }
}

impl Write for MockI2c {
    type Error = ();

    fn write(&mut self, address: u8, bytes: &[u8]) -> Result<(), ()> {
        assert_eq!(address, self.address);
        match self.steps.pop_front().expect("unexpected write") {
            Step::Write(register, value) => {
                let [hi, lo] = register.to_be_bytes();
                assert_eq!(bytes, &[hi, lo, value]);
                Ok(())
            }
            Step::WriteError(register, value) => {
                let [hi, lo] = register.to_be_bytes();
                assert_eq!(bytes, &[hi, lo, value]);
                Err(())
            }
            other => panic!("expected write, got {other:?}"),
        }
    }
}

impl WriteRead for MockI2c {
    type Error = ();

    fn write_read(&mut self, address: u8, bytes: &[u8], buffer: &mut [u8]) -> Result<(), ()> {
        assert_eq!(address, self.address);
        match self.steps.pop_front().expect("unexpected read") {
            Step::Read(register, response) => {
                assert_eq!(bytes, register.to_be_bytes());
                assert_eq!(buffer.len(), response.len());
                buffer.copy_from_slice(response);
                Ok(())
            }
            Step::ReadError(register) => {
                assert_eq!(bytes, register.to_be_bytes());
                Err(())
            }
            other => panic!("expected read, got {other:?}"),
        }
    }
}

fn snapshot(gpio: &'static [u8]) -> Vec<Step> {
    Vec::from([
        Step::Read(0x010F, &[0xEA]),
        Step::Read(0x0006, &[0x01]),
        Step::Read(0x0031, gpio),
    ])
}

fn valid_measurement() -> Vec<Step> {
    let mut steps = snapshot(&[0x01]);
    steps.extend([
        Step::Read(0x0089, &[0x09]),
        Step::Read(0x0096, &[0x07, 0xD0]),
        Step::Write(0x0086, 0x01),
    ]);
    steps
}

fn ranging(steps: impl IntoIterator<Item = Step>) -> Vl53l1<MockI2c> {
    let mut lidar = Vl53l1::new(MockI2c::new(steps), Vl53l1Config::default());
    lidar.state = State::Ranging;
    lidar
}

#[test]
fn configures_incoming_registers_then_calibrates_without_busy_waiting() {
    let mut steps = Vec::from([
        Step::Read(0x0006, &[0x01]),
        Step::Read(0x010F, &[0xEA]),
        Step::Write(0x002D, 0x00),
        Step::Write(0x002F, 0x01),
        Step::Write(0x002E, 0x01),
    ]);
    steps.extend(
        VL53L1_DEFAULT_CONFIG
            .iter()
            .enumerate()
            .map(|(i, value)| Step::Write(0x0030 + i as u16, *value)),
    );
    steps.push(Step::Write(0x0087, 0x40));
    steps.extend(snapshot(&[0x00]));
    steps.extend(snapshot(&[0x01]));
    steps.extend([
        Step::Write(0x0086, 0x01),
        Step::Write(0x0087, 0x00),
        Step::Write(0x0008, 0x09),
        Step::Write(0x000B, 0x00),
        Step::Write(0x0086, 0x01),
        Step::Write(0x0087, 0x40),
    ]);
    let mut lidar = Vl53l1::new(MockI2c::new(steps), Vl53l1Config::default());
    assert!(lidar.init().unwrap().calibrating);
    assert!(lidar.sample().unwrap().calibrating);
    let calibration = lidar.sample().unwrap();
    assert!(!calibration.calibrating);
    assert!(!calibration.data_ready);
    assert_eq!(calibration.distance_m, None);
    assert!(matches!(lidar.state, State::Ranging));
    lidar.release().done();
}

#[test]
fn calibration_timeout_is_a_bounded_number_of_scheduler_polls() {
    let mut steps = snapshot(&[0x00]);
    steps.extend(snapshot(&[0x00]));
    let mut lidar = Vl53l1::new(MockI2c::new(steps), Vl53l1Config::default());
    lidar.state = State::Calibrating { polls_remaining: 2 };
    assert!(lidar.sample().unwrap().calibrating);
    assert!(matches!(
        lidar.sample(),
        Err(Vl53l1Error::CalibrationTimeout)
    ));
    assert!(matches!(lidar.state, State::Uninitialized));
    lidar.release().done();
}

#[test]
fn not_ready_does_not_read_a_stale_range() {
    let mut lidar = ranging(snapshot(&[0x00]));
    let sample = lidar.sample().unwrap();
    assert!(!sample.data_ready);
    assert_eq!(sample.distance_m, None);
    assert_eq!(sample.raw_distance_mm, None);
    lidar.release().done();
}

#[test]
fn fresh_valid_range_is_big_endian_converted_to_meters_and_acknowledged() {
    let mut lidar = ranging(valid_measurement());
    let sample = lidar.sample().unwrap();
    assert!(sample.data_ready);
    assert_eq!(sample.status, 9);
    assert_eq!(sample.raw_distance_mm, Some(2_000));
    assert_eq!(sample.distance_m, Some(2.0));
    lidar.release().done();
}

#[test]
fn failed_range_status_retains_diagnostics_but_cannot_be_fused() {
    let mut steps = snapshot(&[0x01]);
    steps.extend([
        Step::Read(0x0089, &[0x04]),
        Step::Read(0x0096, &[0x07, 0xD0]),
        Step::Write(0x0086, 0x01),
    ]);
    let mut lidar = ranging(steps);
    let sample = lidar.sample().unwrap();
    assert!(sample.data_ready);
    assert_eq!(sample.raw_distance_mm, Some(2_000));
    assert_eq!(sample.distance_m, None);
    lidar.release().done();
}

#[test]
fn range_transport_error_is_not_a_successful_sample() {
    let mut steps = snapshot(&[0x01]);
    steps.extend([Step::Read(0x0089, &[0x09]), Step::ReadError(0x0096)]);
    let mut lidar = ranging(steps);
    assert!(matches!(lidar.sample(), Err(Vl53l1Error::Transport)));
    lidar.release().done();
}

#[test]
fn failed_interrupt_clear_does_not_deliver_a_repeatable_observation() {
    let mut steps = snapshot(&[0x01]);
    steps.extend([
        Step::Read(0x0089, &[0x09]),
        Step::Read(0x0096, &[0x07, 0xD0]),
        Step::WriteError(0x0086, 0x01),
    ]);
    let mut lidar = ranging(steps);
    assert!(matches!(lidar.sample(), Err(Vl53l1Error::Transport)));
    lidar.release().done();
}

#[test]
fn scan_requires_matching_model_id_not_just_ack() {
    let mut lidar = Vl53l1::new(
        MockI2c::new([Step::Read(0x010F, &[0x43])]),
        Vl53l1Config::default(),
    );
    assert_eq!(
        lidar.probe_address(0x29),
        Err(Vl53l1Error::UnexpectedModelId(0x43))
    );
    lidar.release().done();
}

#[test]
fn selecting_address_invalidates_initialization_without_reprogramming_sensor() {
    let mut lidar = ranging([]);
    lidar.set_address(0x30);
    assert_eq!(lidar.config().address, 0x30);
    assert!(matches!(lidar.state, State::Uninitialized));
    lidar.release().done();
}

#[test]
fn configuration_failure_never_enters_calibration() {
    let mut lidar = Vl53l1::new(
        MockI2c::new([
            Step::Read(0x0006, &[0x01]),
            Step::Read(0x010F, &[0xEA]),
            Step::WriteError(0x002D, 0x00),
        ]),
        Vl53l1Config::default(),
    );
    assert!(matches!(lidar.init(), Err(Vl53l1Error::Transport)));
    assert!(matches!(lidar.state, State::Uninitialized));
    lidar.release().done();
}

struct DisconnectedImu;

impl embedded_hal::blocking::spi::Transfer<u8> for DisconnectedImu {
    type Error = ();
    fn transfer<'w>(&mut self, _data: &'w mut [u8]) -> Result<&'w [u8], ()> {
        Err(())
    }
}

impl embedded_hal::blocking::spi::Write<u8> for DisconnectedImu {
    type Error = ();
    fn write(&mut self, _data: &[u8]) -> Result<(), ()> {
        Err(())
    }
}

#[test]
fn control_loop_packet_contains_each_range_only_when_fresh() {
    use crate::sensors::{Bmi323, Bmi323Config, MonopropSensors, SensorSuite};

    let mut steps = valid_measurement();
    steps.extend(snapshot(&[0x00]));
    steps.push(Step::ReadError(0x010F));
    let imu = Bmi323::new(DisconnectedImu, Bmi323Config::default());
    let mut suite = MonopropSensors::from_drivers(imu, ranging(steps));
    assert_eq!(suite.read(0).lidar_range_m, Some(2.0));
    assert_eq!(suite.read(10_000).lidar_range_m, None);
    assert_eq!(suite.read(20_000).lidar_range_m, None);
}

#[test]
fn shared_interface_gives_each_valid_range_once() {
    use sensors::Lidar;
    let mut steps = valid_measurement();
    steps.extend(snapshot(&[0x00]));
    let mut lidar = ranging(steps);
    let sample = lidar.read(1.5).unwrap().unwrap();
    assert_eq!((sample.measured_s, sample.range_m), (1.5, 2.0));
    assert_eq!(lidar.read(1.52), Ok(None));
}
