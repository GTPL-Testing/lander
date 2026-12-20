extern crate std;

use super::*;
use std::{cell::RefCell, collections::VecDeque, rc::Rc, vec::Vec};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BusError {
    Nack,
    Timeout,
}

#[derive(Debug)]
enum Step {
    Read(u8, &'static [u8]),
    Write(u8, u8),
    Delay(u32),
    ReadError(u8, BusError),
    WriteError(u8, u8, BusError),
}

#[derive(Clone)]
struct Script(Rc<RefCell<VecDeque<Step>>>);

impl Script {
    fn new(steps: impl IntoIterator<Item = Step>) -> Self {
        Self(Rc::new(RefCell::new(steps.into_iter().collect())))
    }

    fn next(&self) -> Step {
        self.0
            .borrow_mut()
            .pop_front()
            .expect("unexpected bus operation")
    }

    fn done(&self) {
        assert!(self.0.borrow().is_empty(), "unconsumed bus operations");
    }
}

impl Write for Script {
    type Error = BusError;

    fn write(&mut self, address: u8, bytes: &[u8]) -> Result<(), BusError> {
        assert_eq!(address, 0x0C);
        match self.next() {
            Step::Write(register, value) => {
                assert_eq!(bytes, &[register, value]);
                Ok(())
            }
            Step::WriteError(register, value, error) => {
                assert_eq!(bytes, &[register, value]);
                Err(error)
            }
            other => panic!("expected write, got {other:?}"),
        }
    }
}

impl WriteRead for Script {
    type Error = BusError;

    fn write_read(&mut self, address: u8, bytes: &[u8], data: &mut [u8]) -> Result<(), BusError> {
        assert_eq!(address, 0x0C);
        match self.next() {
            Step::Read(register, response) => {
                assert_eq!(bytes, &[register]);
                assert_eq!(data.len(), response.len());
                data.copy_from_slice(response);
                Ok(())
            }
            Step::ReadError(register, error) => {
                assert_eq!(bytes, &[register]);
                Err(error)
            }
            other => panic!("expected read, got {other:?}"),
        }
    }
}

impl DelayUs<u32> for Script {
    fn delay_us(&mut self, us: u32) {
        match self.next() {
            Step::Delay(expected) => assert_eq!(us, expected),
            other => panic!("expected delay, got {other:?}"),
        }
    }
}

fn init_steps(mode: u8, readback: &'static [u8]) -> Vec<Step> {
    Vec::from([
        Step::Read(0x00, &[0x48, 0x0C]),
        Step::Write(0x32, 0x01),
        Step::Delay(1_000),
        Step::Read(0x32, &[0x00]),
        Step::Write(0x31, 0x00),
        Step::Delay(100),
        Step::Write(0x31, mode),
        Step::Read(0x31, readback),
    ])
}

fn initialized(extra: impl IntoIterator<Item = Step>) -> (Ak09918<Script>, Script) {
    let mut steps = init_steps(0x08, &[0x08]);
    steps.extend(extra);
    let mut script = Script::new(steps);
    let mut driver = Ak09918::new(script.clone(), Ak09918Config::default());
    assert_eq!(driver.init(&mut script), Ok([0x48, 0x0C]));
    (driver, script)
}

#[test]
fn initializes_all_continuous_rates_with_reset_and_power_down_delay() {
    for (rate, mode, response) in [
        (Ak09918Rate::Hz10, 0x02, &[0x02][..]),
        (Ak09918Rate::Hz20, 0x04, &[0x04][..]),
        (Ak09918Rate::Hz50, 0x06, &[0x06][..]),
        (Ak09918Rate::Hz100, 0x08, &[0x08][..]),
    ] {
        let mut script = Script::new(init_steps(mode, response));
        let mut driver = Ak09918::new(script.clone(), Ak09918Config { rate });
        assert_eq!(driver.sample(), Err(Ak09918Error::NotInitialized));
        assert_eq!(driver.init(&mut script), Ok([0x48, 0x0C]));
        driver.release().done();
    }
}

#[test]
fn rejects_wrong_company_or_device_before_writing_configuration() {
    for id in [&[0x00, 0x0C][..], &[0x48, 0x09][..]] {
        let mut script = Script::new([Step::Read(0x00, id)]);
        let mut driver = Ak09918::new(
            script.clone(),
            Ak09918Config {
                rate: Ak09918Rate::Hz10,
            },
        );
        assert_eq!(
            driver.init(&mut script),
            Err(Ak09918Error::UnexpectedId {
                company: id[0],
                device: id[1]
            })
        );
        assert_eq!(driver.sample(), Err(Ak09918Error::NotInitialized));
        script.done();
    }
}

#[test]
fn rejects_incomplete_reset() {
    let mut script = Script::new([
        Step::Read(0x00, &[0x48, 0x0C]),
        Step::Write(0x32, 0x01),
        Step::Delay(1_000),
        Step::Read(0x32, &[0x01]),
    ]);
    let mut driver = Ak09918::new(
        script.clone(),
        Ak09918Config {
            rate: Ak09918Rate::Hz10,
        },
    );
    assert_eq!(
        driver.init(&mut script),
        Err(Ak09918Error::ResetIncomplete(0x01))
    );
    script.done();
}

#[test]
fn rejects_mode_readback_mismatch() {
    let mut script = Script::new(init_steps(0x08, &[0x00]));
    let mut driver = Ak09918::new(script.clone(), Ak09918Config::default());
    assert_eq!(
        driver.init(&mut script),
        Err(Ak09918Error::ModeMismatch {
            expected: 0x08,
            actual: 0x00
        })
    );
    assert_eq!(driver.sample(), Err(Ak09918Error::NotInitialized));
    script.done();
}

#[test]
fn not_ready_does_not_read_old_measurements() {
    let (mut driver, script) = initialized([Step::Read(0x10, &[0x00])]);
    assert_eq!(driver.sample(), Ok(None));
    script.done();
}

#[test]
fn decodes_signed_little_endian_axes_reads_st2_and_reports_overrun() {
    let (mut driver, script) = initialized([
        Step::Read(0x10, &[0x03]),
        Step::Read(0x11, &[0x64, 0x00, 0x38, 0xFF, 0xFF, 0x7F, 0x00, 0x04]),
    ]);
    let sample = driver.sample().unwrap().unwrap();
    assert_eq!(sample.raw, [100, -200, 32767]);
    for (actual, expected) in sample
        .magnetic_field_ut
        .into_iter()
        .zip([15.0, -30.0, 4915.05])
    {
        assert!((actual - expected).abs() < 0.001);
    }
    assert!(sample.overrun);
    script.done();
}

#[test]
fn overflow_is_drained_and_next_valid_sample_is_accepted() {
    let (mut driver, script) = initialized([
        Step::Read(0x10, &[0x01]),
        Step::Read(0x11, &[0, 0, 0, 0, 0, 0, 0, 0x0C]),
        Step::Read(0x10, &[0x01]),
        Step::Read(0x11, &[1, 0, 2, 0, 3, 0, 0, 0x04]),
    ]);
    assert_eq!(
        driver.sample(),
        Err(Ak09918Error::MagneticOverflow { status: 0x0C })
    );
    let sample = driver.sample().unwrap().unwrap();
    assert_eq!(sample.raw, [1, 2, 3]);
    assert!(!sample.overrun);
    script.done();
}

#[test]
fn partial_read_error_preserves_source_and_requires_reinitialization() {
    let mut extra = Vec::from([
        Step::Read(0x10, &[0x01]),
        Step::ReadError(0x11, BusError::Timeout),
    ]);
    extra.extend(init_steps(0x08, &[0x08]));
    extra.push(Step::Read(0x10, &[0x00]));
    let (mut driver, mut script) = initialized(extra);
    assert_eq!(
        driver.sample(),
        Err(Ak09918Error::Transport {
            register: 0x11,
            source: BusError::Timeout
        })
    );
    assert_eq!(driver.sample(), Err(Ak09918Error::NotInitialized));
    assert_eq!(driver.init(&mut script), Ok([0x48, 0x0C]));
    assert_eq!(driver.sample(), Ok(None));
    script.done();
}

#[test]
fn write_failure_does_not_initialize_driver() {
    let mut script = Script::new([
        Step::Read(0x00, &[0x48, 0x0C]),
        Step::WriteError(0x32, 0x01, BusError::Nack),
    ]);
    let mut driver = Ak09918::new(script.clone(), Ak09918Config::default());
    assert_eq!(
        driver.init(&mut script),
        Err(Ak09918Error::Transport {
            register: 0x32,
            source: BusError::Nack
        })
    );
    assert_eq!(driver.sample(), Err(Ak09918Error::NotInitialized));
    script.done();
}

#[test]
fn bus_recovery_invalidates_initialization() {
    let (mut driver, script) = initialized([]);
    let _ = driver.bus_mut();
    assert_eq!(driver.sample(), Err(Ak09918Error::NotInitialized));
    script.done();
}
