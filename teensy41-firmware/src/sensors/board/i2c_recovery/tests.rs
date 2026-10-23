extern crate std;

use super::*;
use std::{cell::Cell, rc::Rc, vec::Vec};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Action {
    SclLow,
    SclRelease,
    SdaLow,
    SdaRelease,
}

struct Delay(Rc<Cell<u32>>);

impl DelayUs<u32> for Delay {
    fn delay_us(&mut self, us: u32) {
        self.0.set(self.0.get() + us);
    }
}

struct Pins {
    now: Rc<Cell<u32>>,
    scl_low: bool,
    sda_low: bool,
    release_sda_after: Option<u8>,
    release_on_fall_after_ninth: bool,
    rises: u8,
    block_scl_at_rise: Option<u8>,
    stretch_us: u32,
    scl_available_at: u32,
    hold_sda_after_stop: bool,
    lose_scl_after_stop: bool,
    stop_attempted: bool,
    actions: Vec<Action>,
}

impl Pins {
    fn new(release_sda_after: Option<u8>) -> Self {
        Self {
            now: Rc::new(Cell::new(0)),
            scl_low: false,
            sda_low: false,
            release_sda_after,
            release_on_fall_after_ninth: false,
            rises: 0,
            block_scl_at_rise: None,
            stretch_us: 0,
            scl_available_at: 0,
            hold_sda_after_stop: false,
            lose_scl_after_stop: false,
            stop_attempted: false,
            actions: Vec::new(),
        }
    }

    fn run(&mut self) -> I2cBusClearReport {
        let mut delay = Delay(self.now.clone());
        let report = clear_bus(self, &mut delay);
        assert!(
            !self.scl_low && !self.sda_low,
            "both outputs must be released"
        );
        assert!(
            self.now.get() <= 11_215,
            "recovery exceeded its delay budget"
        );
        report
    }
}

impl BusClearPins for Pins {
    fn scl_high(&self) -> bool {
        !self.scl_low
            && !self
                .block_scl_at_rise
                .is_some_and(|rise| self.rises >= rise)
            && !(self.lose_scl_after_stop && self.stop_attempted)
            && self.now.get() >= self.scl_available_at
    }

    fn sda_high(&self) -> bool {
        !self.sda_low
            && self
                .release_sda_after
                .is_some_and(|rise| self.rises >= rise)
            && !(self.hold_sda_after_stop && self.stop_attempted)
    }

    fn pull_scl_low(&mut self) {
        if self.release_on_fall_after_ninth && self.rises == 9 {
            self.release_sda_after = Some(0);
        }
        self.scl_low = true;
        self.actions.push(Action::SclLow);
    }

    fn release_scl(&mut self) {
        if self.scl_low {
            self.rises += 1;
            self.scl_available_at = self.now.get() + self.stretch_us;
        }
        self.scl_low = false;
        self.actions.push(Action::SclRelease);
    }

    fn pull_sda_low(&mut self) {
        assert!(!self.scl_high(), "SDA must not fall with SCL HIGH (START)");
        self.sda_low = true;
        self.actions.push(Action::SdaLow);
    }

    fn release_sda(&mut self) {
        if self.sda_low {
            self.stop_attempted = true;
        }
        self.sda_low = false;
        self.actions.push(Action::SdaRelease);
    }
}

#[test]
fn idle_bus_is_not_clocked_or_given_a_stop() {
    let mut pins = Pins::new(Some(0));
    let report = pins.run();
    assert_eq!(report.outcome, I2cBusClearOutcome::AlreadyIdle);
    assert!(report.initial_scl_high && report.initial_sda_high);
    assert_eq!(report.pulses, 0);
    assert!(!report.stop_sent);
    assert!(!pins.actions.contains(&Action::SclLow));
    assert!(!pins.actions.contains(&Action::SdaLow));
}

#[test]
fn completes_nine_clocks_even_if_sda_rises_mid_byte_then_generates_stop() {
    for release_after in 1..=9 {
        let mut pins = Pins::new(Some(release_after));
        let report = pins.run();
        assert_eq!(report.outcome, I2cBusClearOutcome::Cleared);
        assert!(report.initial_scl_high && !report.initial_sda_high);
        assert_eq!(report.pulses, 9);
        assert!(report.stop_sent);
        assert_eq!(pins.rises, 10, "9 recovery clocks plus STOP setup");
        let stop_index = pins
            .actions
            .iter()
            .position(|a| *a == Action::SdaLow)
            .unwrap();
        assert_eq!(pins.actions[stop_index - 1], Action::SclLow);
        assert_eq!(pins.actions[stop_index + 1], Action::SclRelease);
        assert_eq!(pins.actions[stop_index + 2], Action::SdaRelease);
        assert_eq!(
            pins.actions[..stop_index]
                .iter()
                .filter(|a| **a == Action::SclLow)
                .count(),
            10
        );
    }
}

#[test]
fn sda_stuck_low_is_reported_after_nine_clocks_and_a_failed_stop() {
    let mut pins = Pins::new(None);
    let report = pins.run();
    assert_eq!(report.outcome, I2cBusClearOutcome::SdaHeldLow);
    assert_eq!(report.pulses, 9);
    assert_eq!(pins.rises, 10);
    assert!(!report.stop_sent);
    assert!(pins.actions.contains(&Action::SdaLow));
}

#[test]
fn target_holding_ack_until_falling_edge_of_ninth_clock_can_recover() {
    let mut pins = Pins::new(None);
    pins.release_on_fall_after_ninth = true;
    let report = pins.run();
    assert_eq!(report.outcome, I2cBusClearOutcome::Cleared);
    assert_eq!(report.pulses, 9);
    assert!(report.stop_sent);
}

#[test]
fn initially_low_scl_times_out_without_clocking() {
    let mut pins = Pins::new(None);
    pins.block_scl_at_rise = Some(0);
    let report = pins.run();
    assert_eq!(report.outcome, I2cBusClearOutcome::SclHeldLow);
    assert!(!report.initial_scl_high);
    assert_eq!(report.pulses, 0);
    assert!(!report.stop_sent);
    assert_eq!(pins.now.get(), 1_105);
    assert!(!pins.actions.contains(&Action::SclLow));
}

#[test]
fn scl_timeout_during_recovery_counts_only_completed_clocks() {
    let mut pins = Pins::new(Some(9));
    pins.block_scl_at_rise = Some(4);
    let report = pins.run();
    assert_eq!(report.outcome, I2cBusClearOutcome::SclHeldLow);
    assert_eq!(report.pulses, 3);
    assert!(!report.stop_sent);
}

#[test]
fn scl_timeout_during_stop_releases_sda_on_failure() {
    let mut pins = Pins::new(Some(9));
    pins.block_scl_at_rise = Some(10);
    let report = pins.run();
    assert_eq!(report.outcome, I2cBusClearOutcome::SclHeldLow);
    assert_eq!(report.pulses, 9);
    assert!(!report.stop_sent);
    assert!(pins.actions.contains(&Action::SdaLow));
}

#[test]
fn tolerates_bounded_clock_stretching() {
    for stretch_us in [10, 70, 1_000] {
        let mut pins = Pins::new(Some(9));
        pins.stretch_us = stretch_us;
        let report = pins.run();
        assert_eq!(report.outcome, I2cBusClearOutcome::Cleared);
        assert_eq!(report.pulses, 9);
        assert!(report.stop_sent);
    }
}

#[test]
fn excessive_clock_stretching_times_out() {
    let mut pins = Pins::new(Some(9));
    pins.stretch_us = 1_010;
    let report = pins.run();
    assert_eq!(report.outcome, I2cBusClearOutcome::SclHeldLow);
    assert_eq!(report.pulses, 0);
    assert!(!report.stop_sent);
}

#[test]
fn sda_low_after_stop_is_not_success() {
    let mut pins = Pins::new(Some(9));
    pins.hold_sda_after_stop = true;
    let report = pins.run();
    assert_eq!(report.outcome, I2cBusClearOutcome::SdaHeldLow);
    assert_eq!(report.pulses, 9);
    assert!(!report.stop_sent);
}

#[test]
fn scl_low_after_stop_is_not_success() {
    let mut pins = Pins::new(Some(9));
    pins.lose_scl_after_stop = true;
    let report = pins.run();
    assert_eq!(report.outcome, I2cBusClearOutcome::SclHeldLow);
    assert_eq!(report.pulses, 9);
    assert!(!report.stop_sent);
}
