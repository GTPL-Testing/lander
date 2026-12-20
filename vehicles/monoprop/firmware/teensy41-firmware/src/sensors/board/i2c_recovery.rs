//! Bounded, single-controller I2C bus clear (NXP UM10204 section 3.1.16).
//! Pin adapters must only pull low or release; they must never drive high.

use embedded_hal::blocking::delay::DelayUs;

const CLOCK_PULSES: u8 = 9;
const HALF_PERIOD_US: u32 = 5;
const SCL_WAIT_US: u32 = 1_000;
const SCL_POLL_US: u32 = 10;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum I2cBusClearOutcome {
    AlreadyIdle,
    Cleared,
    SclHeldLow,
    SdaHeldLow,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct I2cBusClearReport {
    pub initial_scl_high: bool,
    pub initial_sda_high: bool,
    /// Completed recovery clocks, excluding the SCL edge used to form STOP.
    pub pulses: u8,
    /// True only if the STOP attempt ended with both lines reading high.
    pub stop_sent: bool,
    pub outcome: I2cBusClearOutcome,
}

pub(super) trait BusClearPins {
    fn scl_high(&self) -> bool;
    fn sda_high(&self) -> bool;
    fn pull_scl_low(&mut self);
    fn release_scl(&mut self);
    fn pull_sda_low(&mut self);
    fn release_sda(&mut self);
}

/// At most nine recovery clocks, one STOP, and 1 ms per SCL-rise wait.
/// Always releases both pins, including every timeout/failure path.
pub(super) fn clear_bus(
    pins: &mut impl BusClearPins,
    delay: &mut impl DelayUs<u32>,
) -> I2cBusClearReport {
    pins.release_scl();
    pins.release_sda();
    delay.delay_us(100);
    let mut report = I2cBusClearReport {
        initial_scl_high: pins.scl_high(),
        initial_sda_high: pins.sda_high(),
        pulses: 0,
        stop_sent: false,
        outcome: I2cBusClearOutcome::AlreadyIdle,
    };
    report.outcome = clear_inner(pins, delay, &mut report);
    pins.release_sda();
    pins.release_scl();
    delay.delay_us(HALF_PERIOD_US);
    report
}

fn wait_scl_high(pins: &impl BusClearPins, delay: &mut impl DelayUs<u32>) -> bool {
    for _ in 0..SCL_WAIT_US / SCL_POLL_US {
        if pins.scl_high() {
            return true;
        }
        delay.delay_us(SCL_POLL_US);
    }
    pins.scl_high()
}

fn clear_inner(
    pins: &mut impl BusClearPins,
    delay: &mut impl DelayUs<u32>,
    report: &mut I2cBusClearReport,
) -> I2cBusClearOutcome {
    if !wait_scl_high(pins, delay) {
        return I2cBusClearOutcome::SclHeldLow;
    }
    if pins.sda_high() {
        return I2cBusClearOutcome::AlreadyIdle;
    }

    // Leave SDA released for all nine clocks, including the target's ACK/NACK
    // slot. Do not mistake a high data bit partway through a byte for bus idle.
    for _ in 0..CLOCK_PULSES {
        pins.pull_scl_low();
        delay.delay_us(HALF_PERIOD_US);
        pins.release_scl();
        if !wait_scl_high(pins, delay) {
            return I2cBusClearOutcome::SclHeldLow;
        }
        delay.delay_us(HALF_PERIOD_US);
        report.pulses += 1;
    }
    // Establish SDA low while SCL is low, then release SCL before SDA to form
    // STOP, rather than inadvertently generating START on the recovered bus.
    // Always attempt STOP: a target may hold ACK low until this falling edge.
    pins.pull_scl_low();
    delay.delay_us(HALF_PERIOD_US);
    pins.pull_sda_low();
    delay.delay_us(HALF_PERIOD_US);
    pins.release_scl();
    if !wait_scl_high(pins, delay) {
        return I2cBusClearOutcome::SclHeldLow;
    }
    delay.delay_us(HALF_PERIOD_US);
    pins.release_sda();
    delay.delay_us(HALF_PERIOD_US);
    if !pins.scl_high() {
        return I2cBusClearOutcome::SclHeldLow;
    }
    if !pins.sda_high() {
        return I2cBusClearOutcome::SdaHeldLow;
    }
    report.stop_sent = true;
    I2cBusClearOutcome::Cleared
}

#[cfg(test)]
mod tests;
