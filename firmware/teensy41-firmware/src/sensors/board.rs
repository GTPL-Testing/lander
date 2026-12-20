//! Teensy 4.1 pin ownership, bus timing, and peripheral recovery.
//!
//! Device register settings live alongside their respective sensor drivers.

use embedded_hal::spi::MODE_0;
use teensy4_bsp as bsp;

use bsp::board;
use bsp::hal::{lpi2c::ControllerStatus, lpspi::SamplePoint};
use bsp::pins::common::{P0, P1, P18, P19, P22, P24, P25, P26, P27};

mod i2c_recovery;
mod gps_uart;
pub use gps_uart::{GpsUartRxError, MonopropGpsUart};
use i2c_recovery::BusClearPins;
pub use i2c_recovery::{I2cBusClearOutcome, I2cBusClearReport};

pub const MONOPROP_IMU_SPI_BAUD_HZ: u32 = 2_000_000;

#[inline]
pub(super) fn delay_approx_us(us: u32) {
    let iterations_per_us = (board::ARM_FREQUENCY / 8_000_000).max(1);
    for _ in 0..iterations_per_us.saturating_mul(us) {
        core::hint::spin_loop();
    }
}

pub fn power_cycle_lidar_xshut(xshut: &mut bsp::hal::gpio::Output<P22>) {
    xshut.clear();
    delay_approx_us(20_000);
    xshut.set();
    delay_approx_us(50_000);
}

pub type MonopropImuSpi = board::Lpspi3<P1, P0>;
pub type MonopropLidarI2c = bsp::hal::lpi2c::Lpi2c<bsp::hal::lpi2c::Pins<P24, P25>, 4>;

pub type MonopropMagnetometerI2c = board::Lpi2c1;

/// GPS TX -> Teensy p28 (RX7); GPS RX <- Teensy p29 (TX7). Hardware LPUART7, 8N1.
pub fn monoprop_m10_uart(
    lpuart7: bsp::ral::lpuart::LPUART7,
    p29: bsp::pins::common::P29,
    p28: bsp::pins::common::P28,
) -> MonopropGpsUart {
    MonopropGpsUart::new(lpuart7, p29, p28, super::m10::HOLYBRO_M10_BAUD)
}

/// AK09918C on SCL=p19 / SDA=p18. External pull-ups and appropriate voltage
/// translation are required; the bare sensor is a 1.8 V part.
pub fn monoprop_ak09918_i2c(
    lpi2c1: bsp::ral::lpi2c::Instance<1>,
    mut p19: bsp::pins::common::P19,
    mut p18: bsp::pins::common::P18,
) -> MonopropMagnetometerI2c {
    let pad_config = bsp::pins::Config::zero()
        .set_drive_strength(bsp::pins::DriveStrength::R0_4)
        .set_hysteresis(bsp::pins::Hysteresis::Enabled)
        .set_pull_keeper(None);
    bsp::pins::configure(&mut p19, pad_config);
    bsp::pins::configure(&mut p18, pad_config);
    let mut i2c = board::lpi2c(lpi2c1, p19, p18, board::Lpi2cClockSpeed::KHz100);
    recover_ak09918_i2c(&mut i2c);
    i2c
}

/// Reset only the magnetometer's I2C controller. Does not clock a stuck target.
pub fn recover_ak09918_i2c(i2c: &mut MonopropMagnetometerI2c) {
    recover_i2c(i2c, board::Lpi2cClockSpeed::KHz100);
}

/// Digital snapshots on the Teensy side, not voltage measurements or proof of an ACK.
#[derive(Clone, Copy, Debug)]
pub struct Ak09918I2cDiagnostics {
    pub scl_high: bool,
    pub sda_high: bool,
    pub status_before: ControllerStatus,
    pub status_after: ControllerStatus,
}

impl Ak09918I2cDiagnostics {
    pub fn ready_to_probe(&self) -> bool {
        let blocked = ControllerStatus::BUS_BUSY
            | ControllerStatus::CONTROLLER_BUSY
            | ControllerStatus::PIN_LOW_TIMEOUT
            | ControllerStatus::FIFO_ERROR
            | ControllerStatus::ARBITRATION_LOST
            | ControllerStatus::NACK_DETECTED;
        self.scl_high && self.sda_high && !self.status_after.intersects(blocked)
    }
}

/// Bench diagnostic for initialization/recovery, not for a live transaction.
/// Temporarily release both pins as inputs, sample them, then restore I2C and
/// reset its controller. Does not enable pull-ups or generate bus-clear clocks.
/// Reinitialize the sensor driver afterwards; call through its `bus_mut()`.
pub fn diagnose_ak09918_i2c(
    i2c: &mut MonopropMagnetometerI2c,
    gpio1: &mut bsp::hal::gpio::Port<1>,
    delay: &mut impl embedded_hal::blocking::delay::DelayUs<u32>,
) -> Ak09918I2cDiagnostics {
    with_ak09918_gpio(i2c, gpio1, delay, |_, _| ()).1
}

/// Clear a stuck single-controller bus, then restore 100 kHz I2C and its timeout.
/// Call through `Ak09918::bus_mut()` and reinitialize the sensor afterwards.
/// This bounded blocking helper is for startup/recovery, not the sampling path.
pub fn clear_ak09918_i2c_bus(
    i2c: &mut MonopropMagnetometerI2c,
    gpio1: &mut bsp::hal::gpio::Port<1>,
    delay: &mut impl embedded_hal::blocking::delay::DelayUs<u32>,
) -> (I2cBusClearReport, Ak09918I2cDiagnostics) {
    with_ak09918_gpio(i2c, gpio1, delay, |pins, delay| {
        i2c_recovery::clear_bus(pins, delay)
    })
}

fn with_ak09918_gpio<D: embedded_hal::blocking::delay::DelayUs<u32>, R>(
    i2c: &mut MonopropMagnetometerI2c,
    gpio1: &mut bsp::hal::gpio::Port<1>,
    delay: &mut D,
    operation: impl FnOnce(&mut Ak09918BusPins<'_>, &mut D) -> R,
) -> (R, Ak09918I2cDiagnostics) {
    use bsp::hal::{gpio::Input, iomuxc};

    let status_before = i2c.controller_status();
    i2c.set_controller_enable(false);

    // Set GPIO direction BEFORE changing the mux so neither line is driven.
    // Pin offsets come from the BSP types, not duplicated register addresses.
    let scl = Input::without_pin(gpio1, <P19 as iomuxc::gpio::Pin<1>>::OFFSET);
    let sda = Input::without_pin(gpio1, <P18 as iomuxc::gpio::Pin<1>>::OFFSET);
    let pins = i2c.pins_mut();
    let pad_config = bsp::pins::Config::modify()
        .set_open_drain(bsp::pins::OpenDrain::Enabled)
        .set_pull_keeper(None);
    bsp::pins::configure(&mut pins.scl, pad_config);
    bsp::pins::configure(&mut pins.sda, pad_config);
    iomuxc::gpio::prepare(&mut pins.scl);
    iomuxc::gpio::prepare(&mut pins.sda);
    let mut lines = Ak09918BusPins { gpio1, scl, sda };
    delay.delay_us(100);
    let result = operation(&mut lines, delay);
    lines.release_scl();
    lines.release_sda();
    delay.delay_us(100);
    let scl_high = lines.scl_high();
    let sda_high = lines.sda_high();

    iomuxc::lpi2c::prepare(&mut pins.scl);
    iomuxc::lpi2c::prepare(&mut pins.sda);
    recover_ak09918_i2c(i2c);
    delay.delay_us(100);

    (
        result,
        Ak09918I2cDiagnostics {
            scl_high,
            sda_high,
            status_before,
            status_after: i2c.controller_status(),
        },
    )
}

struct Ak09918BusPins<'a> {
    gpio1: &'a mut bsp::hal::gpio::Port<1>,
    scl: bsp::hal::gpio::Input<()>,
    sda: bsp::hal::gpio::Input<()>,
}

impl BusClearPins for Ak09918BusPins<'_> {
    fn scl_high(&self) -> bool {
        self.scl.is_set()
    }

    fn sda_high(&self) -> bool {
        self.sda.is_set()
    }

    fn pull_scl_low(&mut self) {
        use bsp::hal::{gpio::Output, iomuxc::gpio::Pin};
        // Open-drain is already enabled. Never call Output::set(): a released
        // line uses input direction, leaving its voltage to external pull-ups.
        Output::without_pin(self.gpio1, <P19 as Pin<1>>::OFFSET).clear();
    }

    fn release_scl(&mut self) {
        use bsp::hal::{gpio::Input, iomuxc::gpio::Pin};
        let _ = Input::without_pin(self.gpio1, <P19 as Pin<1>>::OFFSET);
    }

    fn pull_sda_low(&mut self) {
        use bsp::hal::{gpio::Output, iomuxc::gpio::Pin};
        Output::without_pin(self.gpio1, <P18 as Pin<1>>::OFFSET).clear();
    }

    fn release_sda(&mut self) {
        use bsp::hal::{gpio::Input, iomuxc::gpio::Pin};
        let _ = Input::without_pin(self.gpio1, <P18 as Pin<1>>::OFFSET);
    }
}

/// Restore the lidar bus using its configured clock speed.
pub fn recover_vl53l1_i2c(i2c: &mut MonopropLidarI2c, speed: board::Lpi2cClockSpeed) {
    recover_i2c(i2c, speed);
}

fn recover_i2c<P, const N: u8>(
    i2c: &mut bsp::hal::lpi2c::Lpi2c<P, N>,
    speed: board::Lpi2cClockSpeed,
) {
    use bsp::hal::lpi2c::{ControllerStatus, Direction};

    let timing = board::lpi2c_baud(speed);
    // PINLOW counts 256 prescaled clock cycles per tick; target about 10 ms.
    let timeout_ticks = ((board::LPI2C_FREQUENCY as u64 * 10_000)
        / (1_000_000 * 256 * (1_u64 << timing.prescaler() as u32)))
        .clamp(1, 0x0FFF) as u32;
    i2c.reset_controller();
    i2c.disabled(|disabled| {
        disabled.set_timings(&timing);
        disabled.set_watermark(Direction::Tx, 1);
        disabled.set_watermark(Direction::Rx, 1);
        let registers = match N {
            1 => bsp::ral::lpi2c::LPI2C1,
            4 => bsp::ral::lpi2c::LPI2C4,
            _ => unreachable!("only the magnetometer and lidar buses use this helper"),
        };
        // SAFETY: this function exclusively borrows the matching driver and its
        // controller is disabled. HAL 0.5 lacks a PINLOW setter. Configure this
        // AFTER reset, otherwise the HAL constructor erases the timeout.
        let registers = unsafe { &*registers };
        bsp::ral::write_reg!(bsp::ral::lpi2c, registers, MCFGR3, PINLOW: timeout_ticks);
    });
    i2c.clear_fifo();
    i2c.clear_controller_status(ControllerStatus::all());
    i2c.set_controller_enable(true);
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

pub fn monoprop_vl53l1_i2c(
    lpi2c4: bsp::ral::lpi2c::Instance<4>,
    p24: P24,
    p25: P25,
) -> MonopropLidarI2c {
    monoprop_vl53l1_i2c_with_speed(lpi2c4, p24, p25, board::Lpi2cClockSpeed::KHz100)
}

pub fn monoprop_vl53l1_i2c_with_speed(
    lpi2c4: bsp::ral::lpi2c::Instance<4>,
    mut p24: P24,
    mut p25: P25,
    clock_speed: board::Lpi2cClockSpeed,
) -> MonopropLidarI2c {
    use bsp::pins::{Config, DriveStrength, Hysteresis, OpenDrain, PullKeeper, SlewRate};
    let pad_config = Config::modify()
        .set_hysteresis(Hysteresis::Enabled)
        .set_pull_keeper(Some(PullKeeper::Pullup22k))
        .set_drive_strength(DriveStrength::R0_6)
        .set_open_drain(OpenDrain::Enabled)
        .set_slew_rate(SlewRate::Fast);
    bsp::pins::configure(&mut p24, pad_config);
    bsp::pins::configure(&mut p25, pad_config);
    let mut i2c = board::lpi2c(lpi2c4, p24, p25, clock_speed);
    recover_vl53l1_i2c(&mut i2c, clock_speed);
    i2c
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn diagnostic_requires_both_released_lines_high() {
        for (scl_high, sda_high) in [(false, false), (false, true), (true, false), (true, true)] {
            let diagnostics = Ak09918I2cDiagnostics {
                scl_high,
                sda_high,
                status_before: ControllerStatus::BUS_BUSY,
                status_after: ControllerStatus::TRANSMIT_DATA,
            };
            assert_eq!(diagnostics.ready_to_probe(), scl_high && sda_high);
        }
    }

    #[test]
    fn high_lines_do_not_override_controller_faults() {
        for status in [
            ControllerStatus::BUS_BUSY,
            ControllerStatus::CONTROLLER_BUSY,
            ControllerStatus::PIN_LOW_TIMEOUT,
            ControllerStatus::FIFO_ERROR,
            ControllerStatus::ARBITRATION_LOST,
            ControllerStatus::NACK_DETECTED,
        ] {
            let diagnostics = Ak09918I2cDiagnostics {
                scl_high: true,
                sda_high: true,
                status_before: ControllerStatus::empty(),
                status_after: status | ControllerStatus::TRANSMIT_DATA,
            };
            assert!(!diagnostics.ready_to_probe(), "{status:?}");
        }
    }
}
