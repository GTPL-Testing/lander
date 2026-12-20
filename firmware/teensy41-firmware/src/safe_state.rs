//! Last-resort output control: what the ESCs and TVC servos see when the
//! firmware panics, and the hardware watchdog that catches a hung loop.
//!
//! Pin map (see `actuators.rs`): ESCs on FLEXPWM2 submodule 3, p36 = PWM_A,
//! p37 = PWM_B. TVC servos on FLEXPWM1 submodule 3, p8 (X) = PWM_A,
//! p7 (Y) = PWM_B. Pulses are centered in the frame: turn-on = -counts/2
//! (VAL2 for A, VAL4 for B), turn-off = +counts/2 (VAL3 / VAL5).

use crate::actuators::{
    EscPwmConfig, TvcServoConfig, pulse_to_counts, servo_pulse_to_counts,
};
use core::sync::atomic::{AtomicU32, Ordering};
use teensy4_bsp::ral;

/// Compare counts for the safe outputs, computed once while the system is
/// healthy so the panic handler only does register writes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SafePwmCounts {
    /// ESC idle (minimum) pulse, both channels.
    pub esc: i16,
    /// TVC X neutral pulse including the calibrated trim.
    pub servo_x: i16,
    /// TVC Y neutral pulse including the calibrated trim.
    pub servo_y: i16,
}

impl SafePwmCounts {
    /// ESC at `idle_pulse_us` (1000 us) and the TVC at its trimmed neutral,
    /// with the same configs the flight actuators are built from.
    pub fn flight_defaults() -> Self {
        let esc = EscPwmConfig::default();
        let tvc = TvcServoConfig::default();
        let neutral = tvc.neutral_pulses();
        Self {
            esc: pulse_to_counts(esc, esc.idle_pulse_us),
            servo_x: servo_pulse_to_counts(tvc, neutral.x_us),
            servo_y: servo_pulse_to_counts(tvc, neutral.y_us),
        }
    }

    /// Two words (Cortex-M7 has no 64-bit atomics); bit 31 of the second
    /// marks the pair valid.
    const fn pack(self) -> [u32; 2] {
        [
            ((self.esc as u16 as u32) << 16) | (self.servo_x as u16 as u32),
            VALID | (self.servo_y as u16 as u32),
        ]
    }

    const fn unpack(words: [u32; 2]) -> Option<Self> {
        if words[1] & VALID == 0 {
            return None;
        }
        Some(Self {
            esc: (words[0] >> 16) as u16 as i16,
            servo_x: words[0] as u16 as i16,
            servo_y: words[1] as u16 as i16,
        })
    }
}

const VALID: u32 = 1 << 31;

/// Zero until the actuators are initialized: before that the PWM blocks may
/// not be clocked or muxed, and the pins are not driving anything.
static SAFE_COUNTS: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];

/// Call once, after the flight actuators have been initialized.
pub fn arm_safe_outputs(counts: SafePwmCounts) {
    let [first, second] = counts.pack();
    SAFE_COUNTS[0].store(first, Ordering::Relaxed);
    // The valid bit is published last.
    SAFE_COUNTS[1].store(second, Ordering::Release);
}

pub fn armed_safe_outputs() -> Option<SafePwmCounts> {
    let second = SAFE_COUNTS[1].load(Ordering::Acquire);
    let first = SAFE_COUNTS[0].load(Ordering::Relaxed);
    SafePwmCounts::unpack([first, second])
}

/// Write `counts` straight into FLEXPWM2 SM3 (ESCs) and FLEXPWM1 SM3 (TVC),
/// bypassing the HAL objects owned by the (possibly broken) main loop. The
/// new values take effect at the next PWM reload (one 20 ms frame at most).
///
/// No allocation, no formatting, no asserts: safe to call from the panic
/// handler with interrupts disabled.
///
/// # Safety
/// Aliases the PWM peripherals. Only for the panic path, after
/// `arm_safe_outputs`, with interrupts masked.
pub unsafe fn force_safe_outputs() {
    let Some(counts) = armed_safe_outputs() else {
        return;
    };
    // SAFETY: caller guarantees nothing else touches these blocks any more.
    let esc_pwm = unsafe { ral::pwm::PWM2::instance() };
    let tvc_pwm = unsafe { ral::pwm::PWM1::instance() };
    write_submodule3(&esc_pwm, counts.esc, counts.esc);
    write_submodule3(&tvc_pwm, counts.servo_x, counts.servo_y);
}

const SM3_LDOK: u16 = 1 << 3;
const SM3_CLDOK: u16 = 1 << 7;
const LDOK_MASK: u16 = 0x000F;
const CLDOK_MASK: u16 = 0x00F0;

fn write_submodule3(pwm: &ral::pwm::RegisterBlock, a_counts: i16, b_counts: i16) {
    // Same sequence as the HAL: clear LDOK, write compares, set LDOK.
    let mctrl = pwm.MCTRL.read();
    pwm.MCTRL.write((mctrl & !LDOK_MASK) | SM3_CLDOK);
    let sm = &pwm.SM[3];
    sm.SMVAL2.write((-(a_counts / 2)) as u16);
    sm.SMVAL3.write((a_counts / 2) as u16);
    sm.SMVAL4.write((-(b_counts / 2)) as u16);
    sm.SMVAL5.write((b_counts / 2) as u16);
    let mctrl = pwm.MCTRL.read();
    pwm.MCTRL.write((mctrl & !CLDOK_MASK) | SM3_LDOK);
}

/// WDOG1 timeout used by the flight binary.
pub const WATCHDOG_TIMEOUT_MS: u32 = 1_000;

/// WDOG1 register bits (i.MX RT1060 RM, WDOG chapter).
const WCR_WDZST: u16 = 1 << 0; // suspend in low-power modes
const WCR_WDBG: u16 = 1 << 1; // suspend while halted by a debugger
const WCR_WDE: u16 = 1 << 2; // enable (write-once)
const WCR_SRS: u16 = 1 << 4; // 1 = no software reset
const WCR_WDA: u16 = 1 << 5; // 1 = do not assert WDOG_B
const WCR_WT_SHIFT: u16 = 8; // timeout = (WT + 1) * 0.5 s
const CCGR3_WDOG1_MASK: u32 = 0b11 << 16; // CG8

/// WCR value for a timeout, rounded up to the 0.5 s hardware step (0.5-128 s).
pub const fn wcr_value(timeout_ms: u32) -> u16 {
    let steps = timeout_ms.div_ceil(500);
    let wt = if steps == 0 {
        0
    } else if steps > 256 {
        255
    } else {
        steps - 1
    };
    ((wt as u16) << WCR_WT_SHIFT) | WCR_WDA | WCR_SRS | WCR_WDE | WCR_WDBG | WCR_WDZST
}

/// Hardware watchdog (WDOG1). Once started it cannot be stopped; if
/// `feed` is not called within the timeout the chip resets, and the
/// firmware restarts in Standby with the ESCs at idle and the TVC neutral.
pub struct Watchdog {
    wdog: ral::wdog::WDOG1,
}

impl Watchdog {
    /// Start WDOG1 with `timeout_ms`. Call right before the main loop.
    ///
    /// # Safety
    /// Takes WDOG1 and its clock gate; nothing else in the program may use them.
    pub unsafe fn start(timeout_ms: u32) -> Self {
        // SAFETY: the caller owns WDOG1 and CCM CCGR3 CG8.
        let ccm = unsafe { ral::ccm::CCM::instance() };
        ccm.CCGR3.write(ccm.CCGR3.read() | CCGR3_WDOG1_MASK);
        let wdog = unsafe { ral::wdog::WDOG1::instance() };
        // Disable the 16 s power-down counter that is armed at reset.
        wdog.WMCR.write(0);
        let watchdog = Self { wdog };
        if watchdog.wdog.WCR.read() & WCR_WDE == 0 {
            watchdog.wdog.WCR.write(wcr_value(timeout_ms));
        }
        watchdog.feed();
        watchdog
    }

    /// Service sequence; reloads the counter.
    pub fn feed(&self) {
        self.wdog.WSR.write(0x5555);
        self.wdog.WSR.write(0xAAAA);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn safe_counts_survive_packing_and_match_the_flight_actuators() {
        assert_eq!(armed_safe_outputs(), None);
        let counts = SafePwmCounts::flight_defaults();
        assert_eq!(SafePwmCounts::unpack(counts.pack()), Some(counts));
        // 150 MHz / 128 = 1.171875 MHz: 1000 us idle is 1171 counts.
        assert_eq!(counts.esc, 1171);
        let tvc = TvcServoConfig::default();
        let neutral = tvc.neutral_pulses();
        assert_eq!(
            neutral.x_us as i32,
            tvc.neutral_pulse_us as i32 + tvc.x_trim_us as i32
        );
        assert_eq!(counts.servo_x, servo_pulse_to_counts(tvc, neutral.x_us));
        assert!(counts.servo_x > 0 && counts.servo_y > 0);
    }

    #[test]
    fn watchdog_control_word() {
        let wcr = wcr_value(WATCHDOG_TIMEOUT_MS);
        assert_eq!(wcr >> WCR_WT_SHIFT, 1, "1 s = (1 + 1) x 0.5 s");
        assert_ne!(wcr & WCR_WDE, 0);
        assert_ne!(wcr & WCR_SRS, 0, "SRS = 0 would reset immediately");
        assert_eq!(wcr_value(500) >> WCR_WT_SHIFT, 0);
        assert_eq!(wcr_value(1_200) >> WCR_WT_SHIFT, 2);
        assert_eq!(wcr_value(1_000_000) >> WCR_WT_SHIFT, 255);
    }
}
