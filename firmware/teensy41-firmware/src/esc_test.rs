//! Repeating bench schedule, independent of clocks, PWM hardware and transport.
use monoprop_common::EscTestPhase;

pub const THROTTLE_STEPS: [f32; 3] = [0.15, 0.175, 0.20];
pub const MAX_THROTTLE: f32 = 0.20;
pub const RUN_MS: u64 = 2_000;
pub const REST_MS: u64 = 3_000;
pub const LOOP_DELAY_MS: u64 = 5_000;

pub struct EscTest {
    pub phase: EscTestPhase,
    step: usize,
    deadline_ms: u64,
}

impl Default for EscTest {
    fn default() -> Self {
        Self {
            phase: EscTestPhase::Waiting,
            step: 0,
            deadline_ms: 0,
        }
    }
}

impl EscTest {
    pub fn stop(&mut self) {
        self.phase = EscTestPhase::Stopped;
    }

    pub fn update(&mut self, now_ms: u64) {
        if now_ms < self.deadline_ms {
            return;
        }
        match self.phase {
            // First service tick starts the sequence without an arming delay.
            EscTestPhase::Waiting => {
                self.phase = EscTestPhase::Running;
                self.deadline_ms = now_ms + RUN_MS;
            }
            EscTestPhase::Running => {
                self.phase = EscTestPhase::Rest;
                self.deadline_ms = now_ms
                    + if self.step + 1 == THROTTLE_STEPS.len() {
                        LOOP_DELAY_MS
                    } else {
                        REST_MS
                    };
            }
            EscTestPhase::Rest => {
                self.step += 1;
                if self.step == THROTTLE_STEPS.len() {
                    self.step = 0;
                }
                self.phase = EscTestPhase::Running;
                self.deadline_ms = now_ms + RUN_MS;
            }
            _ => (),
        }
    }

    pub fn throttle(&self) -> f32 {
        if self.phase != EscTestPhase::Running {
            return 0.0;
        }
        let value = THROTTLE_STEPS[self.step];
        if value.is_finite() {
            value.clamp(0.0, MAX_THROTTLE)
        } else {
            0.0
        }
    }

    pub fn step_number(&self) -> u8 {
        match self.phase {
            EscTestPhase::Waiting | EscTestPhase::IdleHold => 0,
            _ => (self.step + 1).min(THROTTLE_STEPS.len()) as u8,
        }
    }

    pub fn remaining_ms(&self, now_ms: u64) -> u32 {
        match self.phase {
            EscTestPhase::IdleHold | EscTestPhase::Running | EscTestPhase::Rest => {
                self.deadline_ms.saturating_sub(now_ms) as u32
            }
            _ => 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn starts_on_first_tick_then_repeats_after_idle_delay() {
        let mut test = EscTest::default();
        test.update(1_000_000);
        assert_eq!(test.phase, EscTestPhase::Running);
        assert_eq!(test.throttle(), THROTTLE_STEPS[0]);
        for (i, expected) in THROTTLE_STEPS.iter().enumerate() {
            let start = 1_000_000 + i as u64 * (RUN_MS + REST_MS);
            test.update(start);
            assert_eq!(test.throttle(), *expected);
            assert!(test.throttle() <= MAX_THROTTLE);
            test.update(start + RUN_MS);
            assert_eq!(test.throttle(), 0.0);
            assert_eq!(test.phase, EscTestPhase::Rest);
        }
        let rest_start =
            1_000_000 + (THROTTLE_STEPS.len() as u64 - 1) * (RUN_MS + REST_MS) + RUN_MS;
        assert_eq!(test.remaining_ms(rest_start), LOOP_DELAY_MS as u32);
        test.update(rest_start + LOOP_DELAY_MS - 1);
        assert_eq!(test.phase, EscTestPhase::Rest);
        assert_eq!(test.throttle(), 0.0);
        test.update(rest_start + LOOP_DELAY_MS);
        assert_eq!(test.phase, EscTestPhase::Running);
        assert_eq!(test.step_number(), 1);
        assert_eq!(test.throttle(), THROTTLE_STEPS[0]);
    }

    #[test]
    fn stop_latches_before_and_during_each_stage() {
        for time in [
            0, 1, 10_000, 12_000, 15_000, 17_000, 20_000, 22_000, 25_000, 27_000, 30_000,
        ] {
            let mut test = EscTest::default();
            for tick in (0..=time).step_by(10) {
                test.update(tick);
            }
            test.stop();
            test.update(time + 100_000);
            assert_eq!(test.throttle(), 0.0);
            assert_eq!(test.phase, EscTestPhase::Stopped);
        }
        let mut test = EscTest::default();
        test.stop();
        test.update(0);
        assert_eq!(test.phase, EscTestPhase::Stopped);
        assert_eq!(test.throttle(), 0.0);
    }
}
