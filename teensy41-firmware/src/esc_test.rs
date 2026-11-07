//! One-shot bench schedule, independent of clocks, PWM hardware and transport.
use monoprop_common::EscTestPhase;

pub const THROTTLE_STEPS: [f32; 7] = [0.02, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30];
pub const MAX_THROTTLE: f32 = 0.30;
pub const ARMING_MS: u64 = 10_000;
pub const RUN_MS: u64 = 2_000;
pub const REST_MS: u64 = 3_000;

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
    /// Only the first start is accepted; repeated/delayed Arm packets cannot restart.
    pub fn start(&mut self, now_ms: u64) {
        if self.phase == EscTestPhase::Waiting {
            self.phase = EscTestPhase::IdleHold;
            self.deadline_ms = now_ms + ARMING_MS;
        }
    }

    pub fn stop(&mut self) {
        self.phase = EscTestPhase::Stopped;
    }

    pub fn update(&mut self, now_ms: u64) {
        if now_ms < self.deadline_ms {
            return;
        }
        match self.phase {
            EscTestPhase::IdleHold => {
                self.phase = EscTestPhase::Running;
                self.deadline_ms = now_ms + RUN_MS;
            }
            EscTestPhase::Running => {
                self.phase = EscTestPhase::Rest;
                self.deadline_ms = now_ms + REST_MS;
            }
            EscTestPhase::Rest => {
                self.step += 1;
                if self.step == THROTTLE_STEPS.len() {
                    self.phase = EscTestPhase::Complete;
                } else {
                    self.phase = EscTestPhase::Running;
                    self.deadline_ms = now_ms + RUN_MS;
                }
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
    fn idle_until_arm_then_bounded_sequence_once() {
        let mut test = EscTest::default();
        test.update(1_000_000);
        assert_eq!(test.phase, EscTestPhase::Waiting);
        assert_eq!(test.throttle(), 0.0);
        test.start(1_000_000);
        test.start(1_000_100); // Must not extend countdown.
        test.update(1_009_999);
        assert_eq!(test.throttle(), 0.0);
        for (i, expected) in THROTTLE_STEPS.iter().enumerate() {
            let start = 1_010_000 + i as u64 * (RUN_MS + REST_MS);
            test.update(start);
            assert_eq!(test.throttle(), *expected);
            assert!(test.throttle() <= MAX_THROTTLE);
            test.update(start + RUN_MS);
            assert_eq!(test.throttle(), 0.0);
            assert_eq!(test.phase, EscTestPhase::Rest);
        }
        let complete_ms = 1_010_000 + THROTTLE_STEPS.len() as u64 * (RUN_MS + REST_MS);
        test.update(complete_ms);
        test.start(complete_ms + 5_000);
        assert_eq!(test.phase, EscTestPhase::Complete);
        assert_eq!(test.throttle(), 0.0);
    }

    #[test]
    fn stop_latches_before_and_during_each_stage() {
        for time in [0, 1, 10_000, 12_000, 15_000, 17_000, 20_000, 22_000, 25_000] {
            let mut test = EscTest::default();
            test.start(0);
            for tick in (0..=time).step_by(10) {
                test.update(tick);
            }
            test.stop();
            test.start(time + 1);
            test.update(time + 100_000);
            assert_eq!(test.throttle(), 0.0);
            assert_eq!(test.phase, EscTestPhase::Stopped);
        }
    }
}
