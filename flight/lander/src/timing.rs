//! Fixed-rate loop timing for the flight binary.
//!
//! Each tick has an absolute deadline (start + k * period), so the time spent working does not add
//! to the period the way "work, then sleep 2 ms" did (that ran the loop at 1 / (work + 2 ms)).
//! A tick that finishes after its deadline is an overrun. If the loop falls more than one period
//! behind it skips ahead instead of running a burst of late ticks.
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LoopStats {
    pub ticks: u64,
    /// Ticks whose work ended after their deadline.
    pub overruns: u64,
    /// Deadlines skipped after falling more than a period behind.
    pub skipped: u64,
    /// Longest work time of a tick [s].
    pub max_work_s: f64,
}

pub struct LoopTimer {
    period: Duration,
    next_deadline: Instant,
    tick_start: Instant,
    stats: LoopStats,
}

impl LoopTimer {
    pub fn new(rate_hz: f64, start: Instant) -> Self {
        let period = Duration::from_secs_f64(1.0 / rate_hz);
        Self { period, next_deadline: start + period, tick_start: start, stats: LoopStats::default() }
    }

    pub fn period(&self) -> Duration {
        self.period
    }

    /// Call at the start of each tick's work.
    pub fn begin(&mut self, now: Instant) {
        self.tick_start = now;
    }

    /// Call when the tick's work is done. Returns how long to sleep until the next deadline
    /// (zero after an overrun) and advances the deadline.
    pub fn end(&mut self, now: Instant) -> Duration {
        self.stats.ticks += 1;
        let work = now.saturating_duration_since(self.tick_start).as_secs_f64();
        self.stats.max_work_s = self.stats.max_work_s.max(work);
        let deadline = self.next_deadline;
        self.next_deadline += self.period;
        if now <= deadline {
            return deadline - now;
        }
        self.stats.overruns += 1;
        // More than a full period late: resynchronise rather than run late ticks back to back.
        if now > deadline + self.period {
            let behind = now.duration_since(deadline).as_secs_f64();
            let skip = (behind / self.period.as_secs_f64()).floor() as u32;
            self.stats.skipped += u64::from(skip);
            self.next_deadline = deadline + self.period * (skip + 1);
        }
        Duration::ZERO
    }

    pub fn stats(&self) -> LoopStats {
        self.stats
    }

    /// Return the statistics so far and start counting again (for periodic reports).
    pub fn take_stats(&mut self) -> LoopStats {
        std::mem::take(&mut self.stats)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: Duration = Duration::from_millis(1);

    #[test]
    fn sleeps_until_the_absolute_deadline() {
        let t0 = Instant::now();
        let mut timer = LoopTimer::new(500.0, t0);
        // 0.5 ms of work: sleep the remaining 1.5 ms, not a fixed 2 ms.
        timer.begin(t0);
        assert_eq!(timer.end(t0 + MS / 2), MS * 3 / 2);
        // Next tick starts on time at 2 ms; 1.9 ms of work leaves 0.1 ms.
        timer.begin(t0 + MS * 2);
        let sleep = timer.end(t0 + MS * 2 + MS * 19 / 10);
        assert!((sleep.as_secs_f64() - 0.0001).abs() < 1e-9, "{sleep:?}");
        assert_eq!(timer.stats().overruns, 0);
    }

    #[test]
    fn counts_overruns_and_skips_when_far_behind() {
        let t0 = Instant::now();
        let mut timer = LoopTimer::new(500.0, t0);
        // Deadline 2 ms; work ends at 3 ms: an overrun, no sleep, next deadline stays at 4 ms.
        timer.begin(t0);
        assert_eq!(timer.end(t0 + MS * 3), Duration::ZERO);
        assert_eq!(timer.stats().overruns, 1);
        timer.begin(t0 + MS * 3);
        assert_eq!(timer.end(t0 + MS * 3 + MS / 2), MS / 2, "catches up to the 4 ms deadline");
        // A 50 ms stall (e.g. a blocking call): deadlines in between are skipped, not replayed.
        timer.begin(t0 + MS * 4);
        assert_eq!(timer.end(t0 + MS * 54), Duration::ZERO);
        let stats = timer.stats();
        assert_eq!(stats.overruns, 2);
        assert!(stats.skipped >= 24, "{stats:?}");
        assert!(stats.max_work_s >= 0.05);
        timer.begin(t0 + MS * 54);
        let sleep = timer.end(t0 + MS * 54 + MS / 10);
        assert!(sleep <= MS * 2, "back on a 2 ms grid: {sleep:?}");
    }
}
