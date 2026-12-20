/// Rate gates in integer microseconds. A gate with no previous run is due.
#[derive(Debug, Clone, Copy)]
pub struct Scheduler {
    sensor_period_us: u64,
    guidance_period_us: u64,
    control_period_us: u64,
}

/// Loop-jitter allowance so a 10 ms tick that lands 0.4 ms early still counts.
const DUE_TOLERANCE_US: u64 = 500;

const fn period_us(rate_hz: f32) -> u64 {
    if rate_hz > 0.0 {
        (1.0e6 / rate_hz) as u64
    } else {
        u64::MAX
    }
}

impl Scheduler {
    pub const fn new(sensor_hz: f32, guidance_hz: f32, control_hz: f32) -> Self {
        Self {
            sensor_period_us: period_us(sensor_hz),
            guidance_period_us: period_us(guidance_hz),
            control_period_us: period_us(control_hz),
        }
    }

    #[inline]
    fn due(last_us: Option<u64>, now_us: u64, period_us: u64) -> bool {
        match last_us {
            None => true,
            Some(last) => {
                now_us.saturating_sub(last) >= period_us.saturating_sub(DUE_TOLERANCE_US)
            }
        }
    }

    pub fn sensor_due(&self, last_us: Option<u64>, now_us: u64) -> bool {
        Self::due(last_us, now_us, self.sensor_period_us)
    }

    pub fn guidance_due(&self, last_us: Option<u64>, now_us: u64) -> bool {
        Self::due(last_us, now_us, self.guidance_period_us)
    }

    pub fn control_due(&self, last_us: Option<u64>, now_us: u64) -> bool {
        Self::due(last_us, now_us, self.control_period_us)
    }

    pub fn control_period_us(&self) -> u64 {
        self.control_period_us
    }

    /// Seconds since the previous sensor tick, for navigators that want a dt.
    pub fn sensor_dt(&self, last_us: Option<u64>, now_us: u64) -> f32 {
        match last_us {
            Some(last) => crate::state::elapsed_s(last, now_us),
            None => (self.sensor_period_us as f64 * 1.0e-6) as f32,
        }
    }
}
