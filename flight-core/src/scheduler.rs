#[derive(Debug, Clone, Copy)]
pub struct Scheduler {
    sensor_hz: f32,
    guidance_hz: f32,
    control_hz: f32,
}

impl Scheduler {
    pub const fn new(sensor_hz: f32, guidance_hz: f32, control_hz: f32) -> Self {
        Self {
            sensor_hz,
            guidance_hz,
            control_hz,
        }
    }

    #[inline]
    fn due(last_s: f32, now_s: f32, rate_hz: f32) -> bool {
        last_s <= 0.0 || now_s - last_s >= (1.0 / rate_hz) - 5.0e-4
    }

    pub fn sensor_due(&self, last_s: f32, now_s: f32) -> bool {
        Self::due(last_s, now_s, self.sensor_hz)
    }

    pub fn guidance_due(&self, last_s: f32, now_s: f32) -> bool {
        Self::due(last_s, now_s, self.guidance_hz)
    }

    pub fn control_due(&self, last_s: f32, now_s: f32) -> bool {
        Self::due(last_s, now_s, self.control_hz)
    }

    pub fn sensor_dt(&self, last_s: f32, now_s: f32) -> f32 {
        if last_s > 0.0 {
            now_s - last_s
        } else {
            1.0 / self.sensor_hz
        }
    }
}
