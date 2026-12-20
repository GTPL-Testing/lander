//! Known-supported prelaunch stillness and measured short-term IMU scatter.
//! No claim of detecting constant-speed motion from an IMU alone.
use crate::{config::Config, nav_inputs::ImuSample};
use Estimation::{ComplexField, GRAVITY, V3};

#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct StationaryWindow {
    pub samples: u32,
    start_us: u64,
    last_us: u64,
    anchor: V3,
    accel_mean: V3,
    gyro_mean: V3,
    accel_m2: V3,
    gyro_m2: V3,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::CONFIG;

    #[test]
    fn sample_count_alone_cannot_satisfy_stillness_and_noise_windows() {
        let mut w = StationaryWindow::default();
        for tick in 1..=CONFIG.imu_noise_window_samples {
            w.observe(
                &ImuSample {
                    t_us: u64::from(tick) * 1_000, // wrong 1 kHz timestamps cannot stand in for 10 seconds
                    accel: [0.0, 0.0, GRAVITY],
                    gyro: [0.0; 3],
                },
                V3::zeros(),
                &CONFIG,
            );
        }
        assert!(!w.enough(CONFIG.pad_still_window_samples, CONFIG.imu_rate_hz));
        assert!(!w.enough(CONFIG.imu_noise_window_samples, CONFIG.imu_rate_hz));
    }

    #[test]
    fn excessive_accel_or_gyro_scatter_restarts_the_window() {
        for accel_noise in [true, false] {
            let mut w = StationaryWindow::default();
            for tick in 1..=CONFIG.pad_still_window_samples {
                let sign = if tick % 2 == 0 { 1.0 } else { -1.0 };
                w.observe(
                    &ImuSample {
                        t_us: u64::from(tick) * 10_000,
                        accel: [
                            0.0,
                            0.0,
                            GRAVITY + if accel_noise { 0.22 * sign } else { 0.0 },
                        ],
                        gyro: [if accel_noise { 0.0 } else { 0.015 * sign }, 0.0, 0.0],
                    },
                    V3::zeros(),
                    &CONFIG,
                );
            }
            assert_eq!(w.samples, 0);
        }
    }
}

impl StationaryWindow {
    pub fn clear(&mut self) {
        *self = Self::default();
    }

    pub fn observe(&mut self, s: &ImuSample, gyro_bias: V3, c: &Config) {
        let accel = V3::from(s.accel);
        let gyro = V3::from(s.gyro);
        if self.samples > 0 && (s.t_us <= self.last_us || s.t_us - self.last_us >= c.imu_max_gap_us)
        {
            self.clear();
        }
        if (accel.norm() - GRAVITY).abs() > c.align_accel_tol
            || (gyro - gyro_bias).norm() > c.pad_gyro_max
        {
            self.clear();
            return;
        }
        if self.samples > 0 && (accel - self.anchor).norm() > c.pad_accel_delta_max {
            self.clear(); // this changed sample starts a new dwell, never applies a constraint
        }
        if self.samples == 0 {
            self.start_us = s.t_us;
            self.anchor = accel;
        }
        self.last_us = s.t_us;
        self.samples = self.samples.saturating_add(1);
        let da = accel - self.accel_mean;
        let dg = gyro - self.gyro_mean;
        self.accel_mean += da / f64::from(self.samples);
        self.gyro_mean += dg / f64::from(self.samples);
        self.accel_m2 += da.component_mul(&(accel - self.accel_mean));
        self.gyro_m2 += dg.component_mul(&(gyro - self.gyro_mean));
        if self.samples >= c.pad_still_window_samples {
            let (a, g) = self.stddev();
            if a.amax() > c.pad_accel_std_max || g.amax() > c.pad_gyro_std_max {
                self.clear();
            }
        }
    }

    pub fn enough(&self, samples: u32, rate_hz: f64) -> bool {
        self.samples >= samples
            && self.last_us.saturating_sub(self.start_us)
                >= ((samples.saturating_sub(1)) as f64 * 1e6 / rate_hz) as u64
    }

    pub fn stddev(&self) -> (V3, V3) {
        let denom = f64::from(self.samples.saturating_sub(1).max(1));
        let std = |v: V3| v.map(|x| ComplexField::sqrt((x / denom).max(0.0)));
        (std(self.accel_m2), std(self.gyro_m2))
    }
}
