//! Process noise from continuous-time densities, for IMU steps of varying length.
//!
//! `process_noise(spec, dt)` uses per-sample sigmas, which are right only at the rate the `ImuSpec`
//! was built for. With jitter or dropped samples, build Q from densities instead: every block then
//! grows linearly with dt.
use crate::*;

/// IMU noise as continuous-time densities.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuDensities {
    /// Accelerometer white noise density, m/s^2/sqrt(Hz).
    pub accel_noise_density: f64,
    /// Gyro white noise density, rad/s/sqrt(Hz).
    pub gyro_noise_density: f64,
    /// Accelerometer bias random walk, m/s^2/sqrt(s).
    pub accel_bias_random_walk: f64,
    /// Gyro bias random walk, rad/s/sqrt(s).
    pub gyro_bias_random_walk: f64,
}

impl ImuDensities {
    /// VectorNav VN-200/VN-300 datasheet values (the IMU is the same part).
    pub fn vn200() -> Self {
        ImuDensities {
            accel_noise_density: vn200::ACCEL_NOISE_DENSITY,
            gyro_noise_density: vn200::GYRO_NOISE_DENSITY,
            accel_bias_random_walk: vn200::ACCEL_BIAS_RANDOM_WALK,
            gyro_bias_random_walk: vn200::GYRO_BIAS_RANDOM_WALK,
        }
    }

    /// Q for one step of length dt: each block is density^2 * dt.
    pub fn process_noise(&self, dt: f64) -> Mat<15, 15> {
        let mut q = Mat::<15, 15>::zeros();
        set_block3(&mut q, 3, 3, &(M3::identity() * (self.accel_noise_density * self.accel_noise_density * dt)));
        set_block3(&mut q, 6, 6, &(M3::identity() * (self.gyro_noise_density * self.gyro_noise_density * dt)));
        set_block3(&mut q, 9, 9, &(M3::identity() * (self.accel_bias_random_walk * self.accel_bias_random_walk * dt)));
        set_block3(&mut q, 12, 12, &(M3::identity() * (self.gyro_bias_random_walk * self.gyro_bias_random_walk * dt)));
        q
    }
}
