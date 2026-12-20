//! Physical constants and sensor parameters shared by every filter in this crate.
//!
//! One copy only: `es_ekf` / `models::full_state_esekf`, `bare_es_ekf` and the replay binaries all
//! read these. Uses `core` only, so `bare_es_ekf` stays `no_std`-compatible.

use core::f64::consts::PI;

/// Standard gravity used to convert datasheet "g" figures to m/s^2.
pub const STANDARD_GRAVITY: f64 = 9.80665;

/// World (navigation-frame) magnetic field, tesla, frame x east, y north, z up:
/// 2 uT toward west, 22 uT north, 44.3 uT down. This is the field the simulator
/// (sim/RocketSimulation/rust_rocket_sim/src/device_sim.rs) generates. Replace with the World
/// Magnetic Model value for the test site before flying on real data.
pub const MAG_FIELD_WORLD: [f64; 3] = [-2.0e-6, 22.0e-6, -44.3e-6];

/// [`MAG_FIELD_WORLD`] as an nalgebra vector.
pub fn mag_field_world() -> nalgebra::Vector3<f64> {
    nalgebra::Vector3::new(MAG_FIELD_WORLD[0], MAG_FIELD_WORLD[1], MAG_FIELD_WORLD[2])
}

/// IMU noise characteristics of the VectorNav VN-200, from the datasheet
/// (https://www.vectornav.com/products/detail/vn-200):
///
///   - Accel noise density:         < 0.14 mg/sqrt(Hz)
///   - Accel in-run bias stability: < 0.04 mg
///   - Gyro noise density:            0.0035 deg/s/sqrt(Hz)
///   - Gyro in-run bias stability:  < 10 deg/hr (5 deg/hr typical)
///
/// The simulated IMU (device_sim.rs) uses matching values. The IMU rate varies by source (sim
/// 300 Hz, flight_data.csv 100 Hz, datasheet up to 1 kHz), so nothing here hardcodes it.
pub mod vn200 {
    use super::{PI, STANDARD_GRAVITY};

    /// Accel noise density [m/s^2/sqrt(Hz)]: 0.14 mg/sqrt(Hz).
    pub const ACCEL_NOISE_DENSITY: f64 = 0.14e-3 * STANDARD_GRAVITY;

    /// Gyro noise density [rad/s/sqrt(Hz)]: 0.0035 deg/s/sqrt(Hz).
    pub const GYRO_NOISE_DENSITY: f64 = 0.0035 * PI / 180.0;

    /// Accel in-run bias stability [m/s^2]: 0.04 mg.
    pub const ACCEL_BIAS_INSTABILITY: f64 = 0.04e-3 * STANDARD_GRAVITY;

    /// Gyro in-run bias stability [rad/s]: 10 deg/hr (datasheet worst case).
    pub const GYRO_BIAS_INSTABILITY: f64 = 10.0 / 3600.0 * PI / 180.0;

    /// Assumed correlation time [s] of the in-run bias wander. The datasheet gives bias
    /// *instability*, not a random-walk density; the first-order Gauss-Markov approximation
    /// converts one to the other as sigma_rw = instability / sqrt(tau).
    pub const BIAS_CORRELATION_TIME: f64 = 100.0;

    /// Accel bias random-walk density [m/s^2/sqrt(s)] = instability / sqrt(tau).
    pub const ACCEL_BIAS_RANDOM_WALK: f64 = ACCEL_BIAS_INSTABILITY / 10.0; // sqrt(100)

    /// Gyro bias random-walk density [rad/s/sqrt(s)] = instability / sqrt(tau).
    pub const GYRO_BIAS_RANDOM_WALK: f64 = GYRO_BIAS_INSTABILITY / 10.0; // sqrt(100)
}

#[cfg(test)]
mod tests {
    #[test]
    fn bias_random_walk_matches_correlation_time() {
        let root_tau = super::vn200::BIAS_CORRELATION_TIME.sqrt();
        assert!((super::vn200::ACCEL_BIAS_RANDOM_WALK * root_tau - super::vn200::ACCEL_BIAS_INSTABILITY).abs() < 1e-15);
        assert!((super::vn200::GYRO_BIAS_RANDOM_WALK * root_tau - super::vn200::GYRO_BIAS_INSTABILITY).abs() < 1e-15);
    }
}
