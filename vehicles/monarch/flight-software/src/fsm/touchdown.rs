//! Touchdown detection from the accelerometer: the engine is cut once the ground carries the vehicle.
//!
//! In free flight the accelerometer reads thrust over mass (gravity does not show). Standing on the
//! pad it reads 1 g whatever the engine does, because the legs carry the rest. After contact the
//! autopilot keeps asking for a slow sink, so the thrust command falls below the weight while the
//! accelerometer stays at 1 g. That gap, held for `HOLD_S` with the vehicle not rotating, is contact.
//!
//! The jolt of the impact is not used: combustion noise and valve steps look the same.
//!
//! Navigation height only gates the check. It must be within `ZONE_M` above the standing height, a
//! band wide enough for GPS height error; it never cuts the engine by itself.
//!
//! The numbers are tuned in the simulator. Vibration and the thrust calibration on the real vehicle
//! have to be checked with hotfire and tether data.

use crate::state::{PAD_COM_HEIGHT_M, STANDARD_GRAVITY_M_S2};
use nalgebra::Vector3;

/// Contact is only looked for below the standing height plus this [m].
pub const ZONE_M: f64 = 2.0;
/// Specific force the engine does not explain [m/s^2] before the ground must be carrying it.
const SUPPORT_M_S2: f64 = 1.0;
/// At rest the specific force is 1 g within this [m/s^2].
const REST_TOLERANCE_M_S2: f64 = 0.7;
/// At rest the body rate is below this [rad/s].
const REST_RATE_RAD_S: f64 = 0.1;
/// How long all of it must hold [s].
const HOLD_S: f64 = 0.15;
/// Smoothing of the accelerometer and gyro [s].
const SENSOR_TAU_S: f64 = 0.04;
/// The engine follows its command about this much later [s].
const THRUST_TAU_S: f64 = 0.15;
/// The thrust the command really gives is learned over this time, above the zone [s].
const SCALE_TAU_S: f64 = 1.0;
/// The learned thrust per commanded thrust stays within this of 1.
const SCALE_LIMIT: f64 = 0.3;

/// What the detector needs from one tick.
#[derive(Debug, Clone, Copy)]
pub struct TouchdownInput {
    /// Acquisition time of the IMU sample [s].
    pub imu_time: f64,
    pub accel: Vector3<f64>,
    pub gyro: Vector3<f64>,
    /// Last thrust command [N] and mass estimate [kg].
    pub thrust_n: f64,
    pub mass_kg: f64,
    /// Estimated height of the centre of mass [m].
    pub height_m: f64,
}

#[derive(Debug, Clone, Default)]
pub struct TouchdownDetector {
    last_time: Option<f64>,
    accel: Vector3<f64>,
    gyro: Vector3<f64>,
    /// Specific force the engine should be giving, after its lag [m/s^2].
    engine: f64,
    /// Learned real over commanded thrust, minus 1.
    scale_error: f64,
    held_s: f64,
}

fn smooth(dt: f64, tau: f64) -> f64 {
    1.0 - (-dt / tau).exp()
}

impl TouchdownDetector {
    /// Start over, for a new descent.
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Feed one tick; a repeated IMU sample changes nothing. True once the vehicle stands on the pad.
    pub fn update(&mut self, input: &TouchdownInput) -> bool {
        let commanded = input.thrust_n / input.mass_kg;
        let Some(last) = self.last_time else {
            self.last_time = Some(input.imu_time);
            (self.accel, self.gyro, self.engine) = (input.accel, input.gyro, commanded);
            return false;
        };
        let dt = input.imu_time - last;
        if !(dt > 0.0) {
            return self.held_s >= HOLD_S;
        }
        self.last_time = Some(input.imu_time);
        self.accel += (input.accel - self.accel) * smooth(dt, SENSOR_TAU_S);
        self.gyro += (input.gyro - self.gyro) * smooth(dt, SENSOR_TAU_S);
        self.engine += (commanded - self.engine) * smooth(dt, THRUST_TAU_S);

        let in_zone = input.height_m <= PAD_COM_HEIGHT_M + ZONE_M;
        if !in_zone && self.engine > 1.0 {
            // Certainly flying: what the accelerometer reads is the engine. Learn how far off the command is.
            let error = (self.accel.z / self.engine - 1.0).clamp(-SCALE_LIMIT, SCALE_LIMIT);
            self.scale_error += (error - self.scale_error) * smooth(dt, SCALE_TAU_S);
        }
        let support = self.accel.z - self.engine * (1.0 + self.scale_error);
        let standing = in_zone
            && support > SUPPORT_M_S2
            && (self.accel.norm() - STANDARD_GRAVITY_M_S2).abs() < REST_TOLERANCE_M_S2
            && self.gyro.norm() < REST_RATE_RAD_S;
        // A gap in the samples counts as at most one normal step, never as time spent standing.
        self.held_s = if standing { self.held_s + dt.min(0.02) } else { 0.0 };
        self.held_s >= HOLD_S
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MASS: f64 = 65.0;
    const G: f64 = STANDARD_GRAVITY_M_S2;

    /// Runs `seconds` at 100 Hz from `from`; returns when contact was reported.
    fn run(d: &mut TouchdownDetector, from: f64, seconds: f64, height: f64, make: impl Fn(f64) -> (f64, f64)) -> Option<f64> {
        (1..=(seconds * 100.0) as usize).map(|k| k as f64 * 0.01).find(|t| {
            let (accel_z, thrust_n) = make(*t);
            d.update(&TouchdownInput {
                imu_time: from + t,
                accel: Vector3::new(0.0, 0.0, accel_z),
                gyro: Vector3::zeros(),
                thrust_n,
                mass_kg: MASS,
                height_m: height,
            })
        })
    }

    #[test]
    fn standing_on_the_pad_with_falling_thrust_is_contact() {
        let mut d = TouchdownDetector::default();
        assert_eq!(run(&mut d, 0.0, 3.0, 10.0, |_| (G, MASS * G)), None);
        // The command falls from hover to 80 % over half a second; the legs carry the rest.
        let t = run(&mut d, 3.0, 2.0, 1.5, |t| (G, MASS * G * (1.0 - 0.4 * t).max(0.8)));
        assert!(t.is_some_and(|t| t < 0.8), "{t:?}");
    }

    #[test]
    fn flying_is_not_contact_even_with_a_badly_calibrated_engine() {
        for scale in [0.8, 1.0, 1.2] {
            let mut d = TouchdownDetector::default();
            // A descent that brakes and eases off; the engine gives `scale` times the command.
            let thrust = |t: f64| MASS * G * (1.0 + 0.15 * (2.0 * t).sin()) / scale;
            let flown = |t: f64| (thrust(t) * scale / MASS, thrust(t));
            assert_eq!(run(&mut d, 0.0, 5.0, 10.0, flown), None, "scale {scale}");
            assert_eq!(run(&mut d, 5.0, 5.0, 1.7, flown), None, "scale {scale}");
        }
    }

    #[test]
    fn contact_is_not_reported_high_above_the_pad() {
        let mut d = TouchdownDetector::default();
        assert_eq!(run(&mut d, 0.0, 3.0, PAD_COM_HEIGHT_M + ZONE_M + 0.1, |_| (G, 400.0)), None);
    }

    #[test]
    fn a_jolt_or_a_held_sample_is_not_contact() {
        let mut d = TouchdownDetector::default();
        run(&mut d, 0.0, 3.0, 10.0, |_| (G, MASS * G));
        assert_eq!(run(&mut d, 3.0, 1.0, 1.6, |t| (if (0.5..0.53).contains(&t) { 40.0 } else { G }, MASS * G)), None);
        let held = TouchdownInput {
            imu_time: 4.0,
            accel: Vector3::new(0.0, 0.0, G),
            gyro: Vector3::zeros(),
            thrust_n: 400.0,
            mass_kg: MASS,
            height_m: 1.5,
        };
        assert!((0..1000).all(|_| !d.update(&held)));
    }
}
