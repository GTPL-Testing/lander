//! Touchdown detection from the accelerometer: the engine is cut once the ground carries the vehicle.
//!
//! In free flight the accelerometer reads thrust over mass (gravity does not show). Standing on the
//! pad it reads 1 g whatever the engine does, because the legs carry the rest. After contact the
//! autopilot keeps asking for a slow sink, so the thrust command falls below the weight while the
//! accelerometer stays at 1 g. That gap, with the vehicle not rotating, is contact.
//!
//! The jolt of the impact is not used: combustion noise and valve steps look the same.
//!
//! The engine keeps running until this fires, and it shakes the accelerometer. So the test is on
//! averages, and time that looks like standing is added up while time that does not is taken off:
//! single bad samples delay the cut, they do not start it over.
//!
//! Navigation height sets how much proof is needed, because it can be metres off. Near the pad the
//! short test counts. Up to `FAR_ZONE_M` a longer one with a larger gap and a low estimated speed is
//! needed. Above that nothing is contact, and the operator has to abort.
//!
//! The numbers are tuned in the simulator. Vibration and the thrust calibration on the real vehicle
//! have to be checked with hotfire and tether data.

use crate::state::{PAD_COM_HEIGHT_M, STANDARD_GRAVITY_M_S2};
use nalgebra::Vector3;

/// Below the standing height plus this [m], the short test is enough.
pub const ZONE_M: f64 = 2.0;
/// Below the standing height plus this [m], the long test is.
pub const FAR_ZONE_M: f64 = 10.0;
/// Specific force the engine does not explain [m/s^2] before the ground must be carrying it.
const SUPPORT_M_S2: f64 = 1.0;
const FAR_SUPPORT_M_S2: f64 = 2.0;
/// The long test also needs the estimated speed below this [m/s]. A descent is faster up there.
const FAR_SPEED_M_S: f64 = 1.5;
/// At rest the specific force is 1 g within this [m/s^2].
const REST_TOLERANCE_M_S2: f64 = 0.7;
/// At rest the body rate is below this [rad/s].
const REST_RATE_RAD_S: f64 = 0.1;
/// How much longer it must have looked like standing than not [s].
const HOLD_S: f64 = 0.15;
const FAR_HOLD_S: f64 = 1.0;
/// Averaging of the accelerometer, the gyro and the engine's share alike [s].
const SENSOR_TAU_S: f64 = 0.15;
/// The engine follows its command about this much later [s].
const THRUST_TAU_S: f64 = 0.15;
/// The thrust the command really gives is learned over this time, well above the pad [s].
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
    /// Estimated speed [m/s].
    pub speed_m_s: f64,
    /// In Descent. Before it, only the engine is learned.
    pub descending: bool,
}

#[derive(Debug, Clone, Default)]
pub struct TouchdownDetector {
    last_time: Option<f64>,
    accel: Vector3<f64>,
    gyro: Vector3<f64>,
    /// Specific force the engine should be giving, after its lag, and its average [m/s^2].
    engine: f64,
    engine_average: f64,
    /// Learned real over commanded thrust, minus 1.
    scale_error: f64,
    held_s: f64,
    far_held_s: f64,
}

fn smooth(dt: f64, tau: f64) -> f64 {
    1.0 - (-dt / tau).exp()
}

impl TouchdownDetector {
    /// Start over, for a new flight.
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Feed one tick; a repeated IMU sample changes nothing. True once the vehicle stands on the pad.
    pub fn update(&mut self, input: &TouchdownInput) -> bool {
        let commanded = input.thrust_n / input.mass_kg;
        let Some(last) = self.last_time else {
            self.last_time = Some(input.imu_time);
            (self.accel, self.gyro, self.engine, self.engine_average) = (input.accel, input.gyro, commanded, commanded);
            return false;
        };
        let dt = input.imu_time - last;
        if !(dt > 0.0) {
            return input.descending && self.standing();
        }
        self.last_time = Some(input.imu_time);
        self.accel += (input.accel - self.accel) * smooth(dt, SENSOR_TAU_S);
        self.gyro += (input.gyro - self.gyro) * smooth(dt, SENSOR_TAU_S);
        self.engine += (commanded - self.engine) * smooth(dt, THRUST_TAU_S);

        // An engine that answers faster than assumed must not look like the ground when the command rises.
        let engine = self.engine.max(commanded);
        self.engine_average += (engine - self.engine_average) * smooth(dt, SENSOR_TAU_S);

        let above_pad = input.height_m - PAD_COM_HEIGHT_M;
        // Learn how far off the thrust command is, but only while certainly flying: a vehicle that
        // stands on the pad and thinks it is higher would learn the contact away.
        let flying = above_pad > if input.descending { FAR_ZONE_M } else { ZONE_M };
        if flying && self.engine_average > 1.0 {
            let error = (self.accel.z / self.engine_average - 1.0).clamp(-SCALE_LIMIT, SCALE_LIMIT);
            self.scale_error += (error - self.scale_error) * smooth(dt, SCALE_TAU_S);
        }
        let support = self.accel.z - self.engine_average * (1.0 + self.scale_error);
        let at_rest = input.descending
            && (self.accel.norm() - STANDARD_GRAVITY_M_S2).abs() < REST_TOLERANCE_M_S2
            && self.gyro.norm() < REST_RATE_RAD_S;
        let near = at_rest && above_pad <= ZONE_M && support > SUPPORT_M_S2;
        let far = at_rest && above_pad <= FAR_ZONE_M && support > FAR_SUPPORT_M_S2 && input.speed_m_s < FAR_SPEED_M_S;
        // A gap in the samples counts as at most one normal step, never as time spent standing.
        let step = dt.min(0.02);
        for (held, limit, yes) in [(&mut self.held_s, HOLD_S, near), (&mut self.far_held_s, FAR_HOLD_S, far)] {
            *held = (*held + if yes { step } else { -step }).clamp(0.0, limit);
        }
        self.standing()
    }

    fn standing(&self) -> bool {
        self.held_s >= HOLD_S || self.far_held_s >= FAR_HOLD_S
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MASS: f64 = 65.0;
    const G: f64 = STANDARD_GRAVITY_M_S2;

    struct Flight {
        height: f64,
        speed: f64,
        descending: bool,
        /// Vibration on each axis, rms [m/s^2].
        vibration: f64,
        seed: u64,
    }

    const DESCENT: Flight = Flight { height: 10.0, speed: 0.0, descending: true, vibration: 0.0, seed: 1 };

    /// Runs `seconds` at 100 Hz from `from`; returns when contact was reported.
    fn run(d: &mut TouchdownDetector, from: f64, seconds: f64, flight: Flight, make: impl Fn(f64) -> (f64, f64)) -> Option<f64> {
        let mut random = flight.seed.wrapping_mul(0x9E37_79B9_7F4A_7C15);
        // Sum of 12 uniform numbers: close to a normal distribution with variance 1.
        let mut noise = || {
            flight.vibration
                * (0..12).map(|_| {
                    random ^= random << 13;
                    random ^= random >> 7;
                    random ^= random << 17;
                    random as f64 / u64::MAX as f64 - 0.5
                }).sum::<f64>()
        };
        (1..=(seconds * 100.0) as usize).map(|k| k as f64 * 0.01).find(|t| {
            let (accel_z, thrust_n) = make(*t);
            d.update(&TouchdownInput {
                imu_time: from + t,
                accel: Vector3::new(noise(), noise(), accel_z + noise()),
                gyro: Vector3::zeros(),
                thrust_n,
                mass_kg: MASS,
                height_m: PAD_COM_HEIGHT_M + flight.height,
                speed_m_s: flight.speed,
                descending: flight.descending,
            })
        })
    }

    /// A detector that has flown for 3 s at 50 m with an engine that gives `scale` times the command.
    fn flown(scale: f64) -> TouchdownDetector {
        let mut d = TouchdownDetector::default();
        assert_eq!(run(&mut d, 0.0, 3.0, Flight { height: 48.0, descending: false, ..DESCENT }, |_| (G, MASS * G / scale)), None);
        d
    }

    #[test]
    fn standing_on_the_pad_with_falling_thrust_is_contact() {
        // The command falls from hover to 80 % over half a second; the legs carry the rest.
        let t = run(&mut flown(1.0), 3.0, 2.0, Flight { height: 0.0, ..DESCENT }, |t| (G, MASS * G * (1.0 - 0.4 * t).max(0.8)));
        assert!(t.is_some_and(|t| t < 1.0), "{t:?}");
    }

    /// The engine is still running and shaking the vehicle when this has to work.
    #[test]
    fn vibration_delays_the_cut_but_does_not_prevent_it() {
        for (vibration, limit) in [(2.0, 1.0), (4.0, 2.0), (6.0, 4.0)] {
            for seed in 1..=20 {
                let t = run(&mut flown(1.0), 3.0, 30.0, Flight { height: 0.0, vibration, seed, ..DESCENT }, |_| (G, 0.65 * MASS * G));
                assert!(t.is_some_and(|t| t < limit), "{vibration} m/s^2, seed {seed}: {t:?}");
            }
        }
    }

    #[test]
    fn flying_is_not_contact_even_with_a_badly_calibrated_engine_and_vibration() {
        for scale in [0.8, 1.0, 1.2] {
            for (vibration, seed) in [(0.0, 1), (4.0, 1), (4.0, 2), (4.0, 3)] {
                let mut d = flown(scale);
                // A descent that brakes and eases off; the engine gives `scale` times the command.
                let thrust = |t: f64| MASS * G * (1.0 + 0.15 * (2.0 * t).sin()) / scale;
                let felt = |t: f64| (thrust(t) * scale / MASS, thrust(t));
                assert_eq!(run(&mut d, 3.0, 10.0, Flight { height: 5.0, vibration, seed, ..DESCENT }, felt), None, "scale {scale}");
                assert_eq!(run(&mut d, 13.0, 10.0, Flight { height: 0.2, vibration, seed, ..DESCENT }, felt), None, "scale {scale}");
            }
        }
    }

    #[test]
    fn a_height_that_is_metres_off_needs_the_long_test() {
        let on_pad = |height, speed| run(&mut flown(1.0), 3.0, 20.0, Flight { height, speed, ..DESCENT }, |_| (G, 0.65 * MASS * G));
        let t = on_pad(5.0, 0.3);
        assert!(t.is_some_and(|t| (1.0..2.0).contains(&t)), "{t:?}");
        assert_eq!(on_pad(5.0, 3.0), None, "moving");
        assert_eq!(on_pad(FAR_ZONE_M + 0.1, 0.0), None, "high up");
        // Before the descent nothing is contact.
        let mut d = flown(1.0);
        assert_eq!(run(&mut d, 3.0, 5.0, Flight { height: 0.0, descending: false, ..DESCENT }, |_| (G, 0.65 * MASS * G)), None);
    }

    #[test]
    fn a_rising_command_is_not_contact_if_the_engine_answers_at_once() {
        let mut d = flown(1.0);
        let braking = |t: f64| { let a = if t < 0.5 { 0.6 * G } else { G }; (a, MASS * a) };
        assert_eq!(run(&mut d, 3.0, 3.0, Flight { height: 0.1, ..DESCENT }, braking), None);
    }

    #[test]
    fn a_jolt_or_a_held_sample_is_not_contact() {
        let mut d = flown(1.0);
        let jolt = |t: f64| (if (0.5..0.53).contains(&t) { 40.0 } else { G }, MASS * G);
        assert_eq!(run(&mut d, 3.0, 1.0, Flight { height: 0.1, ..DESCENT }, jolt), None);
        let held = TouchdownInput {
            imu_time: 4.0,
            accel: Vector3::new(0.0, 0.0, G),
            gyro: Vector3::zeros(),
            thrust_n: 400.0,
            mass_kg: MASS,
            height_m: 1.5,
            speed_m_s: 0.0,
            descending: true,
        };
        assert!((0..1000).all(|_| !d.update(&held)));
    }
}
