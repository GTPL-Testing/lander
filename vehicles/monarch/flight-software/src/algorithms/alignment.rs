//! Alignment on the pad: where navigation gets its first attitude, gyro bias and position.
//!
//! In Standby the vehicle stands still, so the averaged accelerometer points up, the averaged gyro is
//! its bias, and the magnetometer (or a surveyed heading) gives north. `PadAligner` averages the last
//! `WINDOW_BLOCKS` seconds in one-second blocks and gives a new solution every second, until the
//! vehicle is armed. A block in which the vehicle moved throws the window away and withdraws the
//! alignment, which blocks arming until the vehicle has stood still for a whole window again.
//!
//! What it cannot see: accelerometer bias and leaning legs look the same (5 mg is 0.3 deg of tilt),
//! and steel near the magnetometer bends the heading. The field's strength and dip are checked against
//! the site's, which catches gross errors only.

use crate::algorithms::navigator::NavigatorConfig;
use crate::state::{SensorData, PAD_COM_HEIGHT_M, STANDARD_GRAVITY_M_S2};
use nalgebra::{Matrix3, UnitQuaternion, Vector3};
use ndarray::{Array1, Array2};
use std::collections::VecDeque;

const BLOCK_S: f64 = 1.0;
const WINDOW_BLOCKS: usize = 5;
/// Fewer samples than this in a block is not a working IMU.
const MIN_BLOCK_SAMPLES: usize = 20;
/// Largest standard deviation within a block, per axis.
const ACCEL_STD_M_S2: f64 = 0.15;
const GYRO_STD_RAD_S: f64 = 0.01;
/// Largest change of a block's mean from the mean of the window so far.
const ACCEL_STEP_M_S2: f64 = 0.1;
const GYRO_STEP_RAD_S: f64 = 0.003;
/// One sample beyond these is movement, without waiting for the block to end.
const JOLT_ACCEL_M_S2: f64 = 1.0;
const JOLT_GYRO_RAD_S: f64 = 0.1;
/// The averaged accelerometer must read 1 g within this [m/s^2].
const GRAVITY_TOLERANCE_M_S2: f64 = 0.15;
/// A steady rate above this is rotation or a broken gyro, not bias [rad/s].
const GYRO_BIAS_LIMIT_RAD_S: f64 = 0.005;
/// Measured field against the site's: strength (fraction) and angle from vertical.
const FIELD_STRENGTH_TOLERANCE: f64 = 0.15;
const FIELD_DIP_TOLERANCE_DEG: f64 = 8.0;

/// One-sigma uncertainty handed to the filter.
const TILT_SIGMA_RAD: f64 = 0.01;
const HEADING_SIGMA_RAD: f64 = 0.05;
const VELOCITY_SIGMA_M_S: f64 = 0.02;
const ACCEL_BIAS_SIGMA_M_S2: f64 = 0.05;
const GYRO_BIAS_SIGMA_RAD_S: f64 = 2e-4;
const FIX_SIGMA_M: f64 = 0.3;
const NO_FIX_SIGMA_M: f64 = 0.5;

#[derive(Debug, Clone, PartialEq)]
pub struct Alignment {
    pub attitude: UnitQuaternion<f64>,
    pub gyro_bias: Vector3<f64>,
    pub position: Vector3<f64>,
    /// Position came from GPS or UWB, not from "standing on the pad".
    pub from_fix: bool,
}

impl Alignment {
    /// 16D nominal state and 15x15 covariance for `Navigator::align`.
    pub fn filter_state(&self) -> (Array1<f64>, Array2<f64>) {
        let (p, q, b) = (self.position, self.attitude.quaternion(), self.gyro_bias);
        let nominal = Array1::from(vec![
            p.x, p.y, p.z, 0.0, 0.0, 0.0, q.w, q.i, q.j, q.k, 0.0, 0.0, 0.0, b.x, b.y, b.z,
        ]);
        let position_sigma = if self.from_fix { FIX_SIGMA_M } else { NO_FIX_SIGMA_M };
        let mut covariance = Array2::zeros((15, 15));
        for (first, sigma) in [(0, position_sigma), (3, VELOCITY_SIGMA_M_S), (9, ACCEL_BIAS_SIGMA_M_S2), (12, GYRO_BIAS_SIGMA_RAD_S)] {
            for i in first..first + 3 {
                covariance[(i, i)] = sigma * sigma;
            }
        }
        // Tilt and heading are uncertain about navigation axes; the filter's attitude error is in body axes.
        let r = self.attitude.to_rotation_matrix().into_inner();
        let (tilt, heading) = (TILT_SIGMA_RAD.powi(2), HEADING_SIGMA_RAD.powi(2));
        let body = r.transpose() * Matrix3::from_diagonal(&Vector3::new(tilt, tilt, heading)) * r;
        for i in 0..3 {
            for j in 0..3 {
                covariance[(6 + i, 6 + j)] = body[(i, j)];
            }
        }
        (nominal, covariance)
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum AlignmentUpdate {
    /// Nothing new.
    Collecting,
    Aligned(Alignment),
    /// Any earlier alignment is void: the vehicle moved, or the averages make no sense.
    Lost(String),
}

#[derive(Debug, Clone, Default)]
struct Mean {
    n: usize,
    sum: Vector3<f64>,
    squares: Vector3<f64>,
}

impl Mean {
    fn add(&mut self, v: Vector3<f64>) {
        self.n += 1;
        self.sum += v;
        self.squares += v.component_mul(&v);
    }

    fn merge(&mut self, other: &Self) {
        self.n += other.n;
        self.sum += other.sum;
        self.squares += other.squares;
    }

    fn mean(&self) -> Option<Vector3<f64>> {
        (self.n > 0).then(|| self.sum / self.n as f64)
    }

    /// Largest standard deviation of the three axes.
    fn std(&self) -> f64 {
        self.mean().map_or(0.0, |m| (self.squares / self.n as f64 - m.component_mul(&m)).max().max(0.0).sqrt())
    }
}

#[derive(Debug, Clone, Default)]
struct Block {
    accel: Mean,
    gyro: Mean,
    mag: Mean,
    gps: Mean,
    uwb: Mean,
}

impl Block {
    fn merge(&mut self, other: &Self) {
        self.accel.merge(&other.accel);
        self.gyro.merge(&other.gyro);
        self.mag.merge(&other.mag);
        self.gps.merge(&other.gps);
        self.uwb.merge(&other.uwb);
    }
}

#[derive(Debug, Clone, Default)]
pub struct PadAligner {
    /// Heading of body +x in degrees clockwise from true north, if it was surveyed. Used instead of
    /// the magnetometer.
    pub known_heading_deg: Option<f64>,
    window: VecDeque<Block>,
    block: Block,
    block_start: Option<f64>,
    last_sample: Option<f64>,
    last_gps: Option<f64>,
    last_uwb: Option<f64>,
    /// Why there is no alignment, for the operator. Changes only when the reason does.
    status: String,
}

impl PadAligner {
    /// Throw away what was collected. The heading setting stays.
    pub fn restart(&mut self) {
        *self = Self { known_heading_deg: self.known_heading_deg, ..Self::default() };
    }

    pub fn status(&self) -> &str {
        if self.status.is_empty() { "standing still for 5 s is needed" } else { &self.status }
    }

    /// Feed one tick of validated sensor data, in Standby.
    pub fn update(&mut self, data: &SensorData, site: &NavigatorConfig) -> AlignmentUpdate {
        self.collect_fixes(data);
        let Some(imu) = data.imu_data.as_ref().filter(|imu| self.last_sample.map_or(true, |last| imu.timestamp_s > last)) else {
            return AlignmentUpdate::Collecting;
        };
        let gap = self.last_sample.map_or(0.0, |last| imu.timestamp_s - last);
        self.last_sample = Some(imu.timestamp_s);
        if gap > 0.5 * BLOCK_S {
            return self.lose("IMU samples were missing".to_string());
        }
        let (accel, gyro) = (Vector3::from(imu.accel), Vector3::from(imu.gyro));
        if (accel.norm() - STANDARD_GRAVITY_M_S2).abs() > JOLT_ACCEL_M_S2 || gyro.norm() > JOLT_GYRO_RAD_S {
            return self.lose("the vehicle moved".to_string());
        }
        let start = *self.block_start.get_or_insert(imu.timestamp_s);
        self.block.accel.add(accel);
        self.block.gyro.add(gyro);
        if let Some(mag) = imu.mag {
            self.block.mag.add(Vector3::from(mag));
        }
        if imu.timestamp_s - start < BLOCK_S {
            return AlignmentUpdate::Collecting;
        }

        let block = std::mem::take(&mut self.block);
        self.block_start = None;
        if block.accel.n < MIN_BLOCK_SAMPLES {
            return self.lose("too few IMU samples".to_string());
        }
        let mut before = Block::default();
        self.window.iter().for_each(|b| before.merge(b));
        let stepped = |now: &Mean, before: &Mean, limit: f64| match (now.mean(), before.mean()) {
            (Some(now), Some(before)) => (now - before).norm() > limit,
            _ => false,
        };
        if block.accel.std() > ACCEL_STD_M_S2
            || block.gyro.std() > GYRO_STD_RAD_S
            || stepped(&block.accel, &before.accel, ACCEL_STEP_M_S2)
            || stepped(&block.gyro, &before.gyro, GYRO_STEP_RAD_S)
        {
            return self.lose("the vehicle moved".to_string());
        }
        self.window.push_back(block);
        if self.window.len() > WINDOW_BLOCKS {
            self.window.pop_front();
        }
        if self.window.len() < WINDOW_BLOCKS {
            return AlignmentUpdate::Collecting;
        }
        let mut all = Block::default();
        self.window.iter().for_each(|b| all.merge(b));
        match solve(&all, site, self.known_heading_deg) {
            Ok(alignment) => {
                self.status.clear();
                AlignmentUpdate::Aligned(alignment)
            }
            Err(reason) => self.lose(reason),
        }
    }

    /// Each fix once, as in the navigator.
    fn collect_fixes(&mut self, data: &SensorData) {
        let is_new = |stamp: Option<f64>, last: Option<f64>| stamp.map_or(true, |t| last.map_or(true, |last| t > last));
        let finite = |fix: &[f64; 3]| fix.iter().all(|v| v.is_finite());
        if let Some(fix) = data.gps_data.filter(finite).filter(|_| is_new(data.gps_acquired_at, self.last_gps)) {
            self.block.gps.add(fix.into());
            self.last_gps = data.gps_acquired_at;
        }
        // As in the navigator, a UWB fix without an acquisition time is not used.
        if let Some(fix) = data.uwb_data.filter(finite).filter(|_| data.uwb_acquired_at.is_some() && is_new(data.uwb_acquired_at, self.last_uwb)) {
            self.block.uwb.add(fix.into());
            self.last_uwb = data.uwb_acquired_at;
        }
    }

    fn lose(&mut self, reason: String) -> AlignmentUpdate {
        self.window.clear();
        self.block = Block::default();
        self.block_start = None;
        self.status = reason.clone();
        AlignmentUpdate::Lost(reason)
    }
}

fn solve(all: &Block, site: &NavigatorConfig, known_heading_deg: Option<f64>) -> Result<Alignment, String> {
    let (Some(accel), Some(gyro_bias)) = (all.accel.mean(), all.gyro.mean()) else {
        return Err("no IMU samples".to_string());
    };
    if (accel.norm() - STANDARD_GRAVITY_M_S2).abs() > GRAVITY_TOLERANCE_M_S2 {
        return Err(format!("the accelerometer reads {:.2} m/s^2 at rest", accel.norm()));
    }
    if gyro_bias.norm() > GYRO_BIAS_LIMIT_RAD_S {
        return Err(format!("the gyro reads {:.2} deg/s at rest", gyro_bias.norm().to_degrees()));
    }

    let attitude = if let Some(heading_deg) = known_heading_deg {
        // Level first, then turn about the vertical until body +x points to the surveyed azimuth.
        let level = UnitQuaternion::rotation_between(&accel, &Vector3::z()).ok_or("the vehicle is upside down")?;
        let x = level * Vector3::x();
        let yaw = std::f64::consts::FRAC_PI_2 - heading_deg.to_radians();
        UnitQuaternion::from_axis_angle(&Vector3::z_axis(), yaw - x.y.atan2(x.x)) * level
    } else {
        let field = Vector3::from(site.mag_field_enu_t);
        let mag = all.mag.mean().filter(|_| site.use_magnetometer)
            .ok_or("no magnetometer and no surveyed heading")?;
        let strength = mag.norm() / field.norm();
        if !((strength - 1.0).abs() <= FIELD_STRENGTH_TOLERANCE) {
            return Err(format!("the magnetic field is {:.0}% of the site's", strength * 100.0));
        }
        let dip_error = (mag.angle(&accel) - field.angle(&Vector3::z())).to_degrees();
        if !(dip_error.abs() <= FIELD_DIP_TOLERANCE_DEG) {
            return Err(format!("the magnetic field dips {:.0} deg off the site's", dip_error.abs()));
        }
        Estimation::triad(&accel, &mag, &field).ok_or("the magnetic field gives no heading")?
    };

    let fix = all.uwb.mean().or_else(|| all.gps.mean().map(|antenna| antenna - attitude * Vector3::from(site.gps_antenna_offset_m)));
    Ok(Alignment {
        attitude,
        gyro_bias,
        position: fix.unwrap_or(Vector3::new(0.0, 0.0, PAD_COM_HEIGHT_M)),
        from_fix: fix.is_some(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::ImuSample;

    const DT: f64 = 0.01;
    const BIAS: [f64; 3] = [1e-3, -2e-3, 5e-4];

    fn still(t: f64, attitude: &UnitQuaternion<f64>, site: &NavigatorConfig) -> SensorData {
        let body = |v: Vector3<f64>| -> [f64; 3] { (attitude.inverse() * v).into() };
        // A little deterministic jitter in place of noise.
        let wiggle = 0.02 * (t * 700.0).sin();
        SensorData {
            timestamp: t,
            imu_data: Some(ImuSample {
                mag: Some(body(site.mag_field_enu_t.into())),
                ..ImuSample::new(t, body(Vector3::new(wiggle, 0.0, STANDARD_GRAVITY_M_S2)), BIAS)
            }),
            gps_data: None,
            gps_acquired_at: None,
            uwb_acquired_at: None,
            uwb_data: None,
            lidar: None,
            chamber_pressure: None,
            tank_pressure: None,
        }
    }

    /// Run until something other than Collecting happens, at most `limit` seconds.
    fn run(aligner: &mut PadAligner, site: &NavigatorConfig, from: f64, limit: f64, make: impl Fn(f64) -> SensorData) -> (f64, AlignmentUpdate) {
        let mut t = from;
        while t < from + limit {
            t += DT;
            let update = aligner.update(&make(t), site);
            if update != AlignmentUpdate::Collecting {
                return (t, update);
            }
        }
        (t, AlignmentUpdate::Collecting)
    }

    fn aligned(update: AlignmentUpdate) -> Alignment {
        match update {
            AlignmentUpdate::Aligned(a) => a,
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn finds_any_heading_a_small_tilt_and_the_gyro_bias() {
        let site = NavigatorConfig::default();
        for heading in [-170.0_f64, -90.0, 0.0, 35.0, 179.0] {
            let truth = UnitQuaternion::from_euler_angles(0.02, -0.03, heading.to_radians());
            let (t, update) = run(&mut PadAligner::default(), &site, 0.0, 10.0, |t| still(t, &truth, &site));
            let a = aligned(update);
            assert!((5.0..5.2).contains(&t), "took {t} s");
            assert!(a.attitude.angle_to(&truth) < 1e-3, "heading {heading}: off by {} rad", a.attitude.angle_to(&truth));
            assert!((a.gyro_bias - Vector3::from(BIAS)).norm() < 1e-9);
            assert_eq!((a.position, a.from_fix), (Vector3::new(0.0, 0.0, PAD_COM_HEIGHT_M), false));
        }
    }

    #[test]
    fn a_surveyed_heading_replaces_the_magnetometer() {
        let site = NavigatorConfig::default();
        // Body +x to the south-west: 225 deg clockwise from north, -135 deg from east.
        let truth = UnitQuaternion::from_euler_angles(0.01, 0.02, (-135.0_f64).to_radians());
        let without_mag = |t| {
            let mut data = still(t, &truth, &site);
            data.imu_data.as_mut().unwrap().mag = None;
            data
        };
        let (_, update) = run(&mut PadAligner::default(), &site, 0.0, 10.0, without_mag);
        assert!(matches!(update, AlignmentUpdate::Lost(ref r) if r.contains("no magnetometer")), "{update:?}");
        let mut aligner = PadAligner { known_heading_deg: Some(225.0), ..Default::default() };
        let a = aligned(run(&mut aligner, &site, 0.0, 10.0, without_mag).1);
        assert!(a.attitude.angle_to(&truth) < 2e-3, "off by {} rad", a.attitude.angle_to(&truth));
    }

    #[test]
    fn movement_withdraws_the_alignment_until_it_is_still_again() {
        let site = NavigatorConfig::default();
        let level = UnitQuaternion::identity();
        let mut aligner = PadAligner::default();
        aligned(run(&mut aligner, &site, 0.0, 10.0, |t| still(t, &level, &site)).1);
        // A knock.
        let mut knock = still(5.5, &level, &site);
        knock.imu_data.as_mut().unwrap().gyro = [0.3, 0.0, 0.0];
        assert!(matches!(aligner.update(&knock, &site), AlignmentUpdate::Lost(_)));
        assert!(aligner.status().contains("moved"));
        let (t, update) = run(&mut aligner, &site, 5.5, 10.0, |t| still(t, &level, &site));
        aligned(update);
        assert!(t > 10.5, "aligned again at {t} s, before a whole window");

        // Leaning over slowly, about 1 deg/s: no single sample stands out.
        let (_, update) = run(&mut aligner, &site, t, 5.0, |now| {
            still(now, &UnitQuaternion::from_euler_angles((now - t) * 0.02, 0.0, 0.0), &site)
        });
        assert!(matches!(update, AlignmentUpdate::Lost(_)), "{update:?}");
    }

    #[test]
    fn a_wrong_field_a_bad_accelerometer_and_a_bad_gyro_are_refused() {
        let site = NavigatorConfig::default();
        let level = UnitQuaternion::identity();
        let refused = |change: fn(&mut ImuSample)| {
            let make = |t| {
                let mut data = still(t, &level, &site);
                change(data.imu_data.as_mut().unwrap());
                data
            };
            match run(&mut PadAligner::default(), &site, 0.0, 10.0, make).1 {
                AlignmentUpdate::Lost(reason) => reason,
                other => panic!("{other:?}"),
            }
        };
        assert!(refused(|s| s.mag = s.mag.map(|m| m.map(|v| v * 1.3))).contains("130%"));
        assert!(refused(|s| s.mag = s.mag.map(|m| [m[0], m[2], m[1]])).contains("dips"));
        assert!(refused(|s| s.accel[2] += 0.3).contains("accelerometer"));
        assert!(refused(|s| s.gyro = [0.0, 0.0, 0.02]).contains("gyro"));
    }

    #[test]
    fn position_is_the_average_fix_without_the_antenna_offset() {
        let site = NavigatorConfig { gps_antenna_offset_m: [0.2, 0.0, 1.0], ..Default::default() };
        let truth = UnitQuaternion::from_euler_angles(0.0, 0.0, std::f64::consts::FRAC_PI_2);
        let with_gps = |t: f64| SensorData {
            gps_data: Some([0.5, 0.2 + 0.1 * if (t * 5.0) as i64 % 2 == 0 { 1.0 } else { -1.0 }, 2.5]),
            gps_acquired_at: Some((t * 5.0).floor() / 5.0),
            ..still(t, &truth, &site)
        };
        let a = aligned(run(&mut PadAligner::default(), &site, 0.0, 10.0, with_gps).1);
        assert!(a.from_fix);
        assert!((a.position - Vector3::new(0.5, 0.0, 1.5)).norm() < 0.02, "{:?}", a.position);
    }
}
