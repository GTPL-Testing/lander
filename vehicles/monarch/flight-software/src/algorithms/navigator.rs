//! Lander navigation on the canonical ES-EKF, `gnc/navigation/estimation` (Hamilton quaternions, body-frame
//! attitude error, Joseph-form update, reset Jacobian, GPS antenna lever arm, ENU navigation frame).
//!
//! Only measurements that actually arrived are fused:
//! - The filter predicts only when a new IMU sample arrives (newer timestamp than the last one), over
//!   the time between samples, with process noise that grows with that time. A held or missing sample
//!   skips the prediction; once no new sample has arrived for `imu_gap_degraded_s` the navigator
//!   reports itself degraded (`is_degraded`).
//! - UWB fixes must carry a fresh acquisition time (`uwb_acquired_at`). GPS fixes are fused with
//!   the antenna lever arm, once each when the source stamps them (`gps_acquired_at`), so a fix held
//!   between receiver updates is not fused again every tick.
//! - A downward lidar, if one is configured, sets the height over flat ground. While it does, the
//!   heights of GPS and UWB hardly count: GPS height can be metres off, and the filter cannot follow both.
//! - The magnetometer only corrects heading (yaw), with a realistic noise and a configurable field.
use nalgebra::{Quaternion, UnitQuaternion};
use ndarray::{Array1, Array2};
use Estimation::{Esekf, ImuDensities, LidarConfig, Mat, Nominal, Quat, V3, horizontal_heading, initial_covariance};

use crate::mcap_logger::{MeasurementLog, NavigationLog};
use crate::state::{SensorData, VehicleState};

/// With lidar ranges coming in, GPS and UWB heights are fused with this uncertainty [m].
const HEIGHT_SIGMA_WITH_LIDAR_M: f64 = 10.0;
/// They count again this long after the last fused range [s].
const LIDAR_HOLDS_HEIGHT_S: f64 = 0.5;

/// How the vehicle's lidar is mounted and how good it is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LidarMounting {
    /// `ground_z` is the pad: 0 in the navigation frame.
    pub config: LidarConfig,
    /// For samples that do not bring their own [m].
    pub sigma_m: f64,
    /// Oldest range still fused [s].
    pub max_age_s: f64,
    /// After this many ranges in a row fail the innovation gate, the height is taken to be wrong and
    /// not the lidar: its uncertainty is widened so the next range is accepted. 0 disables that.
    pub max_rejected: u32,
}

/// Navigation tuning and site constants.
#[derive(Debug, Clone, PartialEq)]
pub struct NavigatorConfig {
    /// IMU noise densities for the process noise (VN-300 datasheet by default).
    pub imu: ImuDensities,
    /// Earth's magnetic field at the launch site, navigation frame (east, north, up) [T].
    /// Default: the value the simulator uses (Estimation::mag_field_enu). Set it from the NOAA WMM
    /// calculator for the site before flight.
    pub mag_field_enu_t: [f64; 3],
    /// Magnetometer noise plus disturbance, per axis [T]. The VN-300's own noise is of order 100 nT;
    /// motor currents, wiring and structure add more, so the default is 0.5 uT. Heading sigma is this
    /// divided by the horizontal field strength (about 1.3 degrees at 22 uT).
    pub mag_noise_t: f64,
    /// Fuse the magnetometer (heading only).
    pub use_magnetometer: bool,
    /// UWB position fix standard deviation, per axis [m].
    pub uwb_sigma_m: f64,
    /// Oldest UWB fix still fused [s].
    pub uwb_max_age_s: f64,
    /// Oldest stamped GPS fix that is still fused [s].
    pub gps_max_age_s: f64,
    /// After this many position fixes in a row fail the innovation gate, the filter is taken to
    /// have lost the vehicle: position and velocity uncertainty are widened to cover the
    /// innovation so the next fix is accepted. 0 disables recovery.
    pub max_rejected_position_fixes: u32,
    /// GPS position fix standard deviation, east/north/up [m].
    pub gps_sigma_m: [f64; 3],
    /// GPS antenna position in the body frame, relative to the navigation reference point [m].
    pub gps_antenna_offset_m: [f64; 3],
    /// None: ranges are ignored. No lidar has been chosen for Monarch.
    pub lidar: Option<LidarMounting>,
    /// Time without a new IMU sample after which navigation is reported degraded [s].
    pub imu_gap_degraded_s: f64,
    /// Initial position standard deviation used by `initialize` [m].
    pub initial_position_sigma_m: f64,
}

impl Default for NavigatorConfig {
    fn default() -> Self {
        let field = Estimation::mag_field_enu();
        Self {
            imu: ImuDensities::vn200(),
            mag_field_enu_t: [field.x, field.y, field.z],
            mag_noise_t: 0.5e-6,
            use_magnetometer: true,
            uwb_sigma_m: 0.1,
            uwb_max_age_s: 0.25,
            gps_max_age_s: crate::state::MAX_POSITION_AGE_S,
            max_rejected_position_fixes: 5,
            // Same variance as before (0.2 m^2 per axis).
            gps_sigma_m: [0.2_f64.sqrt(); 3],
            gps_antenna_offset_m: [0.0; 3],
            lidar: None,
            imu_gap_degraded_s: 0.05,
            initial_position_sigma_m: 0.5,
        }
    }
}

pub struct Navigator {
    filter: Esekf,
    config: NavigatorConfig,
    /// Process noise density [per second]; Q for a step of dt is this times dt.
    process_noise_density: Mat<15, 15>,
    last_update: Option<f64>,
    last_uwb: Option<f64>,
    last_gps: Option<f64>,
    last_lidar: Option<f64>,
    /// When a range was last fused.
    lidar_fused_at: Option<f64>,
    rejected_ranges: u32,
    rejected_position_fixes: u32,
    /// Number of times the position estimate was re-opened after consecutive gate rejections.
    pub position_recoveries: u32,
    last_imu_time: Option<f64>,
    last_gyro: V3,
    /// Measurements the last update was offered, for the recording.
    measurements: Vec<MeasurementLog>,
    degraded: bool,
    /// Reported in VehicleState; the FSM overwrites both with its own mass estimate.
    mass: f64,
    dry_mass: f64,
}

impl Navigator {
    pub fn new() -> Self {
        Self::with_config(NavigatorConfig::default())
    }

    pub fn with_config(config: NavigatorConfig) -> Self {
        let defaults = VehicleState::default();
        let x = Nominal { p: V3::zeros(), v: V3::zeros(), q: Quat::identity(), ab: V3::zeros(), wb: V3::zeros() };
        let p = initial_covariance(config.initial_position_sigma_m);
        let process_noise_density = config.imu.process_noise(1.0);
        Self {
            // The ImuSpec inside Esekf is not used: predictions pass their own dt-scaled Q.
            filter: Esekf::new(x, p, Estimation::ImuSpec::vn200(500.0)),
            config,
            process_noise_density,
            last_update: None,
            last_uwb: None,
            last_gps: None,
            last_lidar: None,
            lidar_fused_at: None,
            rejected_ranges: 0,
            rejected_position_fixes: 0,
            position_recoveries: 0,
            last_imu_time: None,
            last_gyro: V3::zeros(),
            measurements: Vec::new(),
            degraded: true,
            mass: defaults.mass,
            dry_mass: defaults.dry_mass,
        }
    }

    pub fn config(&self) -> &NavigatorConfig {
        &self.config
    }

    /// Change tuning or site constants. Takes effect from the next update.
    pub fn config_mut(&mut self) -> &mut NavigatorConfig {
        &mut self.config
    }

    pub fn filter(&self) -> &Esekf {
        &self.filter
    }

    /// True while no new IMU sample has arrived for `imu_gap_degraded_s` (or none ever).
    pub fn is_degraded(&self) -> bool {
        self.degraded
    }

    pub fn update(&mut self, sensor_data: &SensorData, dt: f64, _in_prelaunch: bool) -> Option<VehicleState> {
        let now = sensor_data.timestamp;
        if let Some(last) = self.last_update {
            if now - last < dt - 1e-6 {
                return None;
            }
        }
        self.last_update = Some(now);
        self.measurements.clear();

        // 1. Prediction, only on a new IMU sample, over the time since the previous one.
        let mut new_imu = None;
        if let Some(sample) = sensor_data.imu_data.as_ref() {
            let t = sample.timestamp_s;
            if t.is_finite() && self.last_imu_time.map_or(true, |last| t > last) {
                let step = self.last_imu_time.map_or(dt, |last| t - last);
                let accel = V3::from(sample.accel);
                let gyro = V3::from(sample.gyro);
                let q = self.process_noise_density * step;
                if self.filter.predict_with_noise(&accel, &gyro, step, &q) {
                    self.last_gyro = gyro;
                }
                self.last_imu_time = Some(t);
                new_imu = Some(sample);
            }
        }
        self.degraded = self.last_imu_time.map_or(true, |last| now - last > self.config.imu_gap_degraded_s);

        // 2. Height above flat ground, before the position fixes, whose heights it replaces.
        self.fuse_lidar(sensor_data);

        // 3. Position. A held UWB sample is not an independent observation; unknown or future
        //    timestamps fail closed.
        let fresh = sensor_data.uwb_acquired_at.filter(|t| {
            t.is_finite() && now.is_finite() && *t <= now && now - *t <= self.config.uwb_max_age_s
                && self.last_uwb.map_or(true, |last| *t > last)
        });
        let uwb = if fresh.is_some() { sensor_data.uwb_data.as_ref() } else { None };
        if uwb.is_some() {
            self.last_uwb = fresh;
        }
        let gps = match sensor_data.gps_acquired_at {
            None => sensor_data.gps_data.as_ref(),
            Some(t) => {
                let fresh = t.is_finite() && now.is_finite() && t <= now && now - t <= self.config.gps_max_age_s
                    && self.last_gps.map_or(true, |last| t > last);
                if fresh && sensor_data.gps_data.is_some() {
                    self.last_gps = Some(t);
                    sensor_data.gps_data.as_ref()
                } else {
                    None
                }
            }
        };
        let fix = match (uwb, gps) {
            (Some(uwb), _) => Some((V3::from(*uwb), V3::zeros(), V3::repeat(self.config.uwb_sigma_m))),
            (None, Some(gps)) => Some((
                V3::from(*gps),
                V3::from(self.config.gps_antenna_offset_m),
                V3::from(self.config.gps_sigma_m),
            )),
            (None, None) => None,
        };
        if let Some((z, offset, mut sigma)) = fix {
            if self.lidar_fused_at.is_some_and(|t| now - t <= LIDAR_HOLDS_HEIGHT_S) {
                sigma.z = sigma.z.max(HEIGHT_SIGMA_WITH_LIDAR_M);
            }
            let sensor = if uwb.is_some() { "uwb" } else { "gps" };
            if self.fuse_position(sensor, &z, &offset, &sigma) {
                self.rejected_position_fixes = 0;
            } else {
                self.rejected_position_fixes += 1;
                let limit = self.config.max_rejected_position_fixes;
                if limit > 0 && self.rejected_position_fixes >= limit {
                    self.reopen_position(&z, &offset);
                    if self.fuse_position(sensor, &z, &offset, &sigma) {
                        self.rejected_position_fixes = 0;
                    }
                }
            }
        }

        // 4. Magnetometer, heading only, once per new sample. Skipped for IMUs without one.
        if self.config.use_magnetometer {
            if let Some(mag) = new_imu.and_then(|sample| sample.mag) {
                let field = V3::from(self.config.mag_field_enu_t);
                let horizontal = (field.x * field.x + field.y * field.y).sqrt();
                if horizontal_heading(&field).is_some() {
                    let sigma_heading = self.config.mag_noise_t / horizontal;
                    let fused = self.filter.update_mag_heading(&V3::from(mag), &field, sigma_heading);
                    self.note_measurement("magnetometer", fused);
                }
            }
        }

        let x = &self.filter.x;
        Some(VehicleState {
            position: x.p,
            velocity: x.v,
            attitude: x.q,
            angular_velocity: self.last_gyro - x.wb,
            mass: self.mass,
            dry_mass: self.dry_mass,
        })
    }

    fn fuse_position(&mut self, sensor: &'static str, z: &V3, offset: &V3, sigma: &V3) -> bool {
        let fused = if offset.norm() == 0.0 && sigma.min() == sigma.max() {
            self.filter.update_gps(z, sigma.max())
        } else {
            self.filter.update_gps_offset(z, sigma, offset)
        };
        self.note_measurement(sensor, fused);
        fused
    }

    fn fuse_lidar(&mut self, sensor_data: &SensorData) {
        let now = sensor_data.timestamp;
        let (Some(lidar), Some(sample)) = (self.config.lidar, sensor_data.lidar) else { return };
        let t = sample.measured_s;
        if !(t <= now && now - t <= lidar.max_age_s && self.last_lidar.is_none_or(|last| t > last)) {
            return;
        }
        self.last_lidar = Some(t);
        let sigma = sample.sigma_m.unwrap_or(lidar.sigma_m);
        let mut fused = self.filter.update_lidar(sample.range_m, sigma, &lidar.config);
        self.note_measurement("lidar", fused);
        // Without a NIS the range could not be used at all (out of range, tilted too far).
        if !fused && self.filter.last_nis.is_some() {
            self.rejected_ranges += 1;
            if lidar.max_rejected > 0 && self.rejected_ranges >= lidar.max_rejected {
                self.reopen_height(sample.range_m, &lidar.config);
                fused = self.filter.update_lidar(sample.range_m, sigma, &lidar.config);
                self.note_measurement("lidar", fused);
            }
        }
        if fused {
            self.rejected_ranges = 0;
            self.lidar_fused_at = Some(now);
        }
    }

    /// `reopen_position` for the height alone. The velocity is right either way.
    fn reopen_height(&mut self, range_m: f64, config: &LidarConfig) {
        let Some(predicted) = Estimation::lidar_prediction(&self.filter.x, config) else { return };
        for j in (0..15).filter(|j| *j != 2) {
            self.filter.p[(2, j)] = 0.0;
            self.filter.p[(j, 2)] = 0.0;
        }
        self.filter.p[(2, 2)] = self.filter.p[(2, 2)].max(4.0 * (range_m - predicted).powi(2));
        self.position_recoveries += 1;
    }

    fn note_measurement(&mut self, sensor: &'static str, fused: bool) {
        self.measurements.push(MeasurementLog { sensor, fused, nis: self.filter.last_nis });
    }

    /// The estimate has drifted outside its own uncertainty (fix after fix rejected). Widen the
    /// position variance to cover the innovation (twice it, per axis) and the velocity variance to
    /// cover the drift rate that implies, and drop their cross-correlations, so the filter
    /// re-converges on the measurements instead of trusting the drifted estimate forever.
    fn reopen_position(&mut self, z: &V3, offset: &V3) {
        let predicted = self.filter.x.p + self.filter.x.q * offset;
        let innovation = z - predicted;
        let window_s = self.config.max_rejected_position_fixes as f64 * 0.2;
        for i in 0..6 {
            for j in 0..15 {
                if i != j {
                    self.filter.p[(i, j)] = 0.0;
                    self.filter.p[(j, i)] = 0.0;
                }
            }
        }
        for axis in 0..3 {
            let e = innovation[axis];
            let p = &mut self.filter.p;
            p[(axis, axis)] = p[(axis, axis)].max(4.0 * e * e);
            p[(3 + axis, 3 + axis)] = p[(3 + axis, 3 + axis)].max((2.0 * e / window_s).powi(2));
        }
        self.position_recoveries += 1;
    }

    /// Seed position, velocity and attitude; reset biases and covariance to their defaults.
    /// Process noise is preserved. Use `inject_state` for custom biases, covariance and noise.
    pub fn initialize(&mut self, state: &VehicleState) {
        self.filter.x = Nominal { p: state.position, v: state.velocity, q: state.attitude, ab: V3::zeros(), wb: V3::zeros() };
        self.filter.p = initial_covariance(self.config.initial_position_sigma_m);
        self.mass = state.mass;
        self.dry_mass = state.dry_mass;
        self.reset_history();
    }

    /// Nominal state is 16D [position, velocity, quaternion (w,x,y,z), accel bias, gyro bias].
    /// Covariance is the 15x15 error-state covariance. `q` is the 15x15 process noise density
    /// [per second]: the process noise added over an IMU step of dt is `q * dt`.
    /// Panics if the dimensions are wrong.
    pub fn inject_state(&mut self, initial_nominal: Array1<f64>, initial_p: Array2<f64>, q: Array2<f64>) {
        assert_eq!(initial_nominal.len(), 16, "nominal state must be 16D");
        assert_eq!(initial_p.dim(), (15, 15), "covariance must be 15x15");
        assert_eq!(q.dim(), (15, 15), "process noise density must be 15x15");
        self.align(initial_nominal, initial_p);
        self.process_noise_density = Mat::<15, 15>::from_fn(|r, c| q[(r, c)]);
        // Forget the update clock, the IMU clock and the last fused UWB stamp, so the first tick
        // after an injection is processed and a fix from before it cannot block a fresh one.
        self.reset_history();
    }

    /// Replace the estimate and its covariance (as in `inject_state`), keeping the process noise and
    /// the clocks. For alignment on the pad, where the IMU and fixes keep coming.
    pub fn align(&mut self, nominal: Array1<f64>, p: Array2<f64>) {
        assert_eq!(nominal.len(), 16, "nominal state must be 16D");
        assert_eq!(p.dim(), (15, 15), "covariance must be 15x15");
        let n = &nominal;
        let attitude = UnitQuaternion::new_normalize(Quaternion::new(n[6], n[7], n[8], n[9]));
        self.filter.x = Nominal {
            p: V3::new(n[0], n[1], n[2]),
            v: V3::new(n[3], n[4], n[5]),
            q: attitude,
            ab: V3::new(n[10], n[11], n[12]),
            wb: V3::new(n[13], n[14], n[15]),
        };
        self.filter.p = Mat::<15, 15>::from_fn(|r, c| p[(r, c)]);
        self.rejected_position_fixes = 0;
    }

    fn reset_history(&mut self) {
        self.last_update = None;
        self.last_uwb = None;
        self.last_gps = None;
        self.last_lidar = None;
        self.lidar_fused_at = None;
        self.rejected_ranges = 0;
        self.rejected_position_fixes = 0;
        self.last_imu_time = None;
        self.last_gyro = V3::zeros();
        self.degraded = true;
    }

    /// 16D nominal state, see `inject_state`.
    pub fn state_vector(&self) -> Array1<f64> {
        let x = &self.filter.x;
        let q = x.q.quaternion();
        Array1::from(vec![
            x.p.x, x.p.y, x.p.z, x.v.x, x.v.y, x.v.z, q.w, q.i, q.j, q.k, x.ab.x, x.ab.y, x.ab.z, x.wb.x, x.wb.y,
            x.wb.z,
        ])
    }

    pub fn covariance(&self) -> Array2<f64> {
        Array2::from_shape_fn((15, 15), |(r, c)| self.filter.p[(r, c)])
    }

    pub fn process_noise_density(&self) -> Array2<f64> {
        Array2::from_shape_fn((15, 15), |(r, c)| self.process_noise_density[(r, c)])
    }
}

impl Default for Navigator {
    fn default() -> Self {
        Self::new()
    }
}

impl super::Navigator for Navigator {
    fn inject_state(&mut self, initial_nominal: Array1<f64>, initial_p: Array2<f64>, q: Array2<f64>) {
        // Dynamic dispatch must initialize the same filter as the concrete API.
        Navigator::inject_state(self, initial_nominal, initial_p, q);
    }

    fn align(&mut self, nominal: Array1<f64>, p: Array2<f64>) {
        Navigator::align(self, nominal, p);
    }

    fn update(&mut self, sensor_data: &SensorData, dt: f64, in_prelaunch: bool) -> Option<VehicleState> {
        Navigator::update(self, sensor_data, dt, in_prelaunch)
    }

    fn get_state_vector(&self) -> Option<Array1<f64>> {
        Some(self.state_vector())
    }

    fn is_degraded(&self) -> bool {
        self.degraded
    }

    fn log(&self) -> Option<NavigationLog> {
        let sigma = |first: usize| [0, 1, 2].map(|i| self.filter.p[(first + i, first + i)].sqrt());
        Some(NavigationLog {
            accel_bias: self.filter.x.ab.into(),
            gyro_bias: self.filter.x.wb.into(),
            position_sigma_m: sigma(0),
            velocity_sigma_m_s: sigma(3),
            attitude_sigma_rad: sigma(6),
            accel_bias_sigma: sigma(9),
            gyro_bias_sigma: sigma(12),
            degraded: self.degraded,
            position_recoveries: self.position_recoveries,
        })
    }

    fn take_measurements(&mut self) -> Vec<MeasurementLog> {
        std::mem::take(&mut self.measurements)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::ImuSample;
    use nalgebra::Vector3;

    fn data(t: f64) -> SensorData {
        SensorData {
            timestamp: t,
            imu_data: None,
            gps_data: None,
            gps_acquired_at: None,
            uwb_acquired_at: None,
            uwb_data: None,
            lidar: None,
            chamber_pressure: None,
            tank_pressure: None,
        }
    }

    fn level_imu(t: f64) -> ImuSample {
        ImuSample::new(t, [0.0, 0.0, 9.81], [0.0; 3])
    }

    #[test]
    fn stale_fresh_hold_dropout_and_phase_transition() {
        let mut n = Navigator::new();
        let mut d = SensorData { timestamp: 24.0, gps_data: Some([0.0; 3]), uwb_data: Some([5.0; 3]), uwb_acquired_at: Some(3.0), ..data(24.0) };
        n.update(&d, 0.01, false);
        assert_eq!(n.last_uwb, None);
        d.timestamp = 24.01;
        d.uwb_acquired_at = Some(24.0);
        n.update(&d, 0.01, false);
        assert_eq!(n.last_uwb, Some(24.0));
        d.timestamp = 24.02;
        n.update(&d, 0.01, true);
        assert_eq!(n.last_uwb, Some(24.0));
        d.timestamp = 24.03;
        d.uwb_data = None;
        n.update(&d, 0.01, false);
        d.timestamp = 24.04;
        d.uwb_data = Some([0.0; 3]);
        d.uwb_acquired_at = Some(24.04);
        n.update(&d, 0.01, false);
        assert_eq!(n.last_uwb, Some(24.04));
    }

    #[test]
    fn stale_uwb_is_exactly_gps_only() {
        let mut a = Navigator::new();
        let mut b = Navigator::new();
        let mut d = SensorData { gps_data: Some([1.0, 2.0, 3.0]), uwb_data: Some([8.0; 3]), uwb_acquired_at: Some(3.0), ..data(24.0) };
        a.update(&d, 0.01, false);
        d.uwb_data = None;
        b.update(&d, 0.01, false);
        assert_eq!(a.filter.x, b.filter.x);
        assert_eq!(a.filter.p, b.filter.p);
    }

    #[test]
    fn held_sample_does_not_fuse_again_and_unknown_future_fall_back() {
        for stamp in [Some(1.0), None, Some(10.0)] {
            let mut a = Navigator::new();
            let mut b = Navigator::new();
            let mut d = SensorData { gps_data: Some([0.0; 3]), uwb_data: Some([1.0; 3]), uwb_acquired_at: Some(1.0), ..data(1.0) };
            a.update(&d, 0.01, false);
            b.update(&d, 0.01, false);
            d.timestamp = 1.01;
            d.uwb_acquired_at = stamp;
            a.update(&d, 0.01, true);
            d.uwb_data = None;
            b.update(&d, 0.01, true);
            assert_eq!(a.filter.x, b.filter.x);
            assert_eq!(a.filter.p, b.filter.p);
        }
    }

    fn lidar() -> LidarMounting {
        LidarMounting {
            config: LidarConfig {
                offset: V3::new(0.2, 0.0, -1.0),
                beam: V3::new(0.0, 0.0, -1.0),
                ground_z: 0.0,
                min_range: 0.1,
                max_range: 20.0,
                max_tilt: 0.5,
            },
            sigma_m: 0.05,
            max_age_s: 0.1,
            max_rejected: 10,
        }
    }

    /// Hovering at 10 m with GPS heights 2 m too high, `ranging` or not. Returns the navigator after 6 s.
    fn hover_with_wrong_gps_height(config: Option<LidarMounting>, ranging: bool) -> Navigator {
        let mut n = Navigator::with_config(NavigatorConfig { lidar: config, ..NavigatorConfig::default() });
        let start = VehicleState { position: Vector3::new(0.0, 0.0, 12.0), ..VehicleState::default() };
        n.initialize(&start);
        for k in 1..=3000 {
            let t = k as f64 * 0.002;
            let mut d = SensorData { imu_data: Some(level_imu(t)), ..data(t) };
            if k % 100 == 0 {
                (d.gps_data, d.gps_acquired_at) = (Some([0.0, 0.0, 12.0]), Some(t));
            }
            // The first 2 s are above the lidar's range, as in a descent: the filter gets sure of 12 m.
            if ranging && k > 1000 {
                let measured_s = (k / 10) as f64 * 0.02;
                d.lidar = Some(sensors::LidarSample { measured_s, range_m: 9.0, sigma_m: None });
            }
            n.update(&d, 0.002, false);
        }
        n
    }

    #[test]
    fn the_lidar_sets_the_height_and_gps_does_not_pull_it_away() {
        let n = hover_with_wrong_gps_height(Some(lidar()), true);
        assert!((n.filter.x.p.z - 10.0).abs() < 0.05, "{}", n.filter.x.p.z);
        assert_eq!(n.position_recoveries, 1, "the height jumped once and stayed");
        assert!(n.filter.x.p.xy().norm() < 0.1 && n.filter.x.v.norm() < 0.2, "{:?}", n.filter.x);
        // Not described or not there: GPS alone, as before.
        for n in [hover_with_wrong_gps_height(None, true), hover_with_wrong_gps_height(Some(lidar()), false)] {
            assert!((n.filter.x.p.z - 12.0).abs() < 0.1 && n.position_recoveries == 0, "{}", n.filter.x.p.z);
        }
    }

    #[test]
    fn each_range_is_fused_once_and_old_ones_never() {
        let mut n = Navigator::with_config(NavigatorConfig { lidar: Some(lidar()), ..NavigatorConfig::default() });
        n.initialize(&VehicleState { position: Vector3::new(0.0, 0.0, 10.0), ..VehicleState::default() });
        let mut offered = |now: f64, measured_s: f64, range_m: f64| {
            let sample = sensors::LidarSample { measured_s, range_m, sigma_m: None };
            n.update(&SensorData { lidar: Some(sample), ..data(now) }, 0.002, false);
            crate::algorithms::Navigator::take_measurements(&mut n).len()
        };
        assert_eq!(offered(1.0, 1.0, 9.0), 1);
        assert_eq!(offered(1.01, 1.0, 9.0), 0, "held");
        assert_eq!(offered(2.0, 1.5, 9.0), 0, "old");
        assert_eq!(offered(2.01, 3.0, 9.0), 0, "from the future");
        assert_eq!(offered(2.02, f64::NAN, 9.0), 0);
        assert_eq!(offered(2.03, 2.03, 9.0), 1);
    }

    #[test]
    fn a_uwb_fix_reaches_the_filter() {
        let mut n = Navigator::new();
        let mut d = data(1.0);
        d.set_uwb(&sensors::UwbFix { measured_s: 1.0, position_m: [0.5, 0.0, 0.0], sigma_m: None });
        n.update(&d, 0.002, false);
        assert_eq!(n.last_uwb, Some(1.0));
        assert!(n.filter.x.p.x > 0.4);
    }

    #[test]
    fn trait_object_injection_updates_filter_and_resets_clock() {
        let mut navigator = Navigator::new();
        navigator.last_update = Some(100.0);
        navigator.last_uwb = Some(99.0);
        navigator.last_imu_time = Some(99.5);
        let nominal = Array1::from(vec![
            -3.5, 2.0, 50.0, 0.2, -0.1, -2.0,
            0.6, 0.8, 0.0, 0.0, // Unit quaternion, stored w first.
            0.01, -0.02, 0.03, 0.001, -0.002, 0.003,
        ]);
        let covariance = Array2::eye(15) * 0.002;
        let process_noise = Array2::eye(15) * 0.00003;
        {
            // The simulator receives this trait object from navigator_mut().
            let erased: &mut dyn crate::algorithms::Navigator = &mut navigator;
            erased.inject_state(nominal.clone(), covariance.clone(), process_noise.clone());
            let got = erased.get_state_vector().unwrap();
            assert!((got - &nominal).iter().all(|e| e.abs() < 1e-12));
        }
        assert_eq!(navigator.covariance(), covariance);
        assert_eq!(navigator.process_noise_density(), process_noise);
        assert_eq!(navigator.last_update, None);
        assert_eq!(navigator.last_uwb, None);
        assert_eq!(navigator.last_imu_time, None);
    }

    #[test]
    fn autopilot_navigator_injection_reaches_concrete_filter() {
        let mut autopilot = crate::fsm::Autopilot::new();
        let mut nominal = Array1::zeros(16);
        nominal[2] = 37.0;
        nominal[6] = 1.0;
        let navigator = autopilot.navigator_mut();
        navigator.inject_state(nominal.clone(), Array2::eye(15), Array2::eye(15) * 1e-5);
        assert_eq!(navigator.get_state_vector().unwrap(), nominal);
    }

    #[test]
    fn absent_position_and_pressure_are_not_fused_as_zeros() {
        // The flight binary used to pass GPS = UWB = [0, 0, 0] every tick when no receiver was
        // connected, which pulled the estimate to the origin. Absent readings must leave it alone.
        let mut n = Navigator::new();
        let mut start = VehicleState::default();
        start.position = Vector3::new(5.0, -3.0, 20.0);
        n.initialize(&start);
        for k in 1..=500 {
            let t = k as f64 * 0.002;
            n.update(&SensorData { imu_data: Some(level_imu(t)), ..data(t) }, 0.002, false);
        }
        let p = n.filter().x.p;
        assert!((p - start.position).norm() < 0.05, "estimate moved to {p:?} without a measurement");
        // The position uncertainty grows instead of collapsing onto a fake fix.
        assert!(n.covariance()[(0, 0)] > 0.5f64.powi(2));

        // The same run from a nearby start (inside the innovation gate) with a zero GPS fix every
        // tick ends near the origin: that is what fusing a placeholder does.
        start.position = Vector3::new(0.6, -0.4, 0.8);
        let mut fused = Navigator::new();
        fused.initialize(&start);
        for k in 1..=500 {
            let t = k as f64 * 0.002;
            fused.update(&SensorData { imu_data: Some(level_imu(t)), gps_data: Some([0.0; 3]), ..data(t) }, 0.002, false);
        }
        assert!(fused.filter().x.p.norm() < start.position.norm() / 2.0);
    }

    #[test]
    fn a_held_gps_fix_is_fused_once() {
        let mut n = Navigator::new();
        n.initialize(&VehicleState::default());
        let fix = |t: f64, at: f64| SensorData {
            imu_data: Some(level_imu(t)),
            gps_data: Some([0.3, 0.0, 0.0]),
            gps_acquired_at: Some(at),
            ..data(t)
        };
        n.update(&fix(0.002, 0.002), 0.002, false);
        let after_first = n.covariance()[(0, 0)];
        let x_first = n.filter().x.p.x;
        // The same fix held for the next ticks: no further update (variance only grows).
        for k in 2..=10 {
            n.update(&fix(k as f64 * 0.002, 0.002), 0.002, false);
        }
        assert!(n.covariance()[(0, 0)] >= after_first);
        assert!((n.filter().x.p.x - x_first).abs() < 1e-3);
        // A new fix is fused.
        n.update(&fix(0.022, 0.022), 0.002, false);
        assert!(n.covariance()[(0, 0)] < after_first * 1.5);
        assert!(n.filter().x.p.x > x_first);
        // Too old or from the future: rejected.
        let before = n.covariance()[(0, 0)];
        n.update(&fix(1.0, 0.4), 0.002, false);
        n.update(&fix(1.002, 1.5), 0.002, false);
        assert!(n.covariance()[(0, 0)] >= before);
    }

    #[test]
    fn a_drifted_estimate_recovers_after_repeated_gate_rejections() {
        let mut n = Navigator::new();
        n.initialize(&VehicleState::default());
        // The vehicle is really 20 m east: far outside the estimate's uncertainty.
        let mut k = 0;
        let mut fix = |n: &mut Navigator, k: &mut u32| {
            *k += 1;
            let t = *k as f64 * 0.2;
            n.update(&SensorData { imu_data: Some(level_imu(t)), gps_data: Some([20.0, 0.0, 0.0]), gps_acquired_at: Some(t), ..data(t) }, 0.002, false);
        };
        for _ in 0..4 {
            fix(&mut n, &mut k);
        }
        assert!(n.filter().x.p.x < 1.0, "the gate rejects the first fixes");
        assert_eq!(n.position_recoveries, 0);
        fix(&mut n, &mut k);
        assert_eq!(n.position_recoveries, 1);
        for _ in 0..10 {
            fix(&mut n, &mut k);
        }
        assert!((n.filter().x.p.x - 20.0).abs() < 1.0, "re-converged: {}", n.filter().x.p.x);
        assert_eq!(n.position_recoveries, 1);
    }

    #[test]
    fn no_imu_sample_means_no_prediction_and_degraded() {
        let mut n = Navigator::new();
        let mut state = VehicleState::default();
        state.position = Vector3::new(0.0, 0.0, 10.0);
        n.initialize(&state);
        let before = n.filter.x;
        // The old navigator predicted with a made-up sample (1 g, zero rate) here.
        let out = n.update(&data(0.002), 0.002, false).unwrap();
        assert_eq!(n.filter.x, before, "no IMU sample: state is not propagated");
        assert_eq!(out.position, before.p);
        assert!(n.is_degraded());

        // A real sample is used, and the same (held) sample is not used again.
        let mut d = data(0.004);
        d.imu_data = Some(level_imu(0.004));
        n.update(&d, 0.002, false);
        assert!(!n.is_degraded());
        let after_first = n.filter.x;
        d.timestamp = 0.006;
        n.update(&d, 0.002, false);
        assert_eq!(n.filter.x, after_first, "a held sample does not predict again");
        // Degraded once the gap exceeds the configured limit.
        d.timestamp = 0.004 + n.config().imu_gap_degraded_s + 0.01;
        n.update(&d, 0.002, false);
        assert!(n.is_degraded());
    }

    #[test]
    fn process_noise_scales_with_imu_dt() {
        let grow = |step: f64| {
            let mut n = Navigator::new();
            let mut d = data(1.0);
            d.imu_data = Some(level_imu(1.0));
            n.update(&d, 0.002, false);
            // Start from zero covariance so the growth is the process noise alone.
            n.filter.p = Mat::<15, 15>::zeros();
            let p0 = n.filter.p[(3, 3)];
            d.timestamp = 1.0 + step;
            d.imu_data = Some(level_imu(1.0 + step));
            n.update(&d, step, false);
            n.filter.p[(3, 3)] - p0
        };
        let (small, large) = (grow(0.002), grow(0.02));
        assert!(small > 0.0 && (large / small - 10.0).abs() < 1e-6, "velocity variance growth {small} vs {large}");
    }

    #[test]
    fn magnetometer_fixes_heading_without_tilting() {
        let mut n = Navigator::new();
        let field = V3::from(n.config().mag_field_enu_t);
        // True attitude: level, yawed 20 degrees. The filter starts level at yaw 0.
        let truth = UnitQuaternion::from_euler_angles(0.0, 0.0, 20f64.to_radians());
        let mag = truth.inverse() * field;
        let accel = truth.inverse() * Vector3::new(0.0, 0.0, 9.81);
        // Heading unknown to 20 degrees; level to 1 degree, as after an alignment on the pad.
        n.filter.p = initial_covariance(0.5);
        n.filter.p[(6, 6)] = 1f64.to_radians().powi(2);
        n.filter.p[(7, 7)] = 1f64.to_radians().powi(2);
        n.filter.p[(8, 8)] = 20f64.to_radians().powi(2);
        for k in 1..=2000 {
            let t = k as f64 * 0.002;
            let mut sample = ImuSample::new(t, [accel.x, accel.y, accel.z], [0.0; 3]);
            sample.mag = Some([mag.x, mag.y, mag.z]);
            let d = SensorData { imu_data: Some(sample), gps_data: Some([0.0; 3]), ..data(t) };
            n.update(&d, 0.002, false);
        }
        let (_, _, yaw) = n.filter.x.q.euler_angles();
        assert!((yaw.to_degrees() - 20.0).abs() < 1.0, "yaw {:.2} deg", yaw.to_degrees());
        let tilt = (n.filter.x.q * Vector3::z()).z.acos();
        assert!(tilt.to_degrees() < 0.5, "tilt {:.2} deg", tilt.to_degrees());
    }

    #[test]
    fn magnetometer_noise_and_field_are_realistic_and_configurable() {
        let config = NavigatorConfig::default();
        assert!(config.mag_noise_t >= 100e-9, "VN-300 magnetometer noise is of order 100 nT or more");
        let mut n = Navigator::new();
        n.config_mut().mag_field_enu_t = [0.0, 20e-6, -45e-6];
        n.config_mut().mag_noise_t = 1e-6;
        assert_eq!(n.config().mag_field_enu_t, [0.0, 20e-6, -45e-6]);
    }
}
