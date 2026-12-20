// SPDX-License-Identifier: MPL-2.0
// Adapted from monoprop-flight-software 7a956b6, Monoprop/Drone/src/navigator.rs.
//! Upstream navigator flow adapted to the prototype: timestamped inputs,
//! stationary startup averaging, optional prelaunch ZUPT, and EKF-owned state.
use crate::config::{CONFIG, Config};
use crate::gps::{GpsFix, GpsReference, LocalGps};
use crate::imu_pair::ImuPair;
use crate::nav_inputs::{self, ImuSample};
use crate::state::{SensorData, VehicleState};
use crate::stationary::StationaryWindow;
use crate::traits::Navigator;
use Estimation::{
    ComplexField, Esekf, GATE_3DOF, GRAVITY, ImuSpec, LidarConfig, M3, Mat, Nominal, Quat,
    RealField, V3, align, initial_covariance, lidar_ground_z, mag_reference, quat_to_rot, skew,
};

/// Longest IMU gap bridged by sub-stepped prediction with the sample after the
/// gap held constant. Longer gaps are not integrated at all.
const MAX_GAP_PROPAGATION_US: u64 = 1_000_000;
/// Unmodelled motion assumed during an IMU gap, used to grow the covariance on
/// top of the normal process noise: the samples that would have shown it were lost.
const GAP_ACCEL_SIGMA_MPS2: f64 = 2.0;
const GAP_GYRO_SIGMA_RPS: f64 = 0.5;
/// After an IMU gap, navigation reports degraded (and not launch-ready) this long.
const GAP_DEGRADED_US: u64 = 1_000_000;
/// Consecutive GPS gate rejections before the filter is assumed to have
/// diverged from GPS and the matching covariance block is re-inflated.
pub const GPS_REJECTIONS_BEFORE_INFLATE: u32 = 5;

#[derive(Clone, Copy, Debug, Default)]
struct Window {
    accel: V3,
    gyro: V3,
    imu: u32,
    start_us: Option<u64>,
    mag: V3,
    mags: u32,
    range: f64,
    ranges: u32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NavigationStatus {
    pub aligned: bool,
    pub alignment_samples: u32,
    pub ground_measured: bool,
    pub last_imu_us: Option<u64>,
    pub imu_gaps: u32,
    pub gps_origin_set: bool,
    pub last_gps_fused_us: Option<u64>,
    pub gps_position_updates: u32,
    pub gps_velocity_updates: u32,
    pub gps_position_rejected: u32,
    pub gps_velocity_rejected: u32,
    pub last_gps_velocity_fused_us: Option<u64>,
    pub stationary: bool,
    pub stationary_samples: u32,
    pub zupt_updates: u32,
    pub zupt_rejected: u32,
    pub gps_origin_samples: u32,
    pub gps_origin_span_us: u64,
    pub noise_learned: bool,
    /// Inside the post-gap window: the estimate is usable but not trusted for launch.
    pub degraded: bool,
    /// Times a run of GPS rejections forced a covariance re-inflation.
    pub gps_covariance_resets: u32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LearnedNoise {
    pub samples: u32,
    pub accel_std: [f64; 3],
    pub gyro_std: [f64; 3],
    pub sigma_a: f64,
    pub sigma_g: f64,
}

/// Last attempted EKF update, retained for logging only. Innovation is measured
/// minus predicted antenna position/velocity immediately before that update.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GpsUpdateDiagnostic {
    pub t_us: u64,
    pub measurement: [f64; 3],
    pub innovation: [f64; 3],
    pub sigma: [f64; 3],
    pub accepted: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NavigationDiagnostics {
    pub imu: Option<ImuSample>,
    pub accel_norm_minus_g: Option<f64>,
    /// Last mounted IMU sample, with current bias/attitude and gravity applied.
    /// Recomputed at report time; not a new observation or a pad constraint.
    pub acceleration_nav: Option<[f64; 3]>,
    pub gps_position: Option<GpsUpdateDiagnostic>,
    pub gps_velocity: Option<GpsUpdateDiagnostic>,
    pub learned_noise: Option<LearnedNoise>,
}

pub struct MonopropNavigator {
    cfg: Config,
    lidar: LidarConfig,
    pair: ImuPair,
    filter: Option<Esekf>,
    window: Window,
    gyro: V3,
    last_imu: Option<u64>,
    last_a: Option<u64>,
    last_b: Option<u64>,
    last_mag: Option<u64>,
    last_lidar: Option<u64>,
    last_gps: Option<u64>,
    last_gps_velocity: Option<u64>,
    last_gps_fused: Option<u64>,
    now_us: u64,
    gps_reference: GpsReference,
    pending_gps: Option<LocalGps>,
    gps_position_updates: u32,
    gps_velocity_updates: u32,
    gps_position_rejected: u32,
    gps_velocity_rejected: u32,
    last_gps_velocity_fused: Option<u64>,
    last_imu_sample: Option<ImuSample>,
    gps_position_diagnostic: Option<GpsUpdateDiagnostic>,
    gps_velocity_diagnostic: Option<GpsUpdateDiagnostic>,
    ground_measured: bool,
    imu_gaps: u32,
    stationary: StationaryWindow,
    learned_noise: Option<LearnedNoise>,
    last_zupt: Option<u64>,
    zupt_updates: u32,
    zupt_rejected: u32,
    degraded_until_us: Option<u64>,
    gps_position_reject_run: u32,
    gps_velocity_reject_run: u32,
    gps_covariance_resets: u32,
}

/// Grow the 3x3 diagonal block at `start` to at least `variances`, dropping its
/// cross-covariances. Keeps P symmetric positive semi-definite.
fn inflate_block(f: &mut Esekf, start: usize, variances: [f64; 3]) {
    for (i, variance) in variances.into_iter().enumerate() {
        let k = start + i;
        for j in 0..15 {
            if j != k {
                f.p[(k, j)] = 0.0;
                f.p[(j, k)] = 0.0;
            }
        }
        if variance.is_finite() && f.p[(k, k)] < variance {
            f.p[(k, k)] = variance;
        }
    }
}

/// Add `variance` to each diagonal entry of the 3x3 block at `start`.
fn add_block_variance(f: &mut Esekf, start: usize, variance: f64) {
    for k in start..start + 3 {
        f.p[(k, k)] += variance;
    }
}

fn v3(a: [f64; 3]) -> V3 {
    V3::from(a)
}

fn newer(last: &mut Option<u64>, t: u64, now_us: u64) -> bool {
    if t > now_us || last.is_some_and(|l| t <= l) {
        return false;
    }
    *last = Some(t);
    true
}

fn fresh_imu(
    sample: Option<ImuSample>,
    last: &mut Option<u64>,
    now_us: u64,
    max_age_us: u64,
) -> Option<ImuSample> {
    sample.filter(|s| {
        s.accel.iter().chain(s.gyro.iter()).all(|v| v.is_finite())
            && now_us.saturating_sub(s.t_us) < max_age_us
            && newer(last, s.t_us, now_us)
    })
}

impl Default for MonopropNavigator {
    fn default() -> Self {
        Self::new(CONFIG)
    }
}

impl MonopropNavigator {
    pub fn new(cfg: Config) -> Self {
        Self {
            lidar: LidarConfig {
                offset: v3(cfg.lidar_offset),
                beam: v3(cfg.lidar_beam),
                ground_z: -cfg.pad_imu_height_above_pad,
                min_range: cfg.lidar_min_range,
                max_range: cfg.lidar_max_range,
                max_tilt: cfg.lidar_max_tilt,
            },
            pair: ImuPair::new(&cfg),
            cfg,
            filter: None,
            window: Window::default(),
            gyro: V3::zeros(),
            last_imu: None,
            last_a: None,
            last_b: None,
            last_mag: None,
            last_lidar: None,
            last_gps: None,
            last_gps_velocity: None,
            last_gps_fused: None,
            now_us: 0,
            gps_reference: GpsReference::default(),
            pending_gps: None,
            gps_position_updates: 0,
            gps_velocity_updates: 0,
            gps_position_rejected: 0,
            gps_velocity_rejected: 0,
            last_gps_velocity_fused: None,
            last_imu_sample: None,
            gps_position_diagnostic: None,
            gps_velocity_diagnostic: None,
            ground_measured: false,
            imu_gaps: 0,
            stationary: StationaryWindow::default(),
            learned_noise: None,
            last_zupt: None,
            zupt_updates: 0,
            zupt_rejected: 0,
            degraded_until_us: None,
            gps_position_reject_run: 0,
            gps_velocity_reject_run: 0,
            gps_covariance_resets: 0,
        }
    }

    /// True inside the window after an IMU gap.
    pub fn is_degraded(&self, now_us: u64) -> bool {
        self.degraded_until_us.is_some_and(|until| now_us < until)
    }

    /// A GPS position was fused within `gps.max_age_us` of `now_us`.
    pub fn gps_fresh(&self, now_us: u64) -> bool {
        self.cfg.gps_enabled
            && self
                .last_gps_fused
                .is_some_and(|t| now_us >= t && now_us - t <= self.cfg.gps_max_age_us)
    }

    pub fn config(&self) -> Config {
        self.cfg
    }
    pub fn esekf(&self) -> Option<&Esekf> {
        self.filter.as_ref()
    }
    pub fn is_aligned(&self) -> bool {
        self.filter.is_some()
    }
    pub fn estimate_timestamp_us(&self) -> Option<u64> {
        self.filter.as_ref().and(self.last_imu)
    }
    pub fn sigmas_f32(&self) -> Option<[f32; 15]> {
        self.filter.as_ref().map(Esekf::sigmas_f32)
    }
    pub fn status(&self) -> NavigationStatus {
        let (gps_origin_samples, gps_origin_span_us) = self.gps_reference.origin_progress();
        NavigationStatus {
            aligned: self.is_aligned(),
            alignment_samples: self.window.imu,
            ground_measured: self.ground_measured,
            last_imu_us: self.last_imu,
            imu_gaps: self.imu_gaps,
            gps_origin_set: self.gps_reference.has_origin(),
            last_gps_fused_us: self.last_gps_fused,
            gps_position_updates: self.gps_position_updates,
            gps_velocity_updates: self.gps_velocity_updates,
            gps_position_rejected: self.gps_position_rejected,
            gps_velocity_rejected: self.gps_velocity_rejected,
            last_gps_velocity_fused_us: self.last_gps_velocity_fused,
            stationary: self.pad_is_still(self.now_us),
            stationary_samples: self.stationary.samples,
            zupt_updates: self.zupt_updates,
            zupt_rejected: self.zupt_rejected,
            gps_origin_samples,
            gps_origin_span_us,
            noise_learned: self.learned_noise.is_some(),
            degraded: self.is_degraded(self.now_us),
            gps_covariance_resets: self.gps_covariance_resets,
        }
    }

    pub fn diagnostics(&self) -> NavigationDiagnostics {
        NavigationDiagnostics {
            imu: self.last_imu_sample,
            accel_norm_minus_g: self.last_imu_sample.map(|s| v3(s.accel).norm() - GRAVITY),
            acceleration_nav: self
                .last_imu_sample
                .zip(self.filter.as_ref())
                .map(|(s, f)| (f.x.q * (v3(s.accel) - f.x.ab) + Estimation::g_inertial()).into()),
            gps_position: self.gps_position_diagnostic,
            gps_velocity: self.gps_velocity_diagnostic,
            learned_noise: self.learned_noise,
        }
    }

    fn pad_is_still(&self, now_us: u64) -> bool {
        self.stationary
            .enough(self.cfg.pad_still_window_samples, self.cfg.imu_rate_hz)
            && self
                .last_imu
                .is_some_and(|t| now_us >= t && now_us - t < self.cfg.imu_max_gap_us)
            && (!self.cfg.gps_enabled || !self.gps_reference.pad_motion_veto(now_us, &self.cfg))
    }

    /// Called once per newly received 3D fix. Keep timestamp/accuracy out of the
    /// existing wire SensorData layout; queue the rich measurement for update().
    pub fn prepare_gps_fix(
        &mut self,
        fix: GpsFix,
        now_us: u64,
        in_prelaunch: bool,
    ) -> Option<LocalGps> {
        let f = self.filter.as_ref()?;
        let stationary = self.pad_is_still(now_us);
        let antenna = f.x.p + f.x.q * v3(self.cfg.gps_antenna_offset);
        let local = self.gps_reference.project(
            fix,
            now_us,
            &self.cfg,
            antenna,
            in_prelaunch && stationary,
        )?;
        self.pending_gps = Some(local);
        Some(local)
    }

    /// Upstream timestamped sensor contract. The board supplies A only; B is for
    /// a second physical IMU, never a duplicated A reading.
    pub fn update_inputs(
        &mut self,
        data: &nav_inputs::SensorData,
        now_us: u64,
        in_prelaunch: bool,
    ) -> Option<VehicleState> {
        self.now_us = now_us;
        let queued = self.pending_gps.take();
        if !in_prelaunch
            || self
                .last_imu
                .is_some_and(|t| now_us.saturating_sub(t) >= self.cfg.imu_max_gap_us)
            || (self.cfg.gps_enabled && self.gps_reference.pad_motion_veto(now_us, &self.cfg))
        {
            self.stationary.clear();
        }
        if self.filter.is_none()
            && (!in_prelaunch
                || self
                    .last_imu
                    .is_some_and(|t| now_us.saturating_sub(t) >= self.cfg.imu_max_gap_us))
        {
            self.window = Window::default();
        }
        let a = fresh_imu(
            data.imu_a,
            &mut self.last_a,
            now_us,
            self.cfg.imu_max_gap_us,
        );
        let b = fresh_imu(
            data.imu_b,
            &mut self.last_b,
            now_us,
            self.cfg.imu_max_gap_us,
        );
        let sample = self.pair.combine(a.as_ref(), b.as_ref());
        let previous_imu = self.last_imu;
        if let Some(sample) = sample {
            self.imu(&sample, in_prelaunch);
        }
        let new_imu = self.last_imu != previous_imu;
        self.gps_reference.maintain_window(
            in_prelaunch && self.pad_is_still(now_us),
            now_us,
            self.cfg.gps_max_age_us,
        );
        let mut gps_update_attempted = false;
        if self.cfg.mag_enabled {
            if let Some(s) = data.mag.filter(|s| {
                s.field.iter().all(|v| v.is_finite())
                    && v3(s.field).norm() > 1e-9
                    && newer(&mut self.last_mag, s.t_us, now_us)
            }) {
                match self.filter.as_mut() {
                    Some(f) => {
                        f.update_mag(&v3(s.field), &mag_reference(), self.cfg.mag_sigma);
                    }
                    None if in_prelaunch && self.window.imu > 0 => {
                        self.window.mag += v3(s.field);
                        self.window.mags += 1;
                    }
                    None => {}
                }
            }
        }
        if self.cfg.lidar_enabled
            && let Some(s) = data.lidar.filter(|s| {
                s.range.is_finite()
                    && s.range >= self.lidar.min_range
                    && s.range <= self.lidar.max_range
                    && newer(&mut self.last_lidar, s.t_us, now_us)
            })
        {
            match self.filter.as_mut() {
                Some(f) => {
                    f.update_lidar(s.range, self.cfg.lidar_sigma, &self.lidar);
                }
                None if in_prelaunch && self.window.imu > 0 => {
                    self.window.range += s.range;
                    self.window.ranges += 1;
                }
                None => {}
            }
        }
        if self.cfg.gps_enabled
            && let Some(s) = queued.map(|s| s.position).or(data.gps).filter(|s| {
                s.position.iter().all(|v| v.is_finite())
                    && s.sigma.iter().all(|v| v.is_finite() && *v > 0.0)
                    && now_us.saturating_sub(s.t_us) <= self.cfg.gps_max_age_us
                    && newer(&mut self.last_gps, s.t_us, now_us)
            })
        {
            if let Some(f) = self.filter.as_mut() {
                let innovation = v3(s.position) - (f.x.p + f.x.q * v3(self.cfg.gps_antenna_offset));
                gps_update_attempted = true;
                let accepted = f.update_gps_offset(
                    &v3(s.position),
                    &v3(s.sigma),
                    &v3(self.cfg.gps_antenna_offset),
                );
                self.gps_position_diagnostic = Some(GpsUpdateDiagnostic {
                    t_us: s.t_us,
                    measurement: s.position,
                    innovation: innovation.into(),
                    sigma: s.sigma,
                    accepted,
                });
                if accepted {
                    self.last_gps_fused = Some(s.t_us);
                    self.gps_position_updates = self.gps_position_updates.saturating_add(1);
                    self.gps_position_reject_run = 0;
                } else {
                    self.gps_position_rejected = self.gps_position_rejected.saturating_add(1);
                    self.gps_position_reject_run = self.gps_position_reject_run.saturating_add(1);
                    // A filter that rejects every fix never recovers on its own:
                    // its own covariance says GPS is the outlier. After a run of
                    // rejections, widen position uncertainty to cover the
                    // observed innovation so the next fix can pull it back.
                    if self.gps_position_reject_run >= GPS_REJECTIONS_BEFORE_INFLATE {
                        let variances = [0, 1, 2].map(|i| {
                            let e = innovation[i];
                            4.0 * (e * e + s.sigma[i] * s.sigma[i])
                        });
                        inflate_block(f, 0, variances);
                        self.gps_position_reject_run = 0;
                        self.gps_covariance_resets = self.gps_covariance_resets.saturating_add(1);
                    }
                }
            }
        }
        if self.cfg.gps_enabled
            && let Some(s) = queued
                .map(|s| s.velocity)
                .or(data.gps_velocity)
                .filter(|s| {
                    s.velocity.iter().all(|v| v.is_finite())
                        && s.sigma.is_finite()
                        && s.sigma > 0.0
                        && now_us.saturating_sub(s.t_us) <= self.cfg.gps_max_age_us
                        && newer(&mut self.last_gps_velocity, s.t_us, now_us)
                })
            && let Some(f) = self.filter.as_mut()
        {
            let predicted =
                f.x.v + f.x.q * (self.gyro - f.x.wb).cross(&v3(self.cfg.gps_antenna_offset));
            gps_update_attempted = true;
            let innovation = v3(s.velocity) - predicted;
            let accepted = update_gps_velocity(
                f,
                &self.gyro,
                &v3(self.cfg.gps_antenna_offset),
                &v3(s.velocity),
                s.sigma,
            );
            self.gps_velocity_diagnostic = Some(GpsUpdateDiagnostic {
                t_us: s.t_us,
                measurement: s.velocity,
                innovation: innovation.into(),
                sigma: [s.sigma; 3],
                accepted,
            });
            if accepted {
                self.gps_velocity_updates = self.gps_velocity_updates.saturating_add(1);
                self.last_gps_velocity_fused = Some(s.t_us);
                self.gps_velocity_reject_run = 0;
            } else {
                self.gps_velocity_rejected = self.gps_velocity_rejected.saturating_add(1);
                self.gps_velocity_reject_run = self.gps_velocity_reject_run.saturating_add(1);
                if self.gps_velocity_reject_run >= GPS_REJECTIONS_BEFORE_INFLATE {
                    let variances = [0, 1, 2].map(|i| {
                        let e = innovation[i];
                        4.0 * (e * e + s.sigma * s.sigma)
                    });
                    inflate_block(f, 3, variances);
                    self.gps_velocity_reject_run = 0;
                    self.gps_covariance_resets = self.gps_covariance_resets.saturating_add(1);
                }
            }
        }
        // Stagger matrix updates away from GPS work to protect the 10 ms loop.
        if self.cfg.pad_zupt_enabled
            && in_prelaunch
            && new_imu
            && !gps_update_attempted
            && self.pad_is_still(now_us)
            && self
                .last_zupt
                .is_none_or(|t| now_us.saturating_sub(t) >= self.cfg.pad_zupt_period_us)
            && let Some(f) = self.filter.as_mut()
        {
            self.last_zupt = Some(now_us);
            if update_zero_velocity(f, self.cfg.pad_zupt_sigma_vel) {
                self.zupt_updates = self.zupt_updates.saturating_add(1);
            } else {
                self.zupt_rejected = self.zupt_rejected.saturating_add(1);
            }
        }
        self.vehicle_state()
    }

    fn imu(&mut self, s: &ImuSample, in_prelaunch: bool) {
        let dt_us = match self.last_imu {
            Some(last) if s.t_us <= last => return,
            Some(last) => Some(s.t_us - last),
            None => None,
        };
        self.last_imu = Some(s.t_us);
        self.last_imu_sample = Some(*s);
        let (accel, gyro) = (v3(s.accel), v3(s.gyro));
        if in_prelaunch
            && (!self.cfg.gps_enabled || !self.gps_reference.pad_motion_veto(s.t_us, &self.cfg))
        {
            let bias = self.filter.as_ref().map_or(V3::zeros(), |f| f.x.wb);
            self.stationary.observe(s, bias, &self.cfg);
            if self.cfg.imu_learn_noise
                && self.learned_noise.is_none()
                && self
                    .stationary
                    .enough(self.cfg.imu_noise_window_samples, self.cfg.imu_rate_hz)
            {
                let (a, g) = self.stationary.stddev();
                let root_rate = ComplexField::sqrt(self.cfg.imu_rate_hz);
                let noise = LearnedNoise {
                    samples: self.stationary.samples,
                    accel_std: a.into(),
                    gyro_std: g.into(),
                    sigma_a: a.amax().max(self.cfg.imu_accel_noise_density * root_rate),
                    sigma_g: g.amax().max(self.cfg.imu_gyro_noise_density * root_rate),
                };
                if let Some(f) = self.filter.as_mut() {
                    f.spec.sigma_a = noise.sigma_a;
                    f.spec.sigma_g = noise.sigma_g;
                }
                self.learned_noise = Some(noise);
            }
        } else {
            self.stationary.clear();
        }
        let gap = dt_us.is_some_and(|dt| dt >= self.cfg.imu_max_gap_us);
        if gap {
            self.imu_gaps = self.imu_gaps.saturating_add(1);
            self.window = Window::default();
        }
        match self.filter.as_mut() {
            Some(f) => match dt_us {
                Some(dt) if !gap => {
                    if f.predict(&accel, &gyro, dt as f64 * 1e-6) {
                        self.gyro = gyro;
                    }
                }
                Some(dt) => {
                    // Samples were lost. Do not freeze the state: bridge the gap
                    // with the newest sample held constant, in nominal-rate steps,
                    // then grow velocity/attitude/position uncertainty for the
                    // motion nobody saw, and flag the estimate degraded.
                    let gap_s = dt as f64 * 1e-6;
                    if dt <= MAX_GAP_PROPAGATION_US {
                        let nominal_s = 1.0 / self.cfg.imu_rate_hz;
                        let steps = libm::ceil(gap_s / nominal_s).max(1.0);
                        let step_s = gap_s / steps;
                        let mut ok = true;
                        for _ in 0..steps as u32 {
                            ok &= f.predict(&accel, &gyro, step_s);
                        }
                        if ok {
                            self.gyro = gyro;
                        }
                    }
                    // Bound the inflation so a very long outage cannot overflow P.
                    let gap_s = gap_s.min(10.0);
                    let dv = GAP_ACCEL_SIGMA_MPS2 * gap_s;
                    let dtheta = GAP_GYRO_SIGMA_RPS * gap_s;
                    let dp = 0.5 * dv * gap_s;
                    add_block_variance(f, 0, dp * dp);
                    add_block_variance(f, 3, dv * dv);
                    add_block_variance(f, 6, dtheta * dtheta);
                    self.degraded_until_us = Some(s.t_us.saturating_add(GAP_DEGRADED_US));
                }
                None => {}
            },
            None if in_prelaunch => self.collect(accel, gyro, s.t_us),
            None => {}
        }
    }

    fn collect(&mut self, accel: V3, gyro: V3, t_us: u64) {
        let c = &self.cfg;
        if (accel.norm() - GRAVITY).abs() > c.align_accel_tol || gyro.norm() > c.align_gyro_max {
            self.window = Window::default();
            return;
        }
        let w = &mut self.window;
        w.start_us.get_or_insert(t_us);
        w.accel += accel;
        w.gyro += gyro;
        w.imu += 1;
        let min_duration =
            (c.align_window_samples.saturating_sub(1) as f64 * 1e6 / c.imu_rate_hz) as u64;
        if w.imu < c.align_window_samples
            || t_us.saturating_sub(w.start_us.unwrap_or(t_us)) < min_duration
            || (c.mag_enabled && w.mags == 0)
            || (c.lidar_enabled
                && w.ranges < c.pad_ground_samples
                && c.pad_imu_height_above_pad <= 0.0)
        {
            return;
        }
        let mut spec = ImuSpec::from_densities(
            c.imu_accel_noise_density,
            c.imu_gyro_noise_density,
            c.imu_accel_bias_random_walk,
            c.imu_gyro_bias_random_walk,
            c.imu_rate_hz,
        );
        if let Some(noise) = self.learned_noise {
            spec.sigma_a = noise.sigma_a;
            spec.sigma_g = noise.sigma_g;
        }
        let mean_accel = w.accel / f64::from(w.imu);
        let filter = if c.mag_enabled {
            align(
                &mean_accel,
                &(w.mag / f64::from(w.mags)),
                &V3::zeros(),
                spec,
                c.align_sigma_pos,
            )
        } else {
            // Gravity + an explicit local heading. No artificial magnetic field.
            let roll = RealField::atan2(mean_accel.y, mean_accel.z);
            let pitch = RealField::atan2(
                -mean_accel.x,
                ComplexField::sqrt(mean_accel.y * mean_accel.y + mean_accel.z * mean_accel.z),
            );
            let x = Nominal {
                p: V3::zeros(),
                v: V3::zeros(),
                q: Quat::from_euler_angles(roll, pitch, c.align_launch_yaw_rad),
                ab: V3::zeros(),
                wb: V3::zeros(),
            };
            let mut covariance = initial_covariance(c.align_sigma_pos);
            covariance[(8, 8)] = c.align_yaw_sigma * c.align_yaw_sigma;
            Some(Esekf::new(x, covariance, spec))
        };
        if let Some(mut f) = filter {
            let var = c.align_velocity_sigma * c.align_velocity_sigma;
            f.p.fixed_view_mut::<3, 15>(3, 0).fill(0.0);
            f.p.fixed_view_mut::<15, 3>(0, 3).fill(0.0);
            f.p.fixed_view_mut::<3, 3>(3, 3)
                .copy_from(&(M3::identity() * var));
            // One-time gyro bias from real still samples; later ZUPT updates use covariance.
            f.x.wb = w.gyro / f64::from(w.imu);
            if c.lidar_enabled && w.ranges >= c.pad_ground_samples {
                if let Some(g) = lidar_ground_z(&f.x, w.range / f64::from(w.ranges), &self.lidar) {
                    self.lidar.ground_z = g;
                    self.ground_measured = true;
                }
            }
            if c.lidar_enabled && !self.ground_measured && c.pad_imu_height_above_pad <= 0.0 {
                self.window = Window::default();
                return;
            }
            self.gyro = gyro;
            self.filter = Some(f);
        }
        self.window = Window::default();
    }

    fn vehicle_state(&self) -> Option<VehicleState> {
        let f = self.filter.as_ref()?;
        let q = f.x.q.quaternion();
        Some(VehicleState {
            position_m: f.position_f32(),
            velocity_mps: f.velocity_f32(),
            attitude_quat: [q.w as f32, q.i as f32, q.j as f32, q.k as f32],
            angular_velocity_rps: f.angular_velocity_f32(&self.gyro),
            mass_kg: self.cfg.vehicle_mass_kg as f32,
            dry_mass_kg: self.cfg.vehicle_dry_mass_kg as f32,
        })
    }
}

impl Navigator for MonopropNavigator {
    fn update(
        &mut self,
        data: &SensorData,
        _dt_s: f32,
        in_prelaunch: bool,
    ) -> Option<VehicleState> {
        let t_us = data.timestamp_us;
        let inputs = nav_inputs::SensorData {
            imu_a: data.imu_data.filter(|s| s.is_finite()).map(|s| ImuSample {
                t_us,
                accel: s.accel_mps2.map(f64::from),
                gyro: s.gyro_rps.map(f64::from),
            }),
            imu_b: None,
            mag: data.imu_data.map(|s| nav_inputs::MagSample {
                t_us,
                field: s.mag_ut.map(f64::from),
            }),
            lidar: data.lidar_range_m.map(|range| nav_inputs::LidarSample {
                t_us,
                range: range as f64,
            }),
            gps: data.gps_data.map(|p| nav_inputs::GpsSample {
                t_us,
                position: p.map(f64::from),
                sigma: [self.cfg.gps_sigma_pos; 3],
            }),
            gps_velocity: data
                .gps_velocity_mps
                .map(|v| nav_inputs::GpsVelocitySample {
                    t_us,
                    velocity: v.map(f64::from),
                    sigma: self.cfg.gps_sigma_vel,
                }),
        };
        self.update_inputs(&inputs, t_us, in_prelaunch)
    }

    fn is_ready(&self) -> bool {
        // Launch needs an aligned, non-degraded filter and a GPS position fused
        // within gps.max_age_us. IMU-only launches are a tethered-test option
        // (launch.allow_imu_only, default false). FlightCore separately
        // requires a fresh IMU sample.
        self.is_aligned()
            && !self.is_degraded(self.now_us)
            && (self.cfg.launch_allow_imu_only || self.gps_fresh(self.now_us))
    }

    fn get_state_vector(&self) -> Option<[f32; 16]> {
        let f = self.filter.as_ref()?;
        let q = f.x.q.quaternion();
        Some([
            f.x.p.x as f32,
            f.x.p.y as f32,
            f.x.p.z as f32,
            f.x.v.x as f32,
            f.x.v.y as f32,
            f.x.v.z as f32,
            q.w as f32,
            q.i as f32,
            q.j as f32,
            q.k as f32,
            f.x.ab.x as f32,
            f.x.ab.y as f32,
            f.x.ab.z as f32,
            f.x.wb.x as f32,
            f.x.wb.y as f32,
            f.x.wb.z as f32,
        ])
    }

    fn reset(&mut self) {
        *self = Self::new(self.cfg);
    }
}

// Antenna velocity h = v + R ((gyro - gyro_bias) x antenna_offset).
// Use the same right-multiplicative attitude error and gated Joseph update as
// the upstream position model; do not overwrite nominal velocity directly.
fn update_gps_velocity(f: &mut Esekf, gyro: &V3, offset: &V3, measured: &V3, sigma: f64) -> bool {
    let rotation = quat_to_rot(&f.x.q);
    let rotational_velocity = (gyro - f.x.wb).cross(offset);
    let predicted = f.x.v + rotation * rotational_velocity;
    let mut h = Mat::<3, 15>::zeros();
    h.fixed_view_mut::<3, 3>(0, 3).copy_from(&M3::identity());
    h.fixed_view_mut::<3, 3>(0, 6)
        .copy_from(&(-rotation * skew(&rotational_velocity)));
    h.fixed_view_mut::<3, 3>(0, 12)
        .copy_from(&(rotation * skew(offset)));
    f.update(
        &(measured - predicted),
        &h,
        &(M3::identity() * sigma * sigma),
        GATE_3DOF,
    )
}

fn update_zero_velocity(f: &mut Esekf, sigma: f64) -> bool {
    let mut h = Mat::<3, 15>::zeros();
    h.fixed_view_mut::<3, 3>(0, 3).copy_from(&M3::identity());
    f.update(&(-f.x.v), &h, &(M3::identity() * sigma * sigma), GATE_3DOF)
}

#[cfg(test)]
#[path = "navigator_tests.rs"]
mod tests;
