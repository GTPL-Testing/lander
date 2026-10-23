// SPDX-License-Identifier: MPL-2.0
// Adapted from monoprop-flight-software 7a956b6, Monoprop/Drone/src/navigator.rs.
//! Upstream navigator flow adapted to the prototype: timestamped inputs,
//! stationary startup averaging, EKF-owned state and no continuous pad updates.
use crate::config::{CONFIG, Config};
use crate::imu_pair::ImuPair;
use crate::nav_inputs::{self, ImuSample};
use crate::state::{SensorData, VehicleState};
use crate::traits::Navigator;
use Estimation::{
    ComplexField, Esekf, GRAVITY, ImuSpec, LidarConfig, M3, Nominal, Quat, RealField, V3, align,
    initial_covariance, lidar_ground_z, mag_reference,
};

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
    ground_measured: bool,
    imu_gaps: u32,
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
            ground_measured: false,
            imu_gaps: 0,
        }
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
        NavigationStatus {
            aligned: self.is_aligned(),
            alignment_samples: self.window.imu,
            ground_measured: self.ground_measured,
            last_imu_us: self.last_imu,
            imu_gaps: self.imu_gaps,
        }
    }

    /// Upstream timestamped sensor contract. The board supplies A only; B is for
    /// a second physical IMU, never a duplicated A reading.
    pub fn update_inputs(
        &mut self,
        data: &nav_inputs::SensorData,
        now_us: u64,
        in_prelaunch: bool,
    ) -> Option<VehicleState> {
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
        if let Some(sample) = self.pair.combine(a.as_ref(), b.as_ref()) {
            self.imu(&sample, in_prelaunch);
        }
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
        if let Some(s) = data.lidar.filter(|s| {
            s.range.is_finite()
                && s.range >= self.lidar.min_range
                && s.range <= self.lidar.max_range
                && newer(&mut self.last_lidar, s.t_us, now_us)
        }) {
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
        if let Some(s) = data.gps.filter(|s| {
            s.position.iter().all(|v| v.is_finite())
                && s.sigma.iter().all(|v| v.is_finite() && *v > 0.0)
                && newer(&mut self.last_gps, s.t_us, now_us)
        }) {
            if let Some(f) = self.filter.as_mut() {
                f.update_gps_offset(
                    &v3(s.position),
                    &v3(s.sigma),
                    &v3(self.cfg.gps_antenna_offset),
                );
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
        let (accel, gyro) = (v3(s.accel), v3(s.gyro));
        let gap = dt_us.is_some_and(|dt| dt >= self.cfg.imu_max_gap_us);
        if gap {
            self.imu_gaps = self.imu_gaps.saturating_add(1);
            self.window = Window::default();
        }
        match self.filter.as_mut() {
            Some(f) => {
                if !gap && dt_us.is_some_and(|dt| f.predict(&accel, &gyro, dt as f64 * 1e-6)) {
                    self.gyro = gyro;
                }
            }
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
            || (w.ranges < c.pad_ground_samples && c.pad_imu_height_above_pad <= 0.0)
        {
            return;
        }
        let spec = ImuSpec::from_densities(
            c.imu_accel_noise_density,
            c.imu_gyro_noise_density,
            c.imu_accel_bias_random_walk,
            c.imu_gyro_bias_random_walk,
            c.imu_rate_hz,
        );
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
            // One-time gyro bias from real still samples. No continuous pad updates.
            f.x.wb = w.gyro / f64::from(w.imu);
            if w.ranges >= c.pad_ground_samples {
                if let Some(g) = lidar_ground_z(&f.x, w.range / f64::from(w.ranges), &self.lidar) {
                    self.lidar.ground_z = g;
                    self.ground_measured = true;
                }
            }
            if !self.ground_measured && c.pad_imu_height_above_pad <= 0.0 {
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
        };
        self.update_inputs(&inputs, t_us, in_prelaunch)
    }

    fn is_ready(&self) -> bool {
        self.is_aligned()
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

#[cfg(test)]
#[path = "navigator_tests.rs"]
mod tests;
