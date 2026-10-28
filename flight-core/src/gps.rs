//! WGS84 receiver fixes to a fixed, launch-relative navigation frame.
//! Coordinate reference: https://gssc.esa.int/navipedia/index.php/Transformations_between_ECEF_and_ENU_coordinates
use crate::{
    config::Config,
    nav_inputs::{GpsSample, GpsVelocitySample},
};
use Estimation::{ComplexField, M3, V3};

const WEEK_MS: u32 = 604_800_000;

#[derive(Clone, Copy, Debug)]
pub struct GpsFix {
    /// Monotonic time when the checksum-valid packet finished arriving, not UTC.
    pub received_us: u64,
    pub time_of_week_ms: u32,
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    pub ellipsoid_height_m: f64,
    pub velocity_ned_mps: [f64; 3],
    pub horizontal_accuracy_m: f64,
    pub vertical_accuracy_m: f64,
    pub speed_accuracy_mps: f64,
}

impl GpsFix {
    pub fn valid(&self) -> bool {
        self.time_of_week_ms < WEEK_MS
            && (-90.0..=90.0).contains(&self.latitude_deg)
            && (-180.0..=180.0).contains(&self.longitude_deg)
            && self.ellipsoid_height_m.is_finite()
            && self.velocity_ned_mps.iter().all(|v| v.is_finite())
            && self.horizontal_accuracy_m.is_finite()
            && self.vertical_accuracy_m.is_finite()
            && self.speed_accuracy_mps.is_finite()
            && (0.0..=5.0).contains(&self.horizontal_accuracy_m)
            && (0.0..=10.0).contains(&self.vertical_accuracy_m)
            && (0.0..=2.0).contains(&self.speed_accuracy_mps)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct LocalGps {
    pub position: GpsSample,
    pub velocity: GpsVelocitySample,
}

struct Origin {
    ecef: V3,
    ecef_to_enu: M3,
    antenna_nav: V3,
    sigma: V3,
}

struct OriginWindow {
    reference: V3,
    ecef_to_enu: M3,
    mean: V3,
    low: V3,
    high: V3,
    sigma: V3,
    samples: u32,
    start_us: u64,
    last_us: u64,
    start_epoch: u32,
}

#[derive(Default)]
pub struct GpsReference {
    origin: Option<Origin>,
    window: Option<OriginWindow>,
    last_epoch: Option<u32>,
    last_received: Option<u64>,
    last_speed: f64,
}

impl GpsReference {
    pub fn has_origin(&self) -> bool {
        self.origin.is_some()
    }

    pub fn origin_progress(&self) -> (u32, u64) {
        self.window
            .as_ref()
            .map_or((0, 0), |w| (w.samples, w.last_us - w.start_us))
    }

    /// A frozen reference survives motion, GPS outages and flight. Only the
    /// unfinished startup window may be discarded.
    pub fn maintain_window(&mut self, still: bool, now_us: u64, max_age_us: u64) {
        if !still
            || self
                .window
                .as_ref()
                .is_some_and(|w| now_us.saturating_sub(w.last_us) > max_age_us)
        {
            self.window = None;
        }
    }

    pub fn pad_motion_veto(&self, now_us: u64, c: &Config) -> bool {
        self.last_received.is_some_and(|t| {
            now_us < t || now_us - t > c.gps_max_age_us || self.last_speed > c.pad_gps_speed_max
        })
    }

    /// `antenna_nav` is the EKF's antenna position while still on the pad.
    /// Never establish/rebase the reference in flight or on reacquisition.
    pub fn project(
        &mut self,
        fix: GpsFix,
        now_us: u64,
        cfg: &Config,
        antenna_nav: V3,
        allow_origin: bool,
    ) -> Option<LocalGps> {
        if !cfg.gps_enabled
            || !fix.valid()
            || fix.received_us > now_us
            || now_us - fix.received_us > cfg.gps_max_age_us
            || self
                .last_received
                .is_some_and(|last| fix.received_us <= last)
        {
            self.window = None;
            return None;
        }
        if let Some(last) = self.last_epoch {
            let advance = (u64::from(fix.time_of_week_ms) + u64::from(WEEK_MS) - u64::from(last))
                % u64::from(WEEK_MS);
            // Duplicates/backward epochs never become fresh just because polled again.
            if advance == 0 || advance >= u64::from(WEEK_MS / 2) {
                return None;
            }
        }
        self.last_epoch = Some(fix.time_of_week_ms);
        self.last_received = Some(fix.received_us);
        self.last_speed = V3::from(fix.velocity_ned_mps).norm();
        let sigma = V3::new(
            fix.horizontal_accuracy_m.max(cfg.gps_sigma_pos),
            fix.horizontal_accuracy_m.max(cfg.gps_sigma_pos),
            fix.vertical_accuracy_m.max(cfg.gps_sigma_pos),
        );
        if self.origin.is_none() {
            if !allow_origin || self.last_speed > cfg.pad_gps_speed_max {
                self.window = None;
                return None;
            }
            self.maintain_window(true, fix.received_us, cfg.gps_max_age_us);
            let point = ecef(&fix);
            let w = self.window.get_or_insert_with(|| OriginWindow {
                reference: point,
                ecef_to_enu: enu_rotation(fix.latitude_deg, fix.longitude_deg),
                mean: point,
                low: V3::zeros(),
                high: V3::zeros(),
                sigma,
                samples: 0,
                start_us: fix.received_us,
                last_us: fix.received_us,
                start_epoch: fix.time_of_week_ms,
            });
            let relative = w.ecef_to_enu * (point - w.reference);
            for i in 0..3 {
                w.low[i] = w.low[i].min(relative[i]);
                w.high[i] = w.high[i].max(relative[i]);
                w.sigma[i] = w.sigma[i].max(sigma[i]);
            }
            let span = w.high - w.low;
            if ComplexField::sqrt(span.x * span.x + span.y * span.y)
                > cfg.gps_origin_max_horizontal_span
                || span.z > cfg.gps_origin_max_vertical_span
            {
                self.window = None;
                return None;
            }
            w.samples = w.samples.saturating_add(1);
            w.mean += (point - w.mean) / f64::from(w.samples);
            w.last_us = fix.received_us;
            let epoch_span_us = ((u64::from(fix.time_of_week_ms) + u64::from(WEEK_MS)
                - u64::from(w.start_epoch))
                % u64::from(WEEK_MS))
                * 1000;
            if w.samples < cfg.gps_origin_min_fixes
                || w.last_us - w.start_us < cfg.gps_origin_window_us
                || epoch_span_us < cfg.gps_origin_window_us
            {
                return None;
            }
            self.origin = Some(Origin {
                ecef: w.mean,
                ecef_to_enu: w.ecef_to_enu,
                antenna_nav,
                // Fix errors are correlated: do not divide accuracy by sqrt(N).
                sigma: w.sigma,
            });
            self.window = None;
        }
        let origin = self.origin.as_ref()?;
        let enu_to_nav = nav_rotation(cfg);
        let position =
            enu_to_nav * origin.ecef_to_enu * (ecef(&fix) - origin.ecef) + origin.antenna_nav;
        // NED velocity is relative to the receiver's current tangent plane.
        let [north, east, down] = fix.velocity_ned_mps;
        let velocity = enu_to_nav
            * origin.ecef_to_enu
            * enu_rotation(fix.latitude_deg, fix.longitude_deg).transpose()
            * V3::new(east, north, -down);
        // Include the uncertainty of the fixed origin. Horizontal sigmas are
        // isotropic, so a yaw-only rotation preserves this diagonal noise model.
        let sigma = (sigma.component_mul(&sigma) + origin.sigma.component_mul(&origin.sigma))
            .map(ComplexField::sqrt);
        Some(LocalGps {
            position: GpsSample {
                t_us: fix.received_us,
                position: position.into(),
                sigma: sigma.into(),
            },
            velocity: GpsVelocitySample {
                t_us: fix.received_us,
                velocity: velocity.into(),
                sigma: fix.speed_accuracy_mps.max(cfg.gps_sigma_vel),
            },
        })
    }
}

fn nav_rotation(cfg: &Config) -> M3 {
    let angle = if cfg.mag_enabled {
        0.0
    } else {
        cfg.align_launch_yaw_rad + cfg.gps_launch_heading_deg.to_radians()
            - core::f64::consts::FRAC_PI_2
    };
    let (s, c) = (ComplexField::sin(angle), ComplexField::cos(angle));
    M3::new(c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0)
}

fn enu_rotation(latitude: f64, longitude: f64) -> M3 {
    let (lat, lon) = (latitude.to_radians(), longitude.to_radians());
    let (sp, cp) = (ComplexField::sin(lat), ComplexField::cos(lat));
    let (sl, cl) = (ComplexField::sin(lon), ComplexField::cos(lon));
    M3::new(-sl, cl, 0.0, -sp * cl, -sp * sl, cp, cp * cl, cp * sl, sp)
}

fn ecef(fix: &GpsFix) -> V3 {
    let (lat, lon) = (
        fix.latitude_deg.to_radians(),
        fix.longitude_deg.to_radians(),
    );
    let (sp, cp) = (ComplexField::sin(lat), ComplexField::cos(lat));
    let (sl, cl) = (ComplexField::sin(lon), ComplexField::cos(lon));
    const A: f64 = 6_378_137.0;
    const E2: f64 = 6.694_379_990_141_316_5e-3;
    let n = A / ComplexField::sqrt(1.0 - E2 * sp * sp);
    V3::new(
        (n + fix.ellipsoid_height_m) * cp * cl,
        (n + fix.ellipsoid_height_m) * cp * sl,
        (n * (1.0 - E2) + fix.ellipsoid_height_m) * sp,
    )
}

#[cfg(test)]
#[path = "gps_tests.rs"]
mod tests;
