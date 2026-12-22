//! Per-plan limit check (`flatcert.check_limits` with `frame=False`).
//!
//! Evaluates the exact flat map on a dense grid and compares throttle, gimbal cone angle, gimbal
//! and throttle slew, tilt, altitude / glide slope and the boundary conditions with the PHYSICAL
//! limits. The `*_plan` checks compare with the planning limits; they are reported, not required.

use nalgebra::Vector3;

use crate::config::{PlanningLimits, VehicleModel};
use crate::flat::{linspace, FlatTrajectory};
use crate::socp::InitialState;

/// Which checks passed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Checks {
    pub throttle: bool,
    pub throttle_plan: bool,
    pub gimbal: bool,
    pub gimbal_plan: bool,
    pub gimbal_rate: bool,
    pub thrust_rate: bool,
    pub tilt: bool,
    /// CG speed within `PlanningLimits::max_speed` (true when there is no limit).
    pub speed: bool,
    pub state: bool,
    pub boundary: bool,
    pub terminal: bool,
}

impl Checks {
    /// Every check against physical limits and conditions (the `*_plan` ones are informative).
    pub fn passed(&self) -> bool {
        self.throttle
            && self.gimbal
            && self.gimbal_rate
            && self.thrust_rate
            && self.tilt
            && self.speed
            && self.state
            && self.boundary
            && self.terminal
    }
}

/// Peaks and residuals of a plan on the dense grid.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct LimitReport {
    pub t_min: f64,
    pub t_max: f64,
    pub gimbal_cone_max_deg: f64,
    pub gimbal_rate_max_dps: f64,
    pub thrust_rate_max: f64,
    pub tilt_max_deg: f64,
    pub speed_max: f64,
    pub body_rate_max: f64,
    pub glide_violation: f64,
    pub bc_r0: f64,
    pub bc_v0: f64,
    pub bc_b0: f64,
    pub bc_w0: f64,
    pub defect_r: f64,
    pub defect_v: f64,
    pub terminal_tilt_deg: f64,
    pub terminal_rate: f64,
    pub m_final: f64,
    pub checks: Checks,
}

/// Check `traj` (planned from `init` to `target`) on `n` evenly spaced instants.
pub fn check_limits(
    traj: &FlatTrajectory,
    veh: &VehicleModel,
    lim: &PlanningLimits,
    init: &InitialState,
    target: &Vector3<f64>,
    n: usize,
) -> LimitReport {
    let n = n.max(2);
    let ts = linspace(0.0, traj.tf, n);
    let mut r = LimitReport {
        t_min: f64::INFINITY,
        t_max: f64::NEG_INFINITY,
        ..Default::default()
    };
    let mut gim_tan_max = f64::NEG_INFINITY;
    let mut gim_rate_max = f64::NEG_INFINITY;
    let mut tilt_max = f64::NEG_INFINITY;
    let mut w2_max = f64::NEG_INFINITY;
    let mut gs = f64::NEG_INFINITY;
    let mut rz_min = f64::INFINITY;
    let mut first = None;
    let mut last = None;
    let mut finite = true;
    for (k, &t) in ts.iter().enumerate() {
        let e = traj.eval(t, true);
        let mp = e.mass.expect("evaluated with mass");
        finite &= [
            mp.thrust,
            mp.thrust_dot,
            e.gim_tan,
            e.gim_rate,
            e.jet.w2,
            e.r.x,
            e.r.y,
            e.r.z,
        ]
        .iter()
        .all(|v| v.is_finite());
        r.t_min = r.t_min.min(mp.thrust);
        r.t_max = r.t_max.max(mp.thrust);
        r.thrust_rate_max = r.thrust_rate_max.max(mp.thrust_dot.abs());
        gim_tan_max = gim_tan_max.max(e.gim_tan);
        gim_rate_max = gim_rate_max.max(e.gim_rate);
        let tilt = e.jet.b.z.clamp(-1.0, 1.0).acos();
        tilt_max = tilt_max.max(tilt);
        w2_max = w2_max.max(e.jet.w2);
        // the start is given, not planned
        if k >= 1 {
            r.speed_max = r.speed_max.max(e.v.norm());
        }
        let rz = e.r.z - target.z;
        rz_min = rz_min.min(rz);
        if k >= 1 {
            let lat = ((e.r.x - target.x).powi(2) + (e.r.y - target.y).powi(2)).sqrt();
            if let Some(g) = lim.glide_slope {
                gs = gs.max(lat * g.tan() - rz);
            }
        }
        if k == 0 {
            first = Some(e);
        }
        if k == n - 1 {
            last = Some((e, tilt, mp.m));
        }
    }
    let e0 = first.expect("n >= 2");
    let (ef, tilt_f, m_f) = last.expect("n >= 2");
    let gs = if lim.glide_slope.is_none() { 0.0 } else { gs };
    r.gimbal_cone_max_deg = gim_tan_max.atan().to_degrees();
    r.gimbal_rate_max_dps = gim_rate_max.to_degrees();
    r.tilt_max_deg = tilt_max.to_degrees();
    r.body_rate_max = w2_max.sqrt();
    r.glide_violation = gs.max(-rz_min);
    r.bc_r0 = (e0.r - init.r).norm();
    r.bc_v0 = (e0.v - init.v).norm();
    let b0: Vector3<f64> = init.rot.column(2).into();
    r.bc_b0 = (e0.jet.b - b0).norm();
    r.bc_w0 = (e0.jet.bd - init.rot * Vector3::new(init.w[1], -init.w[0], 0.0)).norm();
    r.defect_r = (ef.r - target).norm();
    r.defect_v = ef.v.norm();
    r.terminal_tilt_deg = tilt_f.to_degrees();
    r.terminal_rate = ef.jet.w2.sqrt();
    r.m_final = m_f;
    let tol = 1e-6;
    // flight-convention per-axis angles are bounded by the cone angle (claim N1), so the cone angle
    // is compared with the per-axis physical limit, as the Python check does with frame=False
    r.checks = Checks {
        throttle: veh.t_min_n - tol <= r.t_min && r.t_max <= veh.t_max_n + tol,
        throttle_plan: lim.t_min_plan - tol <= r.t_min && r.t_max <= lim.t_max_plan + tol,
        gimbal: r.gimbal_cone_max_deg <= veh.gimbal_max_rad.to_degrees() + tol,
        gimbal_plan: r.gimbal_cone_max_deg <= lim.gimbal_plan.to_degrees() + tol,
        gimbal_rate: r.gimbal_rate_max_dps <= veh.gimbal_rate_max_rad_s.to_degrees() + tol,
        thrust_rate: r.thrust_rate_max <= veh.thrust_rate_max_n_s + tol,
        tilt: r.tilt_max_deg <= lim.tilt_max.to_degrees() + tol,
        speed: lim.max_speed.is_none_or(|v| r.speed_max <= v + tol),
        state: r.glide_violation <= 0.02,
        boundary: r.bc_r0.max(r.bc_v0).max(r.bc_b0).max(r.bc_w0) <= tol,
        terminal: r.defect_r <= tol
            && r.defect_v <= tol
            && r.terminal_tilt_deg <= 1e-4
            && r.terminal_rate <= tol,
    };
    if !finite {
        // a NaN would slip through the max() folds above; never pass such a plan
        r.checks = Checks::default();
    }
    r
}
