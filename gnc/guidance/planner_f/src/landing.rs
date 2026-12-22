//! The entry point (`landing.LandingGuidance` and `guidance.PlannerF`).
//!
//! 1. First call: pick the time of flight, the smallest one for which the program is feasible
//!    (bisection, one SOCP per probe) plus a margin. The absolute touchdown time is then fixed.
//! 2. Every call: solve ONE program from the measured state to the pad over the remaining time.
//!    Fallbacks, in order: drop arrive-in-hover; extend the final time by 0.25, 0.5, 1.0 s (each
//!    first with, then without, arrive-in-hover); keep flying the previous plan.
//! 3. Every accepted plan has passed the dense limit check; between calls, [`LandingGuidance::reference`]
//!    evaluates the closed-form flat map at any instant.

use std::collections::HashMap;
use std::fmt;
use std::sync::Arc;
use std::time::Instant;

use clarabel::solver::SolverStatus;
use nalgebra::{Matrix3, UnitQuaternion, Vector3};

use crate::config::PlannerConfig;
use crate::flat::FlatTrajectory;
use crate::limits::{check_limits, LimitReport};
use crate::socp::{Fcg, InitialState};
use crate::spline::SplineBasis;

/// Navigation state, SI, world frame +z up.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VehicleState {
    pub position: Vector3<f64>,
    pub velocity: Vector3<f64>,
    /// Body-to-world attitude quaternion, scalar first [w, x, y, z]. Body +z is the thrust axis.
    pub attitude: [f64; 4],
    /// Body rate, rad/s.
    pub body_rate: Vector3<f64>,
    pub mass: f64,
}

/// Current actuator state, so each plan starts from where the gimbal is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Actuators {
    /// Flight-convention gimbal angles, rad: thrust direction (sin th cos ph, sin ph, cos th cos ph).
    pub gimbal_theta: f64,
    pub gimbal_phi: f64,
    /// Thrust magnitude, N.
    pub thrust_n: f64,
}

/// What the vehicle should be doing at one instant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Reference {
    pub position: Vector3<f64>,
    pub velocity: Vector3<f64>,
    pub acceleration: Vector3<f64>,
    /// Body +z axis in the world frame and its first two time derivatives.
    pub body_axis: Vector3<f64>,
    pub body_axis_rate: Vector3<f64>,
    pub body_axis_accel: Vector3<f64>,
    /// World angular velocity b x b' (the plan has zero roll rate).
    pub body_rate_world: Vector3<f64>,
    /// Thrust magnitude, N.
    pub throttle_n: f64,
    /// Axial thrust (along the body axis), N.
    pub axial_thrust_n: f64,
    /// Gimbal cone angle, rad.
    pub gimbal_angle: f64,
    /// Thrust vector, world frame, N.
    pub thrust_world: Vector3<f64>,
    pub mass: f64,
    /// Absolute touchdown time minus t, s.
    pub time_to_go: f64,
}

/// Summary of one call to [`LandingGuidance::update`].
#[derive(Debug, Clone, PartialEq)]
pub struct ReplanInfo {
    pub t: f64,
    pub spans: usize,
    /// Time to go the program was asked for (without extension), s.
    pub tf_requested: f64,
    pub tf_extension: f64,
    pub arrive_in_hover: bool,
    pub n_solves: usize,
    /// Sum of Clarabel solve times and the wall time of the whole replan, s.
    pub solve_time_s: f64,
    pub wall_time_s: f64,
    pub last_solver_status: Option<SolverStatus>,
    /// Fuel of the plan (from the flat map) and the program's bound on it, kg.
    pub fuel_plan: Option<f64>,
    pub fuel_bound: Option<f64>,
    pub limits: Option<LimitReport>,
}

/// Outcome of [`LandingGuidance::update`] when there is a plan to fly.
#[derive(Debug, Clone, PartialEq)]
pub enum PlanStatus {
    /// A new plan was accepted.
    NewPlan(ReplanInfo),
    /// The replan was infeasible, timed out or failed the limit check; the previous plan stays.
    KeptPrevious(ReplanInfo),
    /// Less than `lock_time_s` to go: no replan, the current plan stays.
    Locked,
}

/// Why there is no plan to fly.
#[derive(Debug, Clone, PartialEq)]
pub enum GuidanceError {
    InvalidState(&'static str),
    /// The time-of-flight search found no feasible landing.
    NoTimeOfFlight,
    /// The first plan was infeasible or failed the limit check (there is no previous plan).
    NoPlan(Box<ReplanInfo>),
}

impl fmt::Display for GuidanceError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidState(s) => write!(f, "invalid state: {s}"),
            Self::NoTimeOfFlight => write!(f, "no feasible time of flight"),
            Self::NoPlan(i) => write!(f, "no flyable plan at t = {:.3} s", i.t),
        }
    }
}

impl std::error::Error for GuidanceError {}

/// The plan being flown.
#[derive(Debug, Clone)]
pub struct ActivePlan {
    pub traj: FlatTrajectory,
    /// Absolute time at which the plan starts.
    pub t0: f64,
    pub fuel: f64,
    pub fuel_bound: f64,
    pub solve_time_s: f64,
    pub n_solves: usize,
    pub info: ReplanInfo,
}

/// Smallest tf in [lo, hi] with `feasible(tf)` (assumes monotone feasibility); doubles the bracket
/// outward in steps of 2 s up to `hi_max` (`guidance.bisect_min_tf`).
pub fn bisect_min_tf(
    mut feasible: impl FnMut(f64) -> bool,
    lo: f64,
    hi: f64,
    tol: f64,
    hi_max: f64,
) -> Option<f64> {
    let (mut lo, mut hi) = (lo, hi);
    while !feasible(hi) {
        lo = hi;
        hi += 2.0;
        if hi > hi_max {
            return None;
        }
    }
    if feasible(lo) {
        return Some(lo);
    }
    while hi - lo > tol {
        let mid = 0.5 * (lo + hi);
        if feasible(mid) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    Some(hi)
}

/// The programs a replan tries, in order: (final-time extension, arrive in hover). Without
/// extension first; at each final time with arrive-in-hover, then without; never past `tf_cap`.
pub fn fallback_sequence(
    tf: f64,
    extensions: &[f64],
    tf_cap: f64,
    arrive_in_hover: bool,
) -> Vec<(f64, bool)> {
    let hovers: &[bool] = if arrive_in_hover {
        &[true, false]
    } else {
        &[false]
    };
    std::iter::once(0.0)
        .chain(extensions.iter().copied())
        .take_while(|ext| tf + ext <= tf_cap)
        .flat_map(|ext| hovers.iter().map(move |&h| (ext, h)))
        .collect()
}

/// Flight-convention gimbal direction (`rotations.gimbal_dir`).
pub fn gimbal_dir(th: f64, ph: f64) -> Vector3<f64> {
    Vector3::new(th.sin() * ph.cos(), ph.sin(), th.cos() * ph.cos())
}

/// Planner F landing guidance.
#[derive(Debug, Clone)]
pub struct LandingGuidance {
    pub target: Vector3<f64>,
    pub config: PlannerConfig,
    bases: HashMap<usize, Arc<SplineBasis>>,
    programs: HashMap<(usize, bool, bool), Fcg>,
    tf_abs: Option<f64>,
    tf_first: Option<f64>,
    /// Found by `search_time_of_flight`, not used yet, s.
    tf_searched: Option<f64>,
    plan: Option<ActivePlan>,
    /// SOCPs used by the time-of-flight search and their total solver time, s.
    pub n_tf_solves: usize,
    pub tf_search_time_s: f64,
}

impl LandingGuidance {
    /// `target`: CG position when standing on the pad (world, m).
    pub fn new(target: Vector3<f64>, config: PlannerConfig) -> Self {
        Self {
            target,
            config,
            bases: HashMap::new(),
            programs: HashMap::new(),
            tf_abs: None,
            tf_first: None,
            tf_searched: None,
            plan: None,
            n_tf_solves: 0,
            tf_search_time_s: 0.0,
        }
    }

    /// The plan being flown, if any.
    pub fn plan(&self) -> Option<&ActivePlan> {
        self.plan.as_ref()
    }

    /// Absolute touchdown time, once the time of flight is chosen.
    pub fn tf_abs(&self) -> Option<f64> {
        self.tf_abs
    }

    fn program(&mut self, spans: usize, first: bool, hover: bool) -> &Fcg {
        let cfg = &self.config;
        let basis = self
            .bases
            .entry(spans)
            .or_insert_with(|| Arc::new(SplineBasis::new(spans)))
            .clone();
        self.programs
            .entry((spans, first, hover))
            .or_insert_with(|| Fcg {
                basis,
                vehicle: cfg.vehicle.clone(),
                limits: if first {
                    cfg.limits.clone()
                } else {
                    cfg.replan_limits()
                },
                samples_per_span: cfg.samples_per_span,
                reg: cfg.reg,
                phi0: cfg.phi0,
                slew: cfg.slew,
                hover_td: hover,
            })
    }

    /// Smallest feasible time of flight from `init`, plus the margin (`LandingGuidance.time_of_flight`).
    pub fn time_of_flight(&mut self, init: &InitialState, t_lat0: [f64; 2]) -> Option<f64> {
        let spans = self.config.spans;
        let eps = self.config.eps_nominal();
        let (lo, hi, tol, hi_max) = self.config.tof_search;
        let target = self.target;
        let f = self.program(spans, true, false).clone();
        let (mut n, mut st) = (0usize, 0.0f64);
        let tf = bisect_min_tf(
            |tf| {
                let o = f.solve(init, &target, tf, t_lat0, eps, None);
                n += 1;
                st += o.solve_time;
                o.coeffs.is_some()
            },
            lo,
            hi,
            tol,
            hi_max,
        );
        self.n_tf_solves = n;
        self.tf_search_time_s = st;
        tf.map(|tf| tf + self.config.tof_margin_s)
    }

    /// Validated start of a plan: the state, and the lateral thrust of the current gimbal deflection.
    fn start(
        &self,
        t: f64,
        state: &VehicleState,
        actuators: Option<Actuators>,
    ) -> Result<(InitialState, [f64; 2]), GuidanceError> {
        let q = state.attitude;
        let all = [
            t,
            state.mass,
            q[0],
            q[1],
            q[2],
            q[3],
            state.position.x,
            state.position.y,
            state.position.z,
            state.velocity.x,
            state.velocity.y,
            state.velocity.z,
            state.body_rate.x,
            state.body_rate.y,
            state.body_rate.z,
        ];
        if all.iter().any(|v| !v.is_finite()) {
            return Err(GuidanceError::InvalidState("non-finite value"));
        }
        if state.mass <= 0.0 {
            return Err(GuidanceError::InvalidState("mass must be positive"));
        }
        let qn = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
        if qn < 1e-9 {
            return Err(GuidanceError::InvalidState("zero quaternion"));
        }
        let rot: Matrix3<f64> =
            UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(q[0], q[1], q[2], q[3]))
                .to_rotation_matrix()
                .into_inner();
        let init = InitialState {
            r: state.position,
            v: state.velocity,
            m: state.mass,
            rot,
            w: state.body_rate,
        };
        let t_lat0 = match actuators {
            Some(a)
                if a.thrust_n.is_finite()
                    && a.gimbal_theta.is_finite()
                    && a.gimbal_phi.is_finite() =>
            {
                let tb = a.thrust_n * gimbal_dir(a.gimbal_theta, a.gimbal_phi);
                // the plan's gimbal limit is tighter than the tracker's
                let lim = 0.95 * self.config.limits.gimbal_plan.tan() * tb.z;
                [
                    tb.x.clamp(-lim.abs(), lim.abs()),
                    tb.y.clamp(-lim.abs(), lim.abs()),
                ]
            }
            _ => [0.0, 0.0],
        };
        Ok((init, t_lat0))
    }

    /// Search for the time of flight only (about ten SOCPs) and keep it for the first plan, which is
    /// then one SOCP from a fresh state. For a caller that keeps flying during the search: a plan made
    /// from the state the search started at would begin in the past. Does nothing once there is a plan.
    pub fn search_time_of_flight(
        &mut self,
        t: f64,
        state: &VehicleState,
        actuators: Option<Actuators>,
    ) -> Result<(), GuidanceError> {
        if self.tf_abs.is_some() {
            return Ok(());
        }
        let (init, t_lat0) = self.start(t, state, actuators)?;
        self.tf_searched = self.time_of_flight(&init, t_lat0);
        match self.tf_searched {
            Some(_) => Ok(()),
            None => Err(GuidanceError::NoTimeOfFlight),
        }
    }

    /// Plan from `state` at absolute time `t` (call at up to 10 Hz). `actuators`: the gimbal
    /// deflection and thrust right now; `None` plans from a centred gimbal.
    pub fn update(
        &mut self,
        t: f64,
        state: &VehicleState,
        actuators: Option<Actuators>,
    ) -> Result<PlanStatus, GuidanceError> {
        let (init, t_lat0) = self.start(t, state, actuators)?;
        if let (Some(_), Some(tf_abs)) = (&self.plan, self.tf_abs) {
            if tf_abs - t <= self.config.lock_time_s {
                return Ok(PlanStatus::Locked);
            }
        }
        let wall0 = Instant::now();
        if self.tf_abs.is_none() {
            let searched = self.tf_searched.take();
            match searched.or_else(|| self.time_of_flight(&init, t_lat0)) {
                Some(tf) => self.tf_abs = Some(t + tf),
                None => return Err(GuidanceError::NoTimeOfFlight),
            }
        }
        let tf = self.tf_abs.expect("set above") - t;
        let first = self.plan.is_none();
        let cfg = self.config.clone();
        let spans = if first {
            self.tf_first = Some(tf);
            cfg.spans
        } else {
            let tf_first = self.tf_first.unwrap_or(tf);
            let s = (cfg.spans as f64 * tf / tf_first).round_ties_even() as i64;
            let cap = ((tf / cfg.span_min_s).floor() as i64).max(1);
            s.min(cfg.spans as i64).min(cap).max(cfg.min_spans as i64) as usize
        };
        let eps = cfg.eps_at(state.mass);
        let target = self.target;
        let mut info = ReplanInfo {
            t,
            spans,
            tf_requested: tf,
            tf_extension: 0.0,
            arrive_in_hover: false,
            n_solves: 0,
            solve_time_s: 0.0,
            wall_time_s: 0.0,
            last_solver_status: None,
            fuel_plan: None,
            fuel_bound: None,
            limits: None,
        };
        let mut found: Option<(FlatTrajectory, f64)> = None;
        for (ext, hover) in
            fallback_sequence(tf, &cfg.tf_extensions, cfg.tf_cap_s, cfg.arrive_in_hover)
        {
            let time_limit = match cfg.fallback_budget_s {
                Some(b) => {
                    let left = b - wall0.elapsed().as_secs_f64();
                    if left <= 0.0 {
                        tracing::warn!(t, "planner F fallback chain out of time");
                        break;
                    }
                    Some(left)
                }
                None => None,
            };
            let (traj, out) = self.program(spans, first, hover).plan(
                &init,
                &target,
                tf + ext,
                t_lat0,
                eps,
                time_limit,
            );
            info.n_solves += 1;
            info.solve_time_s += out.solve_time;
            info.last_solver_status = Some(out.status);
            if let Some(traj) = traj {
                info.tf_extension = ext;
                info.arrive_in_hover = hover;
                found = Some((traj, out.fuel_bound));
                break;
            }
        }
        let keep_or_fail = |mut info: ReplanInfo, has_plan: bool| {
            info.wall_time_s = wall0.elapsed().as_secs_f64();
            if has_plan {
                Ok(PlanStatus::KeptPrevious(info))
            } else {
                Err(GuidanceError::NoPlan(Box::new(info)))
            }
        };
        let Some((traj, fuel_bound)) = found else {
            tracing::debug!(t, "planner F: no feasible replan");
            return keep_or_fail(info, !first);
        };
        let fuel = state.mass - traj.final_mass();
        info.fuel_plan = Some(fuel);
        info.fuel_bound = Some(fuel_bound);
        let rep = check_limits(
            &traj,
            &cfg.vehicle,
            &cfg.replan_limits(),
            &init,
            &self.target,
            cfg.check_points,
        );
        info.limits = Some(rep);
        if !rep.checks.passed() {
            // never fly a plan that fails the check; the Python reference flies a failing FIRST plan
            tracing::warn!(t, checks = ?rep.checks, "planner F plan failed the limit check");
            return keep_or_fail(info, !first);
        }
        info.wall_time_s = wall0.elapsed().as_secs_f64();
        self.tf_abs = Some(t + traj.tf);
        self.plan = Some(ActivePlan {
            traj,
            t0: t,
            fuel,
            fuel_bound,
            solve_time_s: info.solve_time_s,
            n_solves: info.n_solves,
            info: info.clone(),
        });
        Ok(PlanStatus::NewPlan(info))
    }

    /// Reference at absolute time `t` from the current plan (clamped to the plan's span).
    /// `None` before the first accepted plan.
    pub fn reference(&self, t: f64) -> Option<Reference> {
        let p = self.plan.as_ref()?;
        let tau = (t - p.t0).clamp(0.0, p.traj.tf);
        let e = p.traj.eval(tau, true);
        let mp = e.mass?;
        Some(Reference {
            position: e.r,
            velocity: e.v,
            acceleration: e.acc,
            body_axis: e.jet.b,
            body_axis_rate: e.jet.bd,
            body_axis_accel: e.jet.bdd,
            body_rate_world: e.jet.b.cross(&e.jet.bd),
            throttle_n: mp.thrust,
            axial_thrust_n: mp.axial,
            gimbal_angle: e.gim_tan.atan(),
            thrust_world: mp.axial * e.jet.b + mp.lateral_world,
            mass: mp.m,
            time_to_go: self.tf_abs.unwrap_or(p.t0 + p.traj.tf) - t,
        })
    }
}
