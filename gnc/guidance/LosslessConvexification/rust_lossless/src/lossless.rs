//! Lossless-convexification powered-descent guidance (3DOF, fixed final time per attempt).
//!
//! Formulation (Acikmese & Ploen 2007, Blackmore et al. 2010), with the change of variables
//! `u = T / m`, `sigma = Gamma / m`, `w = ln m`:
//!
//! * Dynamics, exact zero-order hold on `u` and `sigma` over each step of length `dt`:
//!   `r+ = r + dt v + dt^2/2 (u + g)`, `v+ = v + dt (u + g)`, `w+ = w - alpha dt sigma`.
//! * Thrust relaxation: `||u_k|| <= sigma_k`.
//! * Thrust bounds about `z0_k = ln(m0 - alpha rho2 t_k)` (clamped at the dry mass):
//!   `mu1 [1 - (w - z0) + (w - z0)^2 / 2] <= sigma <= mu2 [1 - (w - z0)]`, with
//!   `mu1 = rho1 exp(-z0)`, `mu2 = rho2 exp(-z0)`. The lower bound is a second-order cone.
//! * Log-mass box: `ln(m0 - alpha rho2 t_k) <= w_k <= ln(m0 - alpha rho1 t_k)`.
//! * Pointing: `d . u_k >= sigma_k cos(theta)` (thrust within `theta` of `d`).
//! * Optional glide-slope cones and a terminal lateral tube.
//!
//! The objective is fuel, `sum sigma_k dt`. `solve()` runs a coarse line search over the number of
//! steps to find the shortest feasible time of flight, then refines at the fine step size.

use clarabel::algebra::*;
use clarabel::solver::*;
use std::time::Instant;

const G0: f64 = vehicle::G0;
const GRAVITY: [f64; 3] = [0.0, 0.0, -G0];
const GROUND_Z_EPSILON: f64 = 1.0e-9;
/// Floor on reference masses, as a fraction of the initial mass, so `ln` never sees zero or a
/// negative number.
const MASS_FLOOR_FRACTION: f64 = 1.0e-6;
/// Largest glide-slope elevation angle accepted; steeper values are clamped to this.
const MAX_GLIDE_SLOPE_RAD: f64 = 89.0 * std::f64::consts::PI / 180.0;

/// Configuration and working state of the solver. Construct with struct-update syntax over
/// `Default::default()` so new fields do not break callers.
#[allow(non_snake_case)]
pub struct LosslessSolver {
    pub landing_point: [f64; 3],
    pub initial_position: [f64; 3],
    pub initial_velocity: [f64; 3],
    /// Glide-slope angle in radians, measured as an **elevation angle above the horizontal**.
    /// With the bottom cone on, every interior node must satisfy
    /// `z_k - z_b >= tan(glide_slope) * ||[x_k - x_b, y_k - y_b]||`, where `b` is the lower endpoint.
    /// `0` only forbids going below the lower endpoint; larger values force a steeper approach.
    /// Values are clamped to `[0, 89 deg]`.
    pub glide_slope: f64,
    /// Cone opening upward from the lower endpoint (the classic landing glide slope). Off by default.
    pub use_bottom_glide_slope: bool,
    /// Cone opening downward from the upper endpoint. Off by default. When the upper endpoint is
    /// the initial position and the vehicle is climbing, the apex is lifted by the minimum height
    /// the vehicle must still gain, so replans with upward initial velocity stay feasible.
    pub use_top_glide_slope: bool,
    pub use_terminal_lateral_hard_tube: bool,
    pub terminal_lateral_hard_tube_time_s: f64,
    pub terminal_lateral_hard_tube_radius_m: f64,
    /// Speed limit, applied at every node after the initial one.
    pub max_velocity: f64,
    pub dry_mass: f64,
    pub fuel_mass: f64,
    /// Mass flow per unit thrust, `1 / (g0 Isp)`, kg/(N s).
    pub alpha: f64,
    pub lower_thrust_bound: f64,
    pub upper_thrust_bound: f64,
    /// Maximum angle between the thrust and `pointing_direction`, rad.
    pub tvc_range_rad: f64,
    pub coarse_line_search_delta_t: f64,
    pub fine_line_search_delta_t: f64,
    pub coarse_delta_t: f64,
    pub fine_delta_t: f64,
    /// Step used by `solve_at_current_time`; set by `solve()`.
    pub delta_t: f64,
    pub pointing_direction: [f64; 3],
    /// Number of steps used by `solve_at_current_time`; set by `solve()`.
    pub N: i64,
    pub start_time: Instant,
    /// Wall-clock budget for one `solve()` call (and for a single `solve_at_current_time` call),
    /// seconds. Each Clarabel solve is also capped to the remaining budget.
    pub timeout: f64,
    /// Upper cap on the time of flight searched by `solve()`, seconds. Matters when the minimum
    /// thrust or `alpha` is zero, where fuel gives no bound.
    pub max_time_of_flight_s: f64,
    /// Number of fine-pass step counts tried, starting from the coarse time of flight and
    /// stepping up by `fine_line_search_delta_t`.
    pub fine_search_attempts: u32,
}

#[derive(Debug, Clone)]
pub struct TrajectoryResult {
    pub positions: Vec<[f64; 3]>,
    pub velocities: Vec<[f64; 3]>,
    pub masses: Vec<f64>,
    pub thrusts: Vec<[f64; 3]>,
    pub sigmas: Vec<f64>,
    pub time_of_flight_s: f64,
}

/// Outcome of `LosslessSolver::solve`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SolveStatus {
    /// Coarse and fine passes both converged; `trajectory` is the fine solution.
    Converged,
    /// The coarse pass converged but no fine attempt did. `trajectory` is `None`; the coarse
    /// solution is in `coarse_trajectory`.
    FineFailed,
    /// No feasible time of flight was found in the search range.
    Infeasible,
    /// The time budget ran out before any solution was found.
    TimedOut,
    /// Inputs are invalid (non-positive masses, step sizes or thrust limits, NaNs, ...).
    InvalidInput,
}

#[derive(Debug, Clone, Copy)]
pub struct SolveMetrics {
    pub attempts: u32,
    pub successes: u32,
    pub iterations: u32,
    pub clarabel_solve_time_s: f64,
    pub wall_time_s: f64,
    pub last_status: SolverStatus,
}

impl Default for SolveMetrics {
    fn default() -> Self {
        Self {
            attempts: 0,
            successes: 0,
            iterations: 0,
            clarabel_solve_time_s: 0.0,
            wall_time_s: 0.0,
            last_status: SolverStatus::Unsolved,
        }
    }
}

impl SolveMetrics {
    pub fn from_single_attempt(
        status: SolverStatus,
        iterations: u32,
        clarabel_solve_time_s: f64,
        wall_time_s: f64,
    ) -> Self {
        Self {
            attempts: 1,
            successes: if status == SolverStatus::Solved || status == SolverStatus::AlmostSolved {
                1
            } else {
                0
            },
            iterations,
            clarabel_solve_time_s,
            wall_time_s,
            last_status: status,
        }
    }

    pub fn accumulate(&mut self, other: &SolveMetrics) {
        self.attempts += other.attempts;
        self.successes += other.successes;
        self.iterations += other.iterations;
        self.clarabel_solve_time_s += other.clarabel_solve_time_s;
        self.wall_time_s += other.wall_time_s;
        self.last_status = other.last_status;
    }
}

pub struct SolveAttemptResult {
    pub trajectory: Option<TrajectoryResult>,
    pub metrics: SolveMetrics,
}

pub struct SolveRunResult {
    /// The fine solution. `Some` only when `status == SolveStatus::Converged`.
    pub trajectory: Option<TrajectoryResult>,
    pub coarse_metrics: SolveMetrics,
    pub fine_metrics: SolveMetrics,
    pub total_metrics: SolveMetrics,
    pub coarse_time_of_flight_s: Option<f64>,
    pub fine_time_of_flight_s: Option<f64>,
    pub status: SolveStatus,
    /// The coarse-pass solution, when the coarse pass converged.
    pub coarse_trajectory: Option<TrajectoryResult>,
}

impl Default for LosslessSolver {
    fn default() -> Self {
        LosslessSolver {
            landing_point: [0.0, 0.0, 0.0],
            initial_position: [0.0, 0.0, 0.0],
            initial_velocity: [0.0, 0.0, 0.0],
            glide_slope: 0.0,
            use_bottom_glide_slope: false,
            use_top_glide_slope: false,
            use_terminal_lateral_hard_tube: false,
            terminal_lateral_hard_tube_time_s: 0.0,
            terminal_lateral_hard_tube_radius_m: 0.0,
            max_velocity: 100.0,
            dry_mass: 0.0,
            fuel_mass: 0.0,
            alpha: 0.0,
            lower_thrust_bound: 0.0,
            upper_thrust_bound: 0.0,
            tvc_range_rad: (15.0_f64).to_radians(),
            coarse_line_search_delta_t: 1.0,
            fine_line_search_delta_t: 1.0,
            coarse_delta_t: 1.0,
            fine_delta_t: 1.0,
            delta_t: 1.0,
            pointing_direction: [0.0, 0.0, 1.0],
            N: 1,
            start_time: Instant::now(),
            timeout: 3.0,
            max_time_of_flight_s: 120.0,
            fine_search_attempts: 5,
        }
    }
}

/// Triplet and cone accumulator in Clarabel's `A x + s = b, s in K` form.
struct ProblemBuilder {
    rows: Vec<usize>,
    cols: Vec<usize>,
    vals: Vec<f64>,
    b: Vec<f64>,
    cones: Vec<SupportedConeT<f64>>,
    row: usize,
}

/// An affine expression `sum coeff * x[idx] + constant`.
struct Affine<'a> {
    terms: &'a [(usize, f64)],
    constant: f64,
}

impl ProblemBuilder {
    fn new() -> Self {
        Self {
            rows: Vec::new(),
            cols: Vec::new(),
            vals: Vec::new(),
            b: Vec::new(),
            cones: Vec::new(),
            row: 0,
        }
    }

    /// Pushes one row with `s = expr`, i.e. `A = -terms`, `b = constant`.
    fn push_row(&mut self, expr: &Affine) {
        for &(col, coeff) in expr.terms {
            if coeff != 0.0 {
                self.rows.push(self.row);
                self.cols.push(col);
                self.vals.push(-coeff);
            }
        }
        self.b.push(expr.constant);
        self.row += 1;
    }

    /// `expr == 0`.
    fn eq(&mut self, terms: &[(usize, f64)], constant: f64) {
        self.push_row(&Affine { terms, constant });
        self.cones.push(SupportedConeT::ZeroConeT(1));
    }

    /// `expr >= 0`.
    fn nonneg(&mut self, terms: &[(usize, f64)], constant: f64) {
        self.push_row(&Affine { terms, constant });
        self.cones.push(SupportedConeT::NonnegativeConeT(1));
    }

    /// `exprs[0] >= ||exprs[1..]||`.
    fn soc(&mut self, exprs: &[Affine]) {
        for expr in exprs {
            self.push_row(expr);
        }
        self.cones.push(SupportedConeT::SecondOrderConeT(exprs.len()));
    }
}

/// Variable offsets for a problem with `n` steps.
#[derive(Clone, Copy)]
struct Layout {
    x: usize,
    v: usize,
    w: usize,
    u: usize,
    sigma: usize,
    n_vars: usize,
}

impl Layout {
    fn new(n: usize) -> Self {
        let x = 0;
        let v = x + 3 * (n + 1);
        let w = v + 3 * (n + 1);
        let u = w + (n + 1);
        let sigma = u + 3 * n;
        Self {
            x,
            v,
            w,
            u,
            sigma,
            n_vars: sigma + n,
        }
    }
}

impl LosslessSolver {
    pub fn new() -> Self {
        LosslessSolver::default()
    }

    /// A solver preloaded with a vehicle's masses, thrust limits, mass-flow coefficient and
    /// gimbal range (`vehicle/*.toml`). Mission fields keep their defaults.
    pub fn from_vehicle(v: &vehicle::VehicleParams) -> Self {
        LosslessSolver {
            dry_mass: v.mass.dry_kg,
            fuel_mass: v.mass.propellant_kg(),
            alpha: v.propulsion.alpha().unwrap_or(0.0),
            lower_thrust_bound: v.propulsion.min_thrust_n,
            upper_thrust_bound: v.propulsion.max_thrust_n,
            tvc_range_rad: v.tvc.max_gimbal_rad(),
            ..Default::default()
        }
    }

    fn m0(&self) -> f64 {
        self.dry_mass + self.fuel_mass
    }

    /// Checks the physical parameters. Returns a description of the first problem found.
    pub fn validate(&self) -> Result<(), String> {
        let finite3 = |a: &[f64; 3]| a.iter().all(|x| x.is_finite());
        if !finite3(&self.initial_position)
            || !finite3(&self.initial_velocity)
            || !finite3(&self.landing_point)
            || !finite3(&self.pointing_direction)
        {
            return Err("positions, velocities and pointing direction must be finite".into());
        }
        if !(self.dry_mass > 0.0 && self.dry_mass.is_finite()) {
            return Err(format!("dry_mass must be positive, got {}", self.dry_mass));
        }
        if !(self.fuel_mass >= 0.0 && self.fuel_mass.is_finite()) {
            return Err(format!("fuel_mass must be non-negative, got {}", self.fuel_mass));
        }
        if !(self.alpha >= 0.0 && self.alpha.is_finite()) {
            return Err(format!("alpha must be non-negative, got {}", self.alpha));
        }
        if !(self.upper_thrust_bound > 0.0 && self.upper_thrust_bound.is_finite()) {
            return Err(format!(
                "upper_thrust_bound must be positive, got {}",
                self.upper_thrust_bound
            ));
        }
        if !(self.lower_thrust_bound >= 0.0 && self.lower_thrust_bound <= self.upper_thrust_bound) {
            return Err(format!(
                "lower_thrust_bound must be in [0, upper_thrust_bound], got {}",
                self.lower_thrust_bound
            ));
        }
        if !(self.max_velocity > 0.0) {
            return Err(format!("max_velocity must be positive, got {}", self.max_velocity));
        }
        let d = self.pointing_direction;
        if (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt() < 1.0e-9 {
            return Err("pointing_direction must be non-zero".into());
        }
        if !self.tvc_range_rad.is_finite() || !self.glide_slope.is_finite() {
            return Err("tvc_range_rad and glide_slope must be finite".into());
        }
        Ok(())
    }

    fn failed_attempt(start: Instant) -> SolveAttemptResult {
        SolveAttemptResult {
            trajectory: None,
            metrics: SolveMetrics::from_single_attempt(
                SolverStatus::Unsolved,
                0,
                0.0,
                start.elapsed().as_secs_f64(),
            ),
        }
    }

    /// Solves one SOCP with the current `N` and `delta_t`, capped at `timeout` seconds.
    pub fn solve_at_current_time(&mut self) -> SolveAttemptResult {
        self.solve_attempt(self.timeout)
    }

    fn solve_attempt(&mut self, time_limit_s: f64) -> SolveAttemptResult {
        let attempt_wall_start = Instant::now();
        if self.N < 1 || !(self.delta_t > 0.0) || !self.delta_t.is_finite() || time_limit_s <= 0.0 {
            tracing::debug!(n = self.N, dt = self.delta_t, "skipping attempt with no steps or no time");
            return Self::failed_attempt(attempt_wall_start);
        }
        if let Err(e) = self.validate() {
            tracing::warn!("invalid lossless solver input: {e}");
            return Self::failed_attempt(attempt_wall_start);
        }

        let n = self.N as usize;
        let dt = self.delta_t;
        let lay = Layout::new(n);
        let m0 = self.m0();
        let mass_floor = MASS_FLOOR_FRACTION * m0;
        let rho1 = self.lower_thrust_bound;
        let rho2 = self.upper_thrust_bound;
        let mut p = ProblemBuilder::new();

        // ---------- Initial conditions ----------
        for i in 0..3 {
            p.eq(&[(lay.x + i, 1.0)], -self.initial_position[i]);
            p.eq(&[(lay.v + i, 1.0)], -self.initial_velocity[i]);
        }
        p.eq(&[(lay.w, 1.0)], -m0.ln());

        // ---------- Dynamics: exact ZOH for the double integrator with gravity ----------
        let half_dt2 = 0.5 * dt * dt;
        for k in 0..n {
            for i in 0..3 {
                // x_{k+1} - x_k - dt v_k - dt^2/2 u_k - dt^2/2 g = 0
                p.eq(
                    &[
                        (lay.x + 3 * (k + 1) + i, 1.0),
                        (lay.x + 3 * k + i, -1.0),
                        (lay.v + 3 * k + i, -dt),
                        (lay.u + 3 * k + i, -half_dt2),
                    ],
                    -half_dt2 * GRAVITY[i],
                );
                // v_{k+1} - v_k - dt u_k - dt g = 0
                p.eq(
                    &[
                        (lay.v + 3 * (k + 1) + i, 1.0),
                        (lay.v + 3 * k + i, -1.0),
                        (lay.u + 3 * k + i, -dt),
                    ],
                    -dt * GRAVITY[i],
                );
            }
            // w_{k+1} - w_k + alpha dt sigma_k = 0
            p.eq(
                &[
                    (lay.w + k + 1, 1.0),
                    (lay.w + k, -1.0),
                    (lay.sigma + k, self.alpha * dt),
                ],
                0.0,
            );
        }

        // ---------- Terminal conditions ----------
        for i in 0..3 {
            p.eq(&[(lay.x + 3 * n + i, 1.0)], -self.landing_point[i]);
            p.eq(&[(lay.v + 3 * n + i, 1.0)], 0.0);
        }

        // ---------- Per-step thrust constraints ----------
        let d = {
            let d = self.pointing_direction;
            let norm = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            [d[0] / norm, d[1] / norm, d[2] / norm]
        };
        let cos_theta = self.tvc_range_rad.cos();
        for k in 0..n {
            let t_k = k as f64 * dt;
            let w_k = lay.w + k;
            let s_k = lay.sigma + k;
            let u_k = lay.u + 3 * k;

            // Reference log mass at max thrust, clamped at the dry mass so it stays finite past
            // burnout (all feasible masses are >= dry mass anyway).
            let z0 = (m0 - self.alpha * rho2 * t_k).max(self.dry_mass).max(mass_floor).ln();
            let exp_neg_z0 = (-z0).exp();
            let mu1 = rho1 * exp_neg_z0;
            let mu2 = rho2 * exp_neg_z0;

            // ||u_k|| <= sigma_k
            p.soc(&[
                Affine { terms: &[(s_k, 1.0)], constant: 0.0 },
                Affine { terms: &[(u_k, 1.0)], constant: 0.0 },
                Affine { terms: &[(u_k + 1, 1.0)], constant: 0.0 },
                Affine { terms: &[(u_k + 2, 1.0)], constant: 0.0 },
            ]);

            // sigma_k <= mu2 (1 - (w_k - z0))
            p.nonneg(&[(s_k, -1.0), (w_k, -mu2)], mu2 * (1.0 + z0));

            // sigma_k >= mu1 (1 - dz + dz^2 / 2), dz = w_k - z0, as the cone
            //   (sigma + mu1 dz - mu1/2) >= ||(mu1 dz, sigma + mu1 dz - 3 mu1 / 2)||
            if mu1 > 0.0 {
                p.soc(&[
                    Affine {
                        terms: &[(s_k, 1.0), (w_k, mu1)],
                        constant: -mu1 * z0 - 0.5 * mu1,
                    },
                    Affine { terms: &[(w_k, mu1)], constant: -mu1 * z0 },
                    Affine {
                        terms: &[(s_k, 1.0), (w_k, mu1)],
                        constant: -mu1 * z0 - 1.5 * mu1,
                    },
                ]);
            }

            // Pointing: d . u_k >= cos(theta) sigma_k
            p.nonneg(
                &[(u_k, d[0]), (u_k + 1, d[1]), (u_k + 2, d[2]), (s_k, -cos_theta)],
                0.0,
            );
        }

        // ---------- Log-mass box: ln(m0 - alpha rho2 t) <= w <= ln(m0 - alpha rho1 t) ----------
        for k in 1..=n {
            let t_k = k as f64 * dt;
            let w_k = lay.w + k;
            let z_lo = (m0 - self.alpha * rho2 * t_k).max(self.dry_mass).max(mass_floor).ln();
            let z_hi = (m0 - self.alpha * rho1 * t_k).max(mass_floor).ln();
            p.nonneg(&[(w_k, 1.0)], -z_lo);
            p.nonneg(&[(w_k, -1.0)], z_hi);
        }
        // Final mass: w_N >= ln(m_dry)
        p.nonneg(&[(lay.w + n, 1.0)], -self.dry_mass.ln());

        // ---------- Speed limit (the initial velocity is given, so it is not constrained) ----------
        for k in 1..=n {
            let v_k = lay.v + 3 * k;
            p.soc(&[
                Affine { terms: &[], constant: self.max_velocity },
                Affine { terms: &[(v_k, 1.0)], constant: 0.0 },
                Affine { terms: &[(v_k + 1, 1.0)], constant: 0.0 },
                Affine { terms: &[(v_k + 2, 1.0)], constant: 0.0 },
            ]);
        }

        // ---------- Terminal lateral hard tube ----------
        let use_tube = self.use_terminal_lateral_hard_tube
            && self.terminal_lateral_hard_tube_time_s > 0.0
            && self.terminal_lateral_hard_tube_radius_m >= 0.0;
        if use_tube {
            let tube_steps = ((self.terminal_lateral_hard_tube_time_s / dt).ceil() as usize).min(n);
            let initial_is_grounded = self.initial_position[2] <= GROUND_Z_EPSILON;
            let landing_is_grounded = self.landing_point[2] <= GROUND_Z_EPSILON;
            for k in 0..n {
                let x_k = lay.x + 3 * k;
                let mut anchors: Vec<[f64; 3]> = Vec::new();
                if initial_is_grounded && k < tube_steps {
                    anchors.push(self.initial_position);
                }
                if landing_is_grounded && k >= n - tube_steps {
                    anchors.push(self.landing_point);
                }
                for a in anchors {
                    p.soc(&[
                        Affine { terms: &[], constant: self.terminal_lateral_hard_tube_radius_m },
                        Affine { terms: &[(x_k, 1.0)], constant: -a[0] },
                        Affine { terms: &[(x_k + 1, 1.0)], constant: -a[1] },
                    ]);
                }
            }
        }

        // ---------- Glide-slope cones (interior nodes only; the endpoints are pinned) ----------
        if self.use_bottom_glide_slope || self.use_top_glide_slope {
            let tan_gamma = self.glide_slope.clamp(0.0, MAX_GLIDE_SLOPE_RAD).tan();
            let initial_is_bottom = self.initial_position[2] <= self.landing_point[2];
            let (bottom, mut top) = if initial_is_bottom {
                (self.initial_position, self.landing_point)
            } else {
                (self.landing_point, self.initial_position)
            };
            let top_is_initial = !initial_is_bottom;
            let mut use_top = self.use_top_glide_slope;
            if use_top && top_is_initial {
                match self.climb_margin() {
                    Some(h) => top[2] += h,
                    None => {
                        tracing::debug!("top glide slope skipped: vehicle cannot stop its climb");
                        use_top = false;
                    }
                }
            }
            for k in 1..n {
                let x_k = lay.x + 3 * k;
                if self.use_bottom_glide_slope {
                    // z_k - z_b >= tan(gamma) ||xy_k - xy_b||
                    p.soc(&[
                        Affine { terms: &[(x_k + 2, 1.0)], constant: -bottom[2] },
                        Affine { terms: &[(x_k, tan_gamma)], constant: -tan_gamma * bottom[0] },
                        Affine { terms: &[(x_k + 1, tan_gamma)], constant: -tan_gamma * bottom[1] },
                    ]);
                }
                if use_top {
                    // z_t - z_k >= tan(gamma) ||xy_k - xy_t||
                    p.soc(&[
                        Affine { terms: &[(x_k + 2, -1.0)], constant: top[2] },
                        Affine { terms: &[(x_k, tan_gamma)], constant: -tan_gamma * top[0] },
                        Affine { terms: &[(x_k + 1, tan_gamma)], constant: -tan_gamma * top[1] },
                    ]);
                }
            }
        }

        let a_mat = Self::csc_from_triplets(p.row, lay.n_vars, &p.rows, &p.cols, &p.vals);

        // ---------- Objective: minimise fuel, sum sigma_k dt ----------
        let mut c = vec![0.0; lay.n_vars];
        for k in 0..n {
            c[lay.sigma + k] = dt;
        }
        let p_mat = CscMatrix::zeros((lay.n_vars, lay.n_vars));

        let mut settings = DefaultSettings::default();
        settings.verbose = false;
        settings.time_limit = time_limit_s;

        let mut solver = DefaultSolver::new(&p_mat, &c, &a_mat, &p.b, &p.cones, settings);
        solver.solve();
        let status = solver.solution.status;
        let metrics = SolveMetrics::from_single_attempt(
            status,
            solver.solution.iterations,
            solver.solution.solve_time,
            attempt_wall_start.elapsed().as_secs_f64(),
        );

        if status == SolverStatus::Solved || status == SolverStatus::AlmostSolved {
            SolveAttemptResult {
                trajectory: Some(self.extract_result(&solver.solution)),
                metrics,
            }
        } else {
            tracing::debug!(n, dt, ?status, "lossless attempt failed");
            SolveAttemptResult {
                trajectory: None,
                metrics,
            }
        }
    }

    /// Height the vehicle must still gain before it can stop a climb, with a safety factor.
    /// `Some(0)` when not climbing, `None` when minimum thrust alone outweighs gravity.
    fn climb_margin(&self) -> Option<f64> {
        let vz = self.initial_velocity[2];
        if vz <= 0.0 {
            return Some(0.0);
        }
        // Thrust cannot point downward, so the largest downward acceleration is
        // g - rho1 cos(theta) / m0.
        let decel = G0 - self.lower_thrust_bound * self.tvc_range_rad.cos().max(0.0) / self.m0();
        if decel <= 1.0e-3 {
            return None;
        }
        Some(1.5 * vz * vz / (2.0 * decel) + 0.5)
    }

    pub fn csc_from_triplets(
        nrows: usize,
        ncols: usize,
        rows: &[usize],
        cols: &[usize],
        vals: &[f64],
    ) -> CscMatrix<f64> {
        let mut triplets: Vec<(usize, usize, f64)> = rows
            .iter()
            .zip(cols)
            .zip(vals)
            .map(|((r, c), v)| (*r, *c, *v))
            .collect();
        triplets.sort_by_key(|&(r, c, _)| (c, r));

        let mut colptr = vec![0; ncols + 1];
        let mut rowval = Vec::with_capacity(vals.len());
        let mut nzval = Vec::with_capacity(vals.len());

        let mut current_col = 0;
        let mut count = 0;

        for &(r, c, v) in &triplets {
            while current_col < c {
                colptr[current_col + 1] = count;
                current_col += 1;
            }
            rowval.push(r);
            nzval.push(v);
            count += 1;
        }
        while current_col < ncols {
            colptr[current_col + 1] = count;
            current_col += 1;
        }

        CscMatrix::new(nrows, ncols, colptr, rowval, nzval)
    }

    fn extract_result(&self, result: &DefaultSolution<f64>) -> TrajectoryResult {
        let x = &result.x;
        let n = self.N as usize;
        let lay = Layout::new(n);

        let positions = (0..=n)
            .map(|k| {
                let s = lay.x + 3 * k;
                [x[s], x[s + 1], x[s + 2]]
            })
            .collect();
        let velocities = (0..=n)
            .map(|k| {
                let s = lay.v + 3 * k;
                [x[s], x[s + 1], x[s + 2]]
            })
            .collect();
        let masses = (0..=n).map(|k| x[lay.w + k].exp()).collect();
        let thrusts = (0..n)
            .map(|k| {
                let s = lay.u + 3 * k;
                [x[s], x[s + 1], x[s + 2]]
            })
            .collect();
        let sigmas = (0..n).map(|k| x[lay.sigma + k]).collect();

        TrajectoryResult {
            positions,
            velocities,
            masses,
            thrusts,
            sigmas,
            time_of_flight_s: n as f64 * self.delta_t,
        }
    }

    fn remaining_time(&self) -> f64 {
        self.timeout - self.start_time.elapsed().as_secs_f64()
    }

    /// Coarse line search for the shortest feasible time of flight, then a fine refinement.
    pub fn solve(&mut self) -> SolveRunResult {
        let solve_wall_start = Instant::now();
        self.start_time = Instant::now();

        let mut out = SolveRunResult {
            trajectory: None,
            coarse_metrics: SolveMetrics::default(),
            fine_metrics: SolveMetrics::default(),
            total_metrics: SolveMetrics::default(),
            coarse_time_of_flight_s: None,
            fine_time_of_flight_s: None,
            status: SolveStatus::Infeasible,
            coarse_trajectory: None,
        };
        let finish = |mut out: SolveRunResult, status: SolveStatus| {
            let mut total = out.coarse_metrics;
            total.accumulate(&out.fine_metrics);
            total.wall_time_s = solve_wall_start.elapsed().as_secs_f64();
            out.total_metrics = total;
            out.status = status;
            out
        };

        if let Err(e) = self.validate() {
            tracing::warn!("invalid lossless solver input: {e}");
            return finish(out, SolveStatus::InvalidInput);
        }
        let steps_ok = |dt: f64| dt > 0.0 && dt.is_finite();
        if !steps_ok(self.coarse_delta_t) || !steps_ok(self.fine_delta_t) {
            tracing::warn!("coarse_delta_t and fine_delta_t must be positive");
            return finish(out, SolveStatus::InvalidInput);
        }

        // Time-of-flight bracket. The lower bound may be zero (vehicle at rest); at least one step
        // is always used.
        let vel_norm = self.initial_velocity.iter().map(|v| v * v).sum::<f64>().sqrt();
        let t_min = self.dry_mass * vel_norm / self.upper_thrust_bound;
        let t_fuel = if self.alpha > 0.0 && self.lower_thrust_bound > 0.0 {
            self.fuel_mass / (self.alpha * self.lower_thrust_bound)
        } else {
            f64::INFINITY
        };
        let t_max = t_fuel.min(self.max_time_of_flight_s.max(0.0));

        // ---------- Coarse pass ----------
        let coarse_dt = self.coarse_delta_t;
        self.delta_t = coarse_dt;
        let coarse_n_min = ((t_min / coarse_dt).ceil() as i64).max(1);
        let coarse_n_max = (t_max / coarse_dt).floor() as i64;
        let coarse_n_step = ((self.coarse_line_search_delta_t / coarse_dt).round() as i64).max(1);

        let mut timed_out = false;
        let mut k = coarse_n_min;
        while k <= coarse_n_max {
            let remaining = self.remaining_time();
            if remaining <= 0.0 {
                timed_out = true;
                break;
            }
            self.N = k;
            let attempt = self.solve_attempt(remaining);
            out.coarse_metrics.accumulate(&attempt.metrics);
            if attempt.metrics.last_status == SolverStatus::MaxTime {
                timed_out = true;
                break;
            }
            if let Some(sol) = attempt.trajectory {
                tracing::debug!(n = k, tof = sol.time_of_flight_s, "coarse pass converged");
                out.coarse_time_of_flight_s = Some(sol.time_of_flight_s);
                out.coarse_trajectory = Some(sol);
                break;
            }
            k += coarse_n_step;
        }

        let Some(coarse_tof) = out.coarse_time_of_flight_s else {
            let status = if timed_out { SolveStatus::TimedOut } else { SolveStatus::Infeasible };
            tracing::debug!(?status, "no coarse solution");
            return finish(out, status);
        };
        let coarse_n = self.N;

        // ---------- Fine pass: try a few step counts from the coarse time of flight upward ----------
        let fine_dt = self.fine_delta_t;
        self.delta_t = fine_dt;
        let fine_start = ((coarse_tof / fine_dt).ceil() as i64).max(1);
        let fine_n_max = ((t_max / fine_dt).floor() as i64).max(fine_start);
        let fine_n_step = ((self.fine_line_search_delta_t / fine_dt).round() as i64).max(1);

        let mut k = fine_start;
        for _ in 0..self.fine_search_attempts.max(1) {
            if k > fine_n_max {
                break;
            }
            let remaining = self.remaining_time();
            if remaining <= 0.0 {
                break;
            }
            self.N = k;
            let attempt = self.solve_attempt(remaining);
            out.fine_metrics.accumulate(&attempt.metrics);
            if let Some(sol) = attempt.trajectory {
                tracing::debug!(n = k, tof = sol.time_of_flight_s, "fine pass converged");
                out.fine_time_of_flight_s = Some(sol.time_of_flight_s);
                out.trajectory = Some(sol);
                return finish(out, SolveStatus::Converged);
            }
            k += fine_n_step;
        }

        // Leave the solver state consistent with the coarse solution that is being reported.
        self.N = coarse_n;
        self.delta_t = coarse_dt;
        tracing::debug!("fine pass failed after the coarse pass converged");
        finish(out, SolveStatus::FineFailed)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TOL: f64 = 1.0e-4;

    fn norm(a: &[f64; 3]) -> f64 {
        (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
    }

    fn nominal() -> LosslessSolver {
        LosslessSolver {
            landing_point: [0.0, 0.0, 0.0],
            initial_position: [10.0, 20.0, 50.0],
            initial_velocity: [0.0, 0.0, -2.0],
            max_velocity: 15.0,
            dry_mass: 50.0,
            fuel_mass: 30.0,
            alpha: 1.0 / (vehicle::G0 * 180.0),
            lower_thrust_bound: 400.0,
            upper_thrust_bound: 1000.0,
            tvc_range_rad: 15_f64.to_radians(),
            coarse_line_search_delta_t: 0.5,
            fine_line_search_delta_t: 0.2,
            coarse_delta_t: 0.5,
            fine_delta_t: 0.2,
            timeout: 30.0,
            ..Default::default()
        }
    }

    /// Checks every constraint of the formulation on a returned trajectory.
    fn check_trajectory(s: &LosslessSolver, t: &TrajectoryResult) {
        let n = t.thrusts.len();
        assert!(n >= 1);
        assert_eq!(t.positions.len(), n + 1);
        assert_eq!(t.velocities.len(), n + 1);
        assert_eq!(t.masses.len(), n + 1);
        assert_eq!(t.sigmas.len(), n);
        let dt = t.time_of_flight_s / n as f64;

        for i in 0..3 {
            assert!((t.positions[0][i] - s.initial_position[i]).abs() < TOL);
            assert!((t.velocities[0][i] - s.initial_velocity[i]).abs() < TOL);
            assert!((t.positions[n][i] - s.landing_point[i]).abs() < 1.0e-3, "final position");
            assert!(t.velocities[n][i].abs() < 1.0e-3, "final velocity");
        }
        assert!((t.masses[0] - s.dry_mass - s.fuel_mass).abs() < 1.0e-6);
        assert!(*t.masses.last().unwrap() >= s.dry_mass - 1.0e-3);

        let cos_theta = s.tvc_range_rad.cos();
        for k in 0..n {
            assert!(t.masses[k + 1] <= t.masses[k] + 1.0e-9, "mass increased at step {k}");
            let u = t.thrusts[k];
            let sigma = t.sigmas[k];
            let m = t.masses[k];
            assert!(norm(&u) <= sigma + TOL, "relaxation violated at {k}");
            assert!(sigma * m <= s.upper_thrust_bound * (1.0 + 1.0e-4), "upper thrust at {k}");
            assert!(sigma * m >= s.lower_thrust_bound * (1.0 - 1.0e-4), "lower thrust at {k}");
            assert!(u[2] >= cos_theta * sigma - TOL, "pointing at {k}");

            // Exact ZOH propagation reproduces the next state.
            for i in 0..3 {
                let a = u[i] + GRAVITY[i];
                let v_next = t.velocities[k][i] + dt * a;
                let x_next = t.positions[k][i] + dt * t.velocities[k][i] + 0.5 * dt * dt * a;
                assert!((t.velocities[k + 1][i] - v_next).abs() < 1.0e-4);
                assert!((t.positions[k + 1][i] - x_next).abs() < 1.0e-4);
            }
        }
        for k in 1..=n {
            assert!(norm(&t.velocities[k]) <= s.max_velocity + TOL);
        }
    }

    #[test]
    fn nominal_landing_converges_and_satisfies_constraints() {
        let mut s = nominal();
        let run = s.solve();
        assert_eq!(run.status, SolveStatus::Converged);
        let t = run.trajectory.expect("trajectory");
        assert!(run.coarse_trajectory.is_some());
        assert_eq!(s.N as usize, t.thrusts.len());
        assert!((s.delta_t - s.fine_delta_t).abs() < 1e-12);
        check_trajectory(&s, &t);
    }

    #[test]
    fn glide_slope_is_respected() {
        let mut s = LosslessSolver {
            use_bottom_glide_slope: true,
            glide_slope: 30_f64.to_radians(),
            initial_position: [10.0, 0.0, 60.0],
            ..nominal()
        };
        let run = s.solve();
        assert_eq!(run.status, SolveStatus::Converged);
        let t = run.trajectory.unwrap();
        check_trajectory(&s, &t);
        let tan_g = s.glide_slope.tan();
        for p in &t.positions[1..t.positions.len() - 1] {
            let lateral = (p[0] * p[0] + p[1] * p[1]).sqrt();
            assert!(p[2] >= tan_g * lateral - 1.0e-3, "glide slope violated at {p:?}");
        }
    }

    #[test]
    fn replan_with_upward_velocity_and_both_cones_is_feasible() {
        let mut s = LosslessSolver {
            use_bottom_glide_slope: true,
            use_top_glide_slope: true,
            glide_slope: 5_f64.to_radians(),
            initial_position: [2.0, 0.0, 30.0],
            initial_velocity: [0.0, 0.0, 3.0],
            ..nominal()
        };
        let run = s.solve();
        assert_eq!(run.status, SolveStatus::Converged);
        check_trajectory(&s, &run.trajectory.unwrap());
    }

    #[test]
    fn zero_initial_velocity_does_not_use_zero_steps() {
        // t_min is zero here; the search must start at N = 1, not N = 0.
        let mut s = LosslessSolver {
            initial_velocity: [0.0, 0.0, 0.0],
            ..nominal()
        };
        let run = s.solve();
        assert_eq!(run.status, SolveStatus::Converged);
        check_trajectory(&s, &run.trajectory.unwrap());
    }

    #[test]
    fn zero_steps_attempt_fails_cleanly() {
        let mut s = nominal();
        s.N = 0;
        s.delta_t = 0.5;
        let attempt = s.solve_at_current_time();
        assert!(attempt.trajectory.is_none());
        s.N = 10;
        s.delta_t = 0.0;
        assert!(s.solve_at_current_time().trajectory.is_none());
    }

    #[test]
    fn infeasible_problem_reports_infeasible() {
        // Not enough fuel to stop a fast descent from this height.
        let mut s = LosslessSolver {
            fuel_mass: 0.5,
            initial_velocity: [0.0, 0.0, -10.0],
            ..nominal()
        };
        let run = s.solve();
        assert!(run.trajectory.is_none());
        assert!(
            matches!(run.status, SolveStatus::Infeasible | SolveStatus::TimedOut),
            "status {:?}",
            run.status
        );
    }

    #[test]
    fn invalid_input_is_reported() {
        let mut s = LosslessSolver { dry_mass: 0.0, ..nominal() };
        assert_eq!(s.solve().status, SolveStatus::InvalidInput);
        let mut s = LosslessSolver { fine_delta_t: 0.0, ..nominal() };
        assert_eq!(s.solve().status, SolveStatus::InvalidInput);
    }

    #[test]
    fn zero_minimum_thrust_terminates() {
        let mut s = LosslessSolver {
            lower_thrust_bound: 0.0,
            ..nominal()
        };
        let run = s.solve();
        assert_eq!(run.status, SolveStatus::Converged);
        check_trajectory(&s, &run.trajectory.unwrap());
    }

    #[test]
    fn horizon_past_burnout_stays_finite() {
        // alpha * rho2 * T exceeds the initial mass, so the unclamped log term would be NaN.
        let mut s = nominal();
        s.N = 40;
        s.delta_t = 5.0;
        let attempt = s.solve_at_current_time();
        if let Some(t) = attempt.trajectory {
            assert!(t.masses.iter().all(|m| m.is_finite()));
        }
        assert_ne!(attempt.metrics.last_status, SolverStatus::NumericalError);
    }

    #[test]
    fn full_scale_vehicle_lands() {
        let v = vehicle::VehicleParams::full_scale();
        let mut s = LosslessSolver {
            initial_position: [5.0, -5.0, 40.0],
            initial_velocity: [0.0, 0.0, -3.0],
            max_velocity: 15.0,
            coarse_line_search_delta_t: 0.5,
            fine_line_search_delta_t: 0.2,
            coarse_delta_t: 0.5,
            fine_delta_t: 0.2,
            timeout: 30.0,
            ..LosslessSolver::from_vehicle(&v)
        };
        assert!((s.dry_mass - v.mass.dry_kg).abs() < 1e-12);
        let run = s.solve();
        assert_eq!(run.status, SolveStatus::Converged);
        check_trajectory(&s, &run.trajectory.unwrap());
    }

    #[test]
    fn timeout_is_respected() {
        let mut s = LosslessSolver {
            timeout: 0.0,
            ..nominal()
        };
        let run = s.solve();
        assert_eq!(run.status, SolveStatus::TimedOut);
        assert!(run.trajectory.is_none());
    }
}
