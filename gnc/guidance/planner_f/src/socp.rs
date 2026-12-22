//! The convex program of planner F (`fcg.FCG.solve`), assembled row by row for Clarabel.
//!
//! Decision variables: the spline coefficients c (n x 3) of the centre of percussion and, per cubic
//! control tuple i (4 S of them), the auxiliaries e1, q, g2, sf, sig, kz (and |kz| <= tk); sampled
//! altitude slacks sl and glide-slope norms. The rows are those of `fcg.py`, in the same order:
//!
//! ```text
//! tilt          ||U_xy|| <= tan(tilt_max) p,  p >= Lb
//! rate term     ||U1 - rho U|| <= e1,  ||(2 e1, q - p)|| <= q + p
//! torque term   ||U2 - 2 rho U1 - kap U - kz e3|| + sin(tilt_max) |kz| <= g2,  G = g2 + q
//! gimbal        eps G <= tan(gimbal_plan) (2 phi p - phi^2)
//! max throttle  ||U|| <= sf,  ||(sf + eps q / Lb, eps G / Lb)|| <= sig
//! mass bounds   z_lo in [zmin, zmax], z_lo[-1] >= ln m_dry, p >= T_min chord(z_lo), sig <= T_max tang(z_up)
//! boundary      initial position, velocity, attitude, rate and gimbal; landing at rest, upright,
//!               not rotating, gimbal centred; optional arrive-in-hover
//! state         sampled CG altitude and glide slope, softened by sl >= 0 (weight 100)
//! objective     (h/4) sum sig + 100 sum sl + reg (h/4) sum g2
//! ```
//!
//! The centred-gimbal touchdown rows and the hard landing position are always imposed (the
//! Python `centre_gimbal_at_td=True`, `soft_terminal=False` defaults that Theorem F needs).

use std::sync::Arc;
use std::time::Instant;

use clarabel::algebra::CscMatrix;
use clarabel::solver::{DefaultSettings, DefaultSolver, IPSolver, SolverStatus, SupportedConeT};
use nalgebra::{Matrix3, Vector3};

use crate::config::{PlanningLimits, VehicleModel, G0};
use crate::flat::{linspace, FlatTrajectory};
use crate::spline::SplineBasis;

/// Weight of the soft state-constraint slacks.
pub const W_STATE: f64 = 100.0;

/// State a plan starts from.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InitialState {
    pub r: Vector3<f64>,
    pub v: Vector3<f64>,
    pub m: f64,
    /// Body-to-world rotation.
    pub rot: Matrix3<f64>,
    /// Body rate, rad/s (roll component ignored).
    pub w: Vector3<f64>,
}

/// Per-span tightness references (`fcg.FlatRef`). Any values give a sound program.
#[derive(Debug, Clone, PartialEq)]
pub struct FlatRef {
    pub rho: Vec<f64>,
    pub kap: Vec<f64>,
    pub phi: Vec<f64>,
    pub lb: Vec<f64>,
}

/// Result of one SOCP.
#[derive(Debug, Clone)]
pub struct SolveOutcome {
    /// Spline coefficients when the solver reported `Solved` (nothing else is accepted).
    pub coeffs: Option<Vec<Vector3<f64>>>,
    pub status: SolverStatus,
    /// Clarabel's own solve time and the wall time including assembly, s.
    pub solve_time: f64,
    pub wall_time: f64,
    pub iterations: u32,
    /// Upper bound on the plan's fuel from the program, kg.
    pub fuel_bound: f64,
    /// Largest state-constraint slack (0 when the sampled altitude/glide slope hold).
    pub slack: f64,
    pub objective: f64,
}

/// Affine scalar expression sum(coef * x[col]) + constant.
#[derive(Debug, Clone, Default)]
struct Lin {
    t: Vec<(usize, f64)>,
    c: f64,
}

impl Lin {
    fn var(col: usize) -> Self {
        Self {
            t: vec![(col, 1.0)],
            c: 0.0,
        }
    }
    fn constant(c: f64) -> Self {
        Self { t: Vec::new(), c }
    }
    fn scale(mut self, s: f64) -> Self {
        for x in &mut self.t {
            x.1 *= s;
        }
        self.c *= s;
        self
    }
    fn add(mut self, o: &Lin, s: f64) -> Self {
        self.t.extend(o.t.iter().map(|&(i, v)| (i, v * s)));
        self.c += s * o.c;
        self
    }
    fn plus(mut self, c: f64) -> Self {
        self.c += c;
        self
    }
}

type Lin3 = [Lin; 3];

fn dot(b: &Vector3<f64>, x: &Lin3) -> Lin {
    Lin::default()
        .add(&x[0], b[0])
        .add(&x[1], b[1])
        .add(&x[2], b[2])
}

/// Clarabel `A x + s = b, s in K` accumulator.
struct Builder {
    rows: Vec<usize>,
    cols: Vec<usize>,
    vals: Vec<f64>,
    b: Vec<f64>,
    cones: Vec<SupportedConeT<f64>>,
    row: usize,
}

impl Builder {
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
    fn push(&mut self, e: &Lin) {
        for &(col, v) in &e.t {
            if v != 0.0 {
                self.rows.push(self.row);
                self.cols.push(col);
                self.vals.push(-v);
            }
        }
        self.b.push(e.c);
        self.row += 1;
    }
    /// e == 0
    fn eq(&mut self, e: &Lin) {
        self.push(e);
        match self.cones.last_mut() {
            Some(SupportedConeT::ZeroConeT(k)) => *k += 1,
            _ => self.cones.push(SupportedConeT::ZeroConeT(1)),
        }
    }
    /// e >= 0
    fn nonneg(&mut self, e: &Lin) {
        self.push(e);
        match self.cones.last_mut() {
            Some(SupportedConeT::NonnegativeConeT(k)) => *k += 1,
            _ => self.cones.push(SupportedConeT::NonnegativeConeT(1)),
        }
    }
    /// es[0] >= ||es[1..]||
    fn soc(&mut self, es: &[Lin]) {
        for e in es {
            self.push(e);
        }
        self.cones.push(SupportedConeT::SecondOrderConeT(es.len()));
    }
    fn matrix(&self, ncols: usize) -> CscMatrix<f64> {
        let mut trip: Vec<(usize, usize, f64)> = self
            .rows
            .iter()
            .zip(&self.cols)
            .zip(&self.vals)
            .map(|((&r, &c), &v)| (c, r, v))
            .collect();
        trip.sort_by_key(|&(c, r, _)| (c, r));
        let mut colptr = vec![0usize; ncols + 1];
        let mut rowval = Vec::with_capacity(trip.len());
        let mut nzval = Vec::with_capacity(trip.len());
        // merge duplicates (same row and column)
        let mut last: Option<(usize, usize)> = None;
        for &(c, r, v) in &trip {
            if last == Some((c, r)) {
                *nzval.last_mut().expect("duplicate follows an entry") += v;
                continue;
            }
            rowval.push(r);
            nzval.push(v);
            colptr[c + 1] += 1;
            last = Some((c, r));
        }
        for c in 0..ncols {
            colptr[c + 1] += colptr[c];
        }
        CscMatrix::new(self.row, ncols, colptr, rowval, nzval)
    }
}

/// Planner F's convex program for one span count, one set of planning limits and one terminal
/// condition. Build once, call [`Fcg::solve`] per replan.
#[derive(Debug, Clone)]
pub struct Fcg {
    pub basis: Arc<SplineBasis>,
    pub vehicle: VehicleModel,
    pub limits: PlanningLimits,
    pub samples_per_span: usize,
    pub reg: f64,
    pub phi0: f64,
    pub slew: bool,
    /// Arrive in hover: zero vertical acceleration at touchdown.
    pub hover_td: bool,
}

impl Fcg {
    pub fn default_ref(&self, m0: f64) -> FlatRef {
        let s = self.basis.s;
        FlatRef {
            rho: vec![0.0; s],
            kap: vec![0.0; s],
            phi: vec![self.phi0; s],
            lb: vec![self.limits.t_min_plan / m0; s],
        }
    }

    /// One SOCP from `init` to `target` (CG position at touchdown) in `tf` seconds.
    /// `t_lat0` is the current lateral (gimbal) thrust in the body frame, N. Never panics on a
    /// bad problem: an infeasible or failed solve has `coeffs = None`.
    pub fn solve(
        &self,
        init: &InitialState,
        target: &Vector3<f64>,
        tf: f64,
        t_lat0: [f64; 2],
        eps: f64,
        time_limit_s: Option<f64>,
    ) -> SolveOutcome {
        let wall0 = Instant::now();
        let fail = |status: SolverStatus| SolveOutcome {
            coeffs: None,
            status,
            solve_time: 0.0,
            wall_time: wall0.elapsed().as_secs_f64(),
            iterations: 0,
            fuel_bound: f64::INFINITY,
            slack: f64::INFINITY,
            objective: f64::INFINITY,
        };
        if !(tf > 0.0 && tf.is_finite() && init.m > 0.0 && eps > 0.0) {
            return fail(SolverStatus::Unsolved);
        }
        let veh = &self.vehicle;
        let lim = &self.limits;
        let bs = &*self.basis;
        let (s, n) = (bs.s, bs.n);
        let ns = 4 * s;
        let refs = self.default_ref(init.m);
        let h = tf / s as f64;
        let alpha = veh.alpha();
        let m0 = init.m;
        let rep = |v: &Vec<f64>, i: usize| v[i / 4];

        // ---- variable layout
        let cidx = |j: usize, k: usize| 3 * j + k;
        let mut nv = 3 * n;
        let mut block = |len: usize| {
            let o = nv;
            nv += len;
            o
        };
        let (e1, q, g2, sf, sig, kz, tk) = (
            block(ns),
            block(ns),
            block(ns),
            block(ns),
            block(ns),
            block(ns),
            block(ns),
        );
        let nsamp = s * self.samples_per_span;
        let sl = block(nsamp);
        let (gn1, gn2) = if lim.glide_slope.is_some() {
            (block(nsamp), block(nsamp))
        } else {
            (0, 0)
        };

        // rows of the spline (normalised-time matrix row times 1/tf^d) applied to each axis
        let row_axes = |row: &[f64], scale: f64| -> Lin3 {
            let mk = |k: usize| Lin {
                t: row
                    .iter()
                    .enumerate()
                    .filter(|(_, v)| **v != 0.0)
                    .map(|(j, v)| (cidx(j, k), v * scale))
                    .collect(),
                c: 0.0,
            };
            [mk(0), mk(1), mk(2)]
        };
        let ctrl_rows = |d: usize, i: usize| -> Lin3 {
            let m = bs.ctrl(d);
            let row: Vec<f64> = (0..n).map(|j| m[(i, j)]).collect();
            row_axes(&row, tf.powi(-(d as i32)))
        };
        let design = |x: f64, d: usize| -> Lin3 {
            let r = bs.design_row(x, d);
            row_axes(r.as_slice(), tf.powi(-(d as i32)))
        };

        let mut bld = Builder::new();
        let tan_tilt = lim.tilt_max.tan();
        let s_tilt = lim.tilt_max.sin();
        let tg = lim.gimbal_plan.tan();

        let mut u_all = Vec::with_capacity(ns);
        let mut u1_all = Vec::with_capacity(ns);
        for i in 0..ns {
            let mut u = ctrl_rows(2, i);
            u[2] = std::mem::take(&mut u[2]).plus(G0);
            u1_all.push(ctrl_rows(3, i));
            u_all.push(u);
        }
        for i in 0..ns {
            let (u, u1) = (&u_all[i], &u1_all[i]);
            let u2 = ctrl_rows(4, i);
            let p = &u[2];
            let (rho, kap, phi, lb) = (
                rep(&refs.rho, i),
                rep(&refs.kap, i),
                rep(&refs.phi, i),
                rep(&refs.lb, i),
            );
            // tilt and p >= Lb
            bld.soc(&[p.clone().scale(tan_tilt), u[0].clone(), u[1].clone()]);
            bld.nonneg(&p.clone().plus(-lb));
            // rate term
            bld.soc(&[
                Lin::var(e1 + i),
                u1[0].clone().add(&u[0], -rho),
                u1[1].clone().add(&u[1], -rho),
                u1[2].clone().add(&u[2], -rho),
            ]);
            bld.soc(&[
                Lin::var(q + i).add(p, 1.0),
                Lin::var(e1 + i).scale(2.0),
                Lin::var(q + i).add(p, -1.0),
            ]);
            // torque term: ||W - kz e3|| <= g2 - s_tilt tk, tk >= |kz|
            let w: Vec<Lin> = (0..3)
                .map(|k| u2[k].clone().add(&u1[k], -2.0 * rho).add(&u[k], -kap))
                .collect();
            bld.nonneg(&Lin::var(tk + i).add(&Lin::var(kz + i), -1.0));
            bld.nonneg(&Lin::var(tk + i).add(&Lin::var(kz + i), 1.0));
            bld.soc(&[
                Lin::var(g2 + i).add(&Lin::var(tk + i), -s_tilt),
                w[0].clone(),
                w[1].clone(),
                w[2].clone().add(&Lin::var(kz + i), -1.0),
            ]);
            let gg = Lin::var(g2 + i).add(&Lin::var(q + i), 1.0);
            // gimbal: tg (2 phi p - phi^2) - eps G >= 0
            bld.nonneg(
                &p.clone()
                    .scale(2.0 * phi * tg)
                    .plus(-tg * phi * phi)
                    .add(&gg, -eps),
            );
            // thrust / mass bound
            bld.soc(&[Lin::var(sf + i), u[0].clone(), u[1].clone(), u[2].clone()]);
            bld.soc(&[
                Lin::var(sig + i),
                Lin::var(sf + i).add(&Lin::var(q + i), eps / lb),
                gg.clone().scale(eps / lb),
            ]);
            if self.slew {
                let u3 = ctrl_rows(5, i);
                let rhs = p
                    .clone()
                    .scale(2.0 * phi * lim.gimbal_rate_plan)
                    .plus(-lim.gimbal_rate_plan * phi * phi);
                bld.soc(&[
                    rhs,
                    u3[0].clone().scale(eps),
                    u3[1].clone().scale(eps),
                    u3[2].clone().scale(eps),
                ]);
                bld.soc(&[
                    Lin::constant(lim.thrust_rate_plan / m0),
                    u1[0].clone(),
                    u1[1].clone(),
                    u1[2].clone(),
                ]);
            }
        }

        // ---- mass bounds: z_lo <= ln m <= z_up
        let z0 = m0.ln();
        let ts = linspace(0.0, tf, s + 1);
        let xs_knots = linspace(0.0, 1.0, s + 1);
        let vz: Vec<Lin> = xs_knots.iter().map(|&x| design(x, 1)[2].clone()).collect();
        let mut zmin = vec![0.0; s];
        let mut zmax = vec![0.0; s];
        let mut z_lo = Vec::with_capacity(s);
        let mut z_up = Vec::with_capacity(s);
        let mut csum = Lin::default();
        for k in 0..s {
            z_up.push(
                vz[k]
                    .clone()
                    .add(&vz[0], -1.0)
                    .plus(G0 * ts[k])
                    .scale(-alpha)
                    .plus(z0),
            );
            for i in 4 * k..4 * k + 4 {
                csum.t.push((sig + i, h / 4.0));
            }
            z_lo.push(csum.clone().scale(-alpha).plus(z0));
            zmin[k] = (m0 - alpha * lim.t_max_plan * 1.02 * ts[k + 1])
                .max(0.5 * veh.m_dry)
                .ln();
            zmax[k] = (m0 - alpha * lim.t_min_plan * 0.98 * ts[k + 1]).ln();
        }
        if zmax.iter().chain(zmin.iter()).any(|z| !z.is_finite())
            || zmax.iter().zip(&zmin).any(|(a, b)| a <= b)
        {
            return fail(SolverStatus::PrimalInfeasible);
        }
        for k in 0..s {
            bld.nonneg(&z_lo[k].clone().plus(-zmin[k]));
            bld.nonneg(&z_lo[k].clone().scale(-1.0).plus(zmax[k]));
        }
        bld.nonneg(&z_lo[s - 1].clone().plus(-veh.m_dry.ln()));
        for i in 0..ns {
            let k = i / 4;
            let slope = ((-zmax[k]).exp() - (-zmin[k]).exp()) / (zmax[k] - zmin[k]);
            let chord = z_lo[k]
                .clone()
                .plus(-zmin[k])
                .scale(slope)
                .plus((-zmin[k]).exp());
            bld.nonneg(&u_all[i][2].clone().add(&chord, -lim.t_min_plan));
        }
        for i in 0..ns {
            let k = i / 4;
            let mh = m0 - alpha * m0 * G0 * ts[k];
            if mh <= 0.0 {
                return fail(SolverStatus::PrimalInfeasible);
            }
            let zhat = mh.ln();
            let tang = z_up[k]
                .clone()
                .plus(-zhat)
                .scale(-1.0)
                .plus(1.0)
                .scale((-zhat).exp());
            bld.nonneg(&tang.scale(lim.t_max_plan).add(&Lin::var(sig + i), -1.0));
        }

        // ---- boundary conditions
        let b0: Vector3<f64> = init.rot.column(2).into();
        let bd0 = init.rot * Vector3::new(init.w[1], -init.w[0], 0.0);
        let beta0 = -(init.rot * Vector3::new(t_lat0[0], t_lat0[1], 0.0)) / (m0 * eps);
        let y0 = design(0.0, 0);
        let yd0 = design(0.0, 1);
        let mut u0 = design(0.0, 2);
        u0[2] = std::mem::take(&mut u0[2]).plus(G0);
        let u1_0 = design(0.0, 3);
        let u2_0 = design(0.0, 4);
        let y1 = design(1.0, 0);
        let yd1 = design(1.0, 1);
        let u_t = design(1.0, 2); // without g: the hover row is (y'')_z = 0
        let u1_t = design(1.0, 3);
        let u2_t = design(1.0, 4);
        let f0 = dot(&b0, &u0);
        let fd0 = dot(&b0, &u1_0);
        let fdd0 = dot(&b0, &u2_0);
        for k in 0..3 {
            bld.eq(&y0[k].clone().plus(-(init.r[k] + eps * b0[k])));
        }
        for k in 0..3 {
            bld.eq(&yd0[k].clone().plus(-(init.v[k] + eps * bd0[k])));
        }
        for k in 0..3 {
            bld.eq(&u0[k].clone().add(&f0, -b0[k]));
        }
        for k in 0..3 {
            bld.eq(&u1_0[k].clone().add(&fd0, -b0[k]).add(&f0, -bd0[k]));
        }
        for k in 0..3 {
            bld.eq(&u2_0[k]
                .clone()
                .add(&fdd0, -b0[k])
                .add(&f0, -beta0[k])
                .add(&fd0, -2.0 * bd0[k]));
        }
        for k in 0..3 {
            let tgt = target[k] + if k == 2 { eps } else { 0.0 };
            bld.eq(&y1[k].clone().plus(-tgt));
        }
        for e in yd1.iter() {
            bld.eq(e);
        }
        for e in &u_t[..2] {
            bld.eq(e);
        }
        for e in &u1_t[..2] {
            bld.eq(e);
        }
        for e in &u2_t[..2] {
            bld.eq(e); // gimbal centred at touchdown
        }
        if self.hover_td {
            bld.eq(&u_t[2]);
        }

        // ---- sampled state constraints on the CG (soft)
        for j in 0..nsamp {
            let x = (j + 1) as f64 / nsamp as f64;
            let ys = design(x, 0);
            let rz_lo = ys[2].clone().plus(-eps - target[2]);
            bld.nonneg(&Lin::var(sl + j));
            bld.nonneg(&rz_lo.clone().add(&Lin::var(sl + j), 1.0));
            if let Some(gs) = lim.glide_slope {
                let us = design(x, 2);
                let lb = refs.lb[j / self.samples_per_span];
                bld.soc(&[
                    Lin::var(gn1 + j),
                    ys[0].clone().plus(-target[0]),
                    ys[1].clone().plus(-target[1]),
                ]);
                bld.soc(&[Lin::var(gn2 + j), us[0].clone(), us[1].clone()]);
                let lat = Lin::var(gn1 + j).add(&Lin::var(gn2 + j), eps / lb);
                bld.nonneg(&rz_lo.add(&Lin::var(sl + j), 1.0).add(&lat, -gs.tan()));
            }
        }

        // ---- optional speed limit, sampled
        if let Some(v_max) = lim.max_speed {
            for j in 0..nsamp {
                let [vx, vy, vz] = design((j + 1) as f64 / nsamp as f64, 1);
                bld.soc(&[Lin::constant(0.97 * v_max), vx, vy, vz]);
            }
        }

        // ---- objective
        let mut cost = vec![0.0; nv];
        for i in 0..ns {
            cost[sig + i] = h / 4.0;
            cost[g2 + i] = self.reg * h / 4.0;
        }
        for j in 0..nsamp {
            cost[sl + j] = W_STATE;
        }

        if bld.b.iter().any(|v| !v.is_finite()) || bld.vals.iter().any(|v| !v.is_finite()) {
            return fail(SolverStatus::NumericalError);
        }
        let a = bld.matrix(nv);
        let pm = CscMatrix::zeros((nv, nv));
        let mut settings = DefaultSettings::<f64> {
            verbose: false,
            ..Default::default()
        };
        if let Some(tl) = time_limit_s {
            settings.time_limit = tl.max(1e-3);
        }
        let mut solver = DefaultSolver::new(&pm, &cost, &a, &bld.b, &bld.cones, settings);
        solver.solve();
        let sol = &solver.solution;
        let status = sol.status;
        let mut out = SolveOutcome {
            coeffs: None,
            status,
            solve_time: sol.solve_time,
            wall_time: wall0.elapsed().as_secs_f64(),
            iterations: sol.iterations,
            fuel_bound: f64::INFINITY,
            slack: f64::INFINITY,
            objective: sol.obj_val,
        };
        // Only a fully converged solve is used: `AlmostSolved` (cvxpy's optimal_inaccurate) is refused.
        if status != SolverStatus::Solved || sol.x.iter().any(|v| !v.is_finite()) {
            tracing::debug!(?status, tf, "planner F SOCP not solved");
            return out;
        }
        let x = &sol.x;
        let sum_sig: f64 = (0..ns).map(|i| x[sig + i]).sum();
        out.fuel_bound = m0 * (1.0 - (-alpha * (h / 4.0) * sum_sig).exp());
        out.slack = (0..nsamp)
            .map(|j| x[sl + j])
            .fold(f64::NEG_INFINITY, f64::max);
        out.coeffs = Some(
            (0..n)
                .map(|j| Vector3::new(x[cidx(j, 0)], x[cidx(j, 1)], x[cidx(j, 2)]))
                .collect(),
        );
        out
    }

    /// Solve and wrap the result as a trajectory.
    pub fn plan(
        &self,
        init: &InitialState,
        target: &Vector3<f64>,
        tf: f64,
        t_lat0: [f64; 2],
        eps: f64,
        time_limit_s: Option<f64>,
    ) -> (Option<FlatTrajectory>, SolveOutcome) {
        let out = self.solve(init, target, tf, t_lat0, eps, time_limit_s);
        let traj = out.coeffs.clone().map(|c| {
            FlatTrajectory::new(c, tf, eps, init.m, self.vehicle.alpha(), self.basis.clone())
        });
        (traj, out)
    }
}
