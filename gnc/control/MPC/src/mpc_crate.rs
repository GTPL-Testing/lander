//! Nonlinear model predictive control for the TVC lander (original author: Hansel Zhang).
//!
//! State `x` (13): `[x, y, z, qx, qy, qz, qw, vx, vy, vz, wx, wy, wz]`, world z up, quaternion
//! body-to-world in `[x, y, z, w]` order. Control `u` (3): `[gimbal_theta, gimbal_phi, thrust]`.
//!
//! Internally the prediction model carries the vehicle mass as a 14th state so that the
//! sensitivities include mass depletion (`mdot = T / (Isp g0)`). Callers never see it.
//!
//! Cost (both in the QP model and in the nonlinear merit used by the line search):
//!
//! ```text
//! J(U) = sum_{k=1}^{N-1} e_k' Q e_k + e_N' QN e_N + sum_{k=0}^{N-1} (u_k - u_ref,k)' R (u_k - u_ref,k)
//! ```
//!
//! where `e_k` is the state error with a sign-invariant quaternion part and `u_ref,k` is hover
//! (zero gimbal, thrust `m_k g`) along the warm start's mass profile. The QP in `dU` is the
//! Gauss-Newton model of `J / 2`: `H = Su' Qbar Su + Rbar`, `g = Su' Qbar r + Rbar (U - Uref)`.
//!
//! Entry points:
//! - [`mpc_main`] / [`mpc_step`]: SQP with a projected-Newton QP (used by `vehicles/monarch/flight-software`).
//! - [`OpEnSolve`] / [`OpEnSolveWithPrev`] / [`OpEnSolveWithPlant`]: one SQP step solved with
//!   OpEn PANOC plus input smoothing (used by `sim`).
//!
//! All of them report an [`MpcStatus`] (in [`MPCDebugInfo`]) so callers can fall back when a
//! solve fails; nothing here prints or panics on bad numerics.

#![allow(non_snake_case)]

use ndarray::{Array1, Array2, s};
use ndarray_linalg::Norm;
use optimization_engine::{panoc::*, *};
use std::time::Instant;

/// Gravity used by the prediction model and by the hover input reference, m/s^2.
pub const GRAVITY: f64 = vehicle::G0;

const NX: usize = 13;
const NXA: usize = 14; // NX + mass
const NU: usize = 3;
const QUAT: std::ops::Range<usize> = 3..7;

// ---------------------------------------------------------------------------------------------
// Status and diagnostics
// ---------------------------------------------------------------------------------------------

/// Outcome of an MPC solve.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MpcStatus {
    /// An improving step was accepted and the solver reached its tolerance (or the warm start
    /// was already optimal for the model).
    #[default]
    Converged,
    /// An improving step was accepted but the inner or outer iteration limit was hit.
    MaxIterations,
    /// No step improved the nonlinear cost; the (bound-projected) warm start is returned.
    LineSearchFailed,
    /// The QP solver returned an error; the (bound-projected) warm start is returned.
    SolverFailed,
    /// Empty horizon, wrong dimensions or non-finite input. The returned control is the
    /// projected warm start if there is one, else zeros. Do not fly it.
    InvalidInput,
}

impl MpcStatus {
    /// True when the returned sequence came from an accepted optimization step.
    pub fn is_optimized(self) -> bool {
        matches!(self, MpcStatus::Converged | MpcStatus::MaxIterations)
    }
}

#[derive(Debug, Clone, Default)]
pub struct MPCDebugInfo {
    /// Inner QP iterations of the last solve (PANOC or projected Newton).
    pub iterations: usize,
    pub status: MpcStatus,
    /// Nonlinear merit at the warm start and at the returned sequence.
    pub cost_initial: f64,
    pub cost_final: f64,
    /// Line-search step that was accepted (0 when the warm start was held).
    pub step: f64,
    /// Largest correction applied when projecting the warm start onto the input bounds.
    pub warm_start_projection: f64,
    pub solve_time_s: f64,
    /// Human-readable detail for `InvalidInput` / `SolverFailed`.
    pub message: Option<String>,
    /// The states the model predicts under the returned sequence, from the current one on (N + 1).
    /// Filled by [`mpc_step`]; empty on `InvalidInput`.
    pub predicted_states: Vec<Array1<f64>>,
}

impl MPCDebugInfo {
    pub fn new() -> Self {
        Self::default()
    }
}

// ---------------------------------------------------------------------------------------------
// Plant model
// ---------------------------------------------------------------------------------------------

/// Vehicle parameters used by the prediction model.
#[derive(Debug, Clone, PartialEq)]
pub struct PlantModel {
    /// Mass at the start of the horizon, kg.
    pub mass_kg: f64,
    /// Mass cannot deplete below this, kg.
    pub dry_mass_kg: f64,
    /// Inertia about the CoM in body axes, kg m^2 (held constant over the horizon).
    pub moi: Array2<f64>,
    /// Gimbal point to CoM along the thrust axis, m (gimbal is below the CoM).
    pub thrust_arm_m: f64,
    /// Mass flow per unit thrust, 1 / (Isp g0), kg/(N s). Zero disables depletion.
    pub mdot_per_newton: f64,
    pub gravity: f64,
}

impl PlantModel {
    /// Build the model from a vehicle parameter file at the current `mass_kg`. Lever arm and
    /// inertia are interpolated linearly in propellant fraction between the dry and wet values.
    pub fn from_vehicle(v: &vehicle::VehicleParams, mass_kg: f64) -> Result<Self, String> {
        let wet = v.mass.wet_kg;
        let dry = v.mass.dry_kg;
        let frac = if wet > dry { ((mass_kg - dry) / (wet - dry)).clamp(0.0, 1.0) } else { 1.0 };
        let lerp = |d: f64, w: f64| d + frac * (w - d);

        let arm = match (v.tvc.lever_arm_dry_m, v.tvc.lever_arm_wet_m) {
            (Some(d), Some(w)) => lerp(d, w),
            (Some(a), None) | (None, Some(a)) => a,
            (None, None) => return Err(format!("vehicle '{}' has no TVC lever arm", v.name)),
        };
        let inertia = match (v.mass.inertia_dry_kg_m2, v.mass.inertia_wet_kg_m2) {
            (Some(d), Some(w)) => [lerp(d[0], w[0]), lerp(d[1], w[1]), lerp(d[2], w[2])],
            (Some(a), None) | (None, Some(a)) => a,
            (None, None) => return Err(format!("vehicle '{}' has no inertia", v.name)),
        };
        Ok(Self {
            mass_kg,
            dry_mass_kg: dry,
            moi: Array2::from_diag(&Array1::from(inertia.to_vec())),
            thrust_arm_m: arm,
            mdot_per_newton: v.propulsion.alpha().unwrap_or(0.0),
            gravity: GRAVITY,
        })
    }

    /// The model the legacy entry points (`mpc_main`, `OpEnSolve`, `dynamics`) use: the
    /// full-scale vehicle file for lever arm, dry mass and Isp, with the caller's mass and
    /// inertia.
    pub fn full_scale(mass_kg: f64, moi: &Array2<f64>) -> Self {
        static FULL_SCALE: std::sync::OnceLock<vehicle::VehicleParams> = std::sync::OnceLock::new();
        let v = FULL_SCALE.get_or_init(vehicle::VehicleParams::full_scale);
        let mut p = Self::from_vehicle(v, mass_kg)
            .expect("vehicles/monarch/vehicle.toml has lever arm and inertia");
        p.moi = moi.clone();
        p
    }

    fn validate(&self) -> Result<(), String> {
        if !(self.mass_kg.is_finite() && self.mass_kg > 0.0) {
            return Err(format!("mass must be positive, got {}", self.mass_kg));
        }
        if self.moi.dim() != (3, 3) || self.moi.iter().any(|v| !v.is_finite()) {
            return Err("moi must be a finite 3x3 matrix".into());
        }
        if det3(&self.moi).abs() < 1e-12 {
            return Err("moi is singular".into());
        }
        if !(self.thrust_arm_m.is_finite() && self.mdot_per_newton.is_finite() && self.mdot_per_newton >= 0.0) {
            return Err("thrust arm and mdot must be finite, mdot >= 0".into());
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------------------------
// Dynamics
// ---------------------------------------------------------------------------------------------

fn det3(m: &Array2<f64>) -> f64 {
    m[(0, 0)] * (m[(1, 1)] * m[(2, 2)] - m[(1, 2)] * m[(2, 1)])
        - m[(0, 1)] * (m[(1, 0)] * m[(2, 2)] - m[(1, 2)] * m[(2, 0)])
        + m[(0, 2)] * (m[(1, 0)] * m[(2, 1)] - m[(1, 1)] * m[(2, 0)])
}

// Closed form 3x3 inverse. dynamics() gets hammered by the finite-difference Jacobians, so an LU
// factorisation every call is wasted work.
fn inv3(mat: &Array2<f64>) -> Array2<f64> {
    let a = mat[(0, 0)]; let b = mat[(0, 1)]; let c = mat[(0, 2)];
    let d = mat[(1, 0)]; let e = mat[(1, 1)]; let f = mat[(1, 2)];
    let g = mat[(2, 0)]; let h = mat[(2, 1)]; let k = mat[(2, 2)];
    let inv_det = 1.0 / det3(mat);
    Array2::from_shape_vec((3, 3), vec![
        (e * k - f * h) * inv_det, (c * h - b * k) * inv_det, (b * f - c * e) * inv_det,
        (f * g - d * k) * inv_det, (a * k - c * g) * inv_det, (c * d - a * f) * inv_det,
        (d * h - e * g) * inv_det, (b * g - a * h) * inv_det, (a * e - b * d) * inv_det,
    ]).expect("3x3 shape")
}

/// One step of the 13-state model at the given mass (mass held constant over the step).
fn step_rigid(x: &Array1<f64>, u: &Array1<f64>, mass: f64, plant: &PlantModel, dt: f64) -> Array1<f64> {
    let g = plant.gravity;
    let i = &plant.moi;
    let i_inv = inv3(i);

    let (x_pos, y_pos, z_pos) = (x[0], x[1], x[2]);
    let (x_dot, y_dot, z_dot) = (x[7], x[8], x[9]);
    let (wx, wy, wz) = (x[10], x[11], x[12]);

    let gimbal_theta = u[0];
    let gimbal_phi = u[1];
    let thrust = u[2].max(0.0);

    // Thrust direction in body frame
    let tx = gimbal_theta.sin() * gimbal_phi.cos();
    let ty = gimbal_phi.sin();
    let tz = gimbal_theta.cos() * gimbal_phi.cos();
    let thrust_b = Array1::from(vec![tx * thrust, ty * thrust, tz * thrust]);

    let mut q = Array1::from(vec![x[3], x[4], x[5], x[6]]);
    let q_norm = q.dot(&q).sqrt();
    if q_norm < 1e-8 {
        q = Array1::from(vec![0.0, 0.0, 0.0, 1.0]);
    } else {
        q.mapv_inplace(|v| v / q_norm);
    }
    let (qx, qy, qz, qw) = (q[0], q[1], q[2], q[3]);

    let r = Array2::from_shape_vec((3, 3), vec![
        1.0 - 2.0 * qy * qy - 2.0 * qz * qz, 2.0 * qx * qy - 2.0 * qz * qw, 2.0 * qx * qz + 2.0 * qy * qw,
        2.0 * qx * qy + 2.0 * qz * qw, 1.0 - 2.0 * qx * qx - 2.0 * qz * qz, 2.0 * qy * qz - 2.0 * qx * qw,
        2.0 * qx * qz - 2.0 * qy * qw, 2.0 * qy * qz + 2.0 * qx * qw, 1.0 - 2.0 * qx * qx - 2.0 * qy * qy,
    ]).expect("3x3 shape");

    let acc = r.dot(&thrust_b) / mass - Array1::from(vec![0.0, 0.0, g]);

    // TVC torque: thrust applied at the gimbal, `thrust_arm_m` below the CoM.
    let r_cp = [0.0, 0.0, -plant.thrust_arm_m];
    let torque_b = Array1::from(vec![
        r_cp[1] * thrust_b[2] - r_cp[2] * thrust_b[1],
        r_cp[2] * thrust_b[0] - r_cp[0] * thrust_b[2],
        r_cp[0] * thrust_b[1] - r_cp[1] * thrust_b[0],
    ]);

    // Euler's equations with the full inertia matrix.
    let omega = Array1::from(vec![wx, wy, wz]);
    let i_omega = i.dot(&omega);
    let omega_cross_i_omega = Array1::from(vec![
        omega[1] * i_omega[2] - omega[2] * i_omega[1],
        omega[2] * i_omega[0] - omega[0] * i_omega[2],
        omega[0] * i_omega[1] - omega[1] * i_omega[0],
    ]);
    let omega_dot = i_inv.dot(&(torque_b - omega_cross_i_omega));

    // Quaternion exponential integration, body-frame increment (q_new = q * q_step).
    let omega_norm = (wx * wx + wy * wy + wz * wz).sqrt();
    let mut q_new = q.clone();
    if omega_norm >= 1e-8 {
        let half = 0.5 * omega_norm * dt;
        let (sh, ch) = (half.sin(), half.cos());
        let qs = [wx / omega_norm * sh, wy / omega_norm * sh, wz / omega_norm * sh, ch];
        q_new[0] = q[3] * qs[0] + q[0] * qs[3] + q[1] * qs[2] - q[2] * qs[1];
        q_new[1] = q[3] * qs[1] - q[0] * qs[2] + q[1] * qs[3] + q[2] * qs[0];
        q_new[2] = q[3] * qs[2] + q[0] * qs[1] - q[1] * qs[0] + q[2] * qs[3];
        q_new[3] = q[3] * qs[3] - q[0] * qs[0] - q[1] * qs[1] - q[2] * qs[2];
    }
    let n = q_new.dot(&q_new).sqrt();
    q_new.mapv_inplace(|v| v / n);

    Array1::from(vec![
        x_pos + dt * x_dot + 0.5 * dt * dt * acc[0],
        y_pos + dt * y_dot + 0.5 * dt * dt * acc[1],
        z_pos + dt * z_dot + 0.5 * dt * dt * acc[2],
        q_new[0], q_new[1], q_new[2], q_new[3],
        x_dot + dt * acc[0],
        y_dot + dt * acc[1],
        z_dot + dt * acc[2],
        wx + dt * omega_dot[0],
        wy + dt * omega_dot[1],
        wz + dt * omega_dot[2],
    ])
}

/// One step of the augmented model `[x (13); mass]`.
fn step_aug(xa: &Array1<f64>, u: &Array1<f64>, plant: &PlantModel, dt: f64) -> Array1<f64> {
    let mass = xa[NX];
    let x = xa.slice(s![0..NX]).to_owned();
    let x_next = step_rigid(&x, u, mass, plant, dt);
    let m_next = (mass - plant.mdot_per_newton * u[2].max(0.0) * dt).max(plant.dry_mass_kg);
    let mut out = Array1::zeros(NXA);
    out.slice_mut(s![0..NX]).assign(&x_next);
    out[NX] = m_next;
    out
}

/// One step of the prediction model at constant `mass`, with the full-scale lever arm
/// (see [`PlantModel::full_scale`]). Kept for existing callers; prefer [`dynamics_with_plant`].
pub fn dynamics(x: &Array1<f64>, u: &Array1<f64>, mass: f64, moi: &Array2<f64>, dt: f64) -> Array1<f64> {
    step_rigid(x, u, mass, &PlantModel::full_scale(mass, moi), dt)
}

/// One step of the prediction model (13 states, mass constant over the step at `plant.mass_kg`).
pub fn dynamics_with_plant(x: &Array1<f64>, u: &Array1<f64>, plant: &PlantModel, dt: f64) -> Array1<f64> {
    step_rigid(x, u, plant.mass_kg, plant, dt)
}

fn augment(x0: &Array1<f64>, mass: f64) -> Array1<f64> {
    let mut xa = Array1::zeros(NXA);
    xa.slice_mut(s![0..NX]).assign(&x0.slice(s![0..NX]));
    xa[NX] = mass;
    xa
}

/// Flip a quaternion to the `qw >= 0` hemisphere.
fn canonical_state(x: &Array1<f64>) -> Array1<f64> {
    let mut out = x.clone();
    if out.len() >= 7 && out[6] < 0.0 {
        for i in QUAT {
            out[i] = -out[i];
        }
    }
    out
}

fn rollout(x0a: &Array1<f64>, U: &[Array1<f64>], plant: &PlantModel, dt: f64) -> Vec<Array1<f64>> {
    let mut xs = Vec::with_capacity(U.len() + 1);
    let mut x = x0a.clone();
    xs.push(x.clone());
    for u in U {
        x = step_aug(&x, u, plant, dt);
        xs.push(x.clone());
    }
    xs
}

fn compute_jacobian(x: &Array1<f64>, u: &Array1<f64>, plant: &PlantModel, dt: f64) -> (Array2<f64>, Array2<f64>) {
    let n = x.len();
    let m = u.len();
    let mut A = Array2::<f64>::zeros((n, n));
    let mut B = Array2::<f64>::zeros((n, m));
    // Central differences, scaled with the magnitude of the entry: thrust (~1e3 N), mass and
    // position at altitude would otherwise be differenced with few significant digits left.
    let eps_rel = 1e-6;
    for i in 0..n {
        let eps = eps_rel * x[i].abs().max(1.0);
        let mut xp = x.clone();
        let mut xm = x.clone();
        xp[i] += eps;
        xm[i] -= eps;
        let d = (step_aug(&xp, u, plant, dt) - step_aug(&xm, u, plant, dt)) / (2.0 * eps);
        A.column_mut(i).assign(&d);
    }
    for i in 0..m {
        let eps = eps_rel * u[i].abs().max(1.0);
        let mut up = u.clone();
        let mut um = u.clone();
        up[i] += eps;
        um[i] -= eps;
        let d = (step_aug(x, &up, plant, dt) - step_aug(x, &um, plant, dt)) / (2.0 * eps);
        B.column_mut(i).assign(&d);
    }
    (A, B)
}

fn linearize_trajectory(xs: &[Array1<f64>], U: &[Array1<f64>], plant: &PlantModel, dt: f64) -> (Vec<Array2<f64>>, Vec<Array2<f64>>) {
    U.iter().enumerate().map(|(k, u)| compute_jacobian(&xs[k], u, plant, dt)).unzip()
}

/// Stacked input-to-state sensitivity: block (k, j) is `dx_{k+1}/du_j = A_k ... A_{j+1} B_j`.
fn build_Su(A_seq: &[Array2<f64>], B_seq: &[Array2<f64>]) -> Array2<f64> {
    let n = A_seq[0].nrows();
    let m = B_seq[0].ncols();
    let N = A_seq.len();
    let mut Su = Array2::<f64>::zeros((n * N, m * N));
    for k in 0..N {
        for j in 0..=k {
            let mut Phi = Array2::<f64>::eye(n);
            for t in (j + 1)..=k {
                // Later transitions act on the left: A[k] ... A[j+1].
                Phi = A_seq[t].dot(&Phi);
            }
            Su.slice_mut(s![k * n..(k + 1) * n, j * m..(j + 1) * m]).assign(&Phi.dot(&B_seq[j]));
        }
    }
    Su
}

// ---------------------------------------------------------------------------------------------
// Cost
// ---------------------------------------------------------------------------------------------

/// Hover input reference along the mass profile `xs` (augmented states).
fn hover_reference(xs: &[Array1<f64>], N: usize, plant: &PlantModel) -> Vec<Array1<f64>> {
    (0..N).map(|k| Array1::from(vec![0.0, 0.0, xs[k][NX] * plant.gravity])).collect()
}

/// Sign of the quaternion alignment between a predicted state and its reference.
fn quat_sign(x: &Array1<f64>, xref: &Array1<f64>) -> f64 {
    let dot: f64 = QUAT.map(|i| x[i] * xref[i]).sum();
    if dot < 0.0 { -1.0 } else { 1.0 }
}

/// 13-state error with a sign-invariant quaternion part: `s q - q_ref`, `s = sign(q . q_ref)`.
/// q and -q are the same attitude and give the same error norm.
fn state_error(x: &Array1<f64>, xref: &Array1<f64>) -> Array1<f64> {
    let s = quat_sign(x, xref);
    let mut e = Array1::zeros(NX);
    for i in 0..NX {
        e[i] = if QUAT.contains(&i) { s * x[i] - xref[i] } else { x[i] - xref[i] };
    }
    e
}

fn stage_weight<'a>(k: usize, N: usize, Q: &'a Array2<f64>, QN: &'a Array2<f64>) -> &'a Array2<f64> {
    if k + 1 == N { QN } else { Q }
}

/// Nonlinear cost of an augmented trajectory `xs` (len N+1) under controls `U`.
fn trajectory_cost(xs: &[Array1<f64>], U: &[Array1<f64>], uref: &[Array1<f64>], xref_traj: &[Array1<f64>], Q: &Array2<f64>, R: &Array2<f64>, QN: &Array2<f64>) -> f64 {
    let N = U.len();
    let mut cost = 0.0;
    for k in 0..N {
        let x13 = xs[k + 1].slice(s![0..NX]).to_owned();
        let e = state_error(&x13, &xref_traj[k + 1]);
        // x_1..x_{N-1} weighted by Q, x_N by QN only (matches Q_bar in the QP).
        cost += e.dot(&stage_weight(k, N, Q, QN).dot(&e));
        let du = &U[k] - &uref[k];
        cost += du.dot(&R.dot(&du));
    }
    cost
}

fn true_cost(x0a: &Array1<f64>, U: &[Array1<f64>], uref: &[Array1<f64>], xref_traj: &[Array1<f64>], Q: &Array2<f64>, R: &Array2<f64>, QN: &Array2<f64>, plant: &PlantModel, dt: f64) -> f64 {
    trajectory_cost(&rollout(x0a, U, plant, dt), U, uref, xref_traj, Q, R, QN)
}

fn stack(U: &[Array1<f64>]) -> Array1<f64> {
    Array1::from(U.iter().flat_map(|u| u.iter().copied()).collect::<Vec<f64>>())
}

struct QpModel {
    H: Array2<f64>,
    g: Array1<f64>,
    #[allow(dead_code)]
    Su: Array2<f64>,
}

/// Gauss-Newton QP model of `J / 2` about the nominal `(xs, U)`, in `dU`.
fn assemble_qp(xs: &[Array1<f64>], U: &[Array1<f64>], uref: &[Array1<f64>], xref_traj: &[Array1<f64>], A_seq: &[Array2<f64>], B_seq: &[Array2<f64>], Q: &Array2<f64>, R: &Array2<f64>, QN: &Array2<f64>) -> QpModel {
    let N = U.len();
    let n = NXA;
    let m = U[0].len();

    let mut Su = build_Su(A_seq, B_seq);
    let mut Q_bar = Array2::<f64>::zeros((n * N, n * N));
    let mut r = Array1::<f64>::zeros(n * N);
    for k in 0..N {
        Q_bar.slice_mut(s![k * n..k * n + NX, k * n..k * n + NX]).assign(stage_weight(k, N, Q, QN));
        let x13 = xs[k + 1].slice(s![0..NX]).to_owned();
        r.slice_mut(s![k * n..k * n + NX]).assign(&state_error(&x13, &xref_traj[k + 1]));
        // d(s q)/du = s dq/du: flip the quaternion sensitivity rows to match the error.
        if quat_sign(&x13, &xref_traj[k + 1]) < 0.0 {
            Su.slice_mut(s![k * n + 3..k * n + 7, ..]).mapv_inplace(|v| -v);
        }
    }

    let mut R_bar = Array2::<f64>::zeros((m * N, m * N));
    for k in 0..N {
        R_bar.slice_mut(s![k * m..(k + 1) * m, k * m..(k + 1) * m]).assign(R);
    }

    let SuTQ = Su.t().dot(&Q_bar);
    let mut H = SuTQ.dot(&Su) + &R_bar;
    // R penalises the deviation from u_ref, so expanding it about the nominal leaves R_bar in H
    // and R_bar (U - Uref) in g. The line search uses the same objective (trajectory_cost).
    let g = SuTQ.dot(&r) + R_bar.dot(&(stack(U) - stack(uref)));
    H = 0.5 * (&H + &H.t()) + 1e-8 * Array2::<f64>::eye(H.nrows());

    tracing::trace!(r_norm = r.norm(), su_norm = Su.norm(), g_norm = g.norm(), "MPC QP assembled");
    QpModel { H, g, Su }
}

/// Solve `H_ff d = -grad_f` over the free variables by Cholesky. None if `H_ff` is not positive
/// definite.
fn free_newton_step(H: &Array2<f64>, grad: &Array1<f64>, free: &[usize]) -> Option<Vec<f64>> {
    let k = free.len();
    let mut l = Array2::<f64>::zeros((k, k));
    for r in 0..k {
        for c in 0..=r {
            let mut v = H[(free[r], free[c])];
            for j in 0..c {
                v -= l[(r, j)] * l[(c, j)];
            }
            if r == c {
                if !(v > 0.0) {
                    return None;
                }
                l[(r, r)] = v.sqrt();
            } else {
                l[(r, c)] = v / l[(c, c)];
            }
        }
    }
    let mut d: Vec<f64> = free.iter().map(|&i| -grad[i]).collect();
    for r in 0..k {
        for j in 0..r {
            d[r] -= l[(r, j)] * d[j];
        }
        d[r] /= l[(r, r)];
    }
    for r in (0..k).rev() {
        for j in r + 1..k {
            d[r] -= l[(j, r)] * d[j];
        }
        d[r] /= l[(r, r)];
    }
    Some(d)
}

/// Box-constrained strictly convex QP `min 0.5 dU' H dU + g' dU` by projected Newton (Bertsekas
/// 1982): a Newton step on the variables not held at a bound, projected back onto the box, with
/// backtracking. Returns the solution and the number of iterations used.
///
/// The attitude and velocity weights make H badly conditioned, so a first-order method stops far
/// from the optimum at any iteration count that fits in the control period. This reaches it in a
/// handful of small factorizations.
fn solve_box_qp(H: &Array2<f64>, g: &Array1<f64>, dU_min: &Array1<f64>, dU_max: &Array1<f64>, dU_init: &Array1<f64>, max_iters: usize) -> (Array1<f64>, usize) {
    let n = dU_init.len();
    let project = |v: &Array1<f64>| Array1::from_shape_fn(n, |i| v[i].max(dU_min[i]).min(dU_max[i]));
    let mut dU = project(dU_init);
    for iter in 0..max_iters {
        let grad = H.dot(&dU) + g;
        let free: Vec<usize> = (0..n)
            .filter(|&i| !((dU[i] <= dU_min[i] && grad[i] > 0.0) || (dU[i] >= dU_max[i] && grad[i] < 0.0)))
            .collect();
        let Some(step) = free_newton_step(H, &grad, &free) else { return (dU, iter) };
        let mut d = Array1::<f64>::zeros(n);
        for (&i, s) in free.iter().zip(step) {
            d[i] = s;
        }
        let cost = QP_cost(H, g, &dU);
        if -d.dot(&grad) <= 1e-10 * (1.0 + cost.abs()) {
            return (dU, iter);
        }
        let mut alpha = 1.0;
        let accepted = loop {
            let candidate = project(&(&dU + &(alpha * &d)));
            if QP_cost(H, g, &candidate) < cost {
                break Some(candidate);
            }
            alpha *= 0.5;
            if alpha < 1e-10 {
                break None;
            }
        };
        match accepted {
            Some(candidate) => dU = candidate,
            None => return (dU, iter),
        }
    }
    (dU, max_iters)
}

// ---------------------------------------------------------------------------------------------
// Validation helpers
// ---------------------------------------------------------------------------------------------

fn finite(a: &Array1<f64>) -> bool {
    a.iter().all(|v| v.is_finite())
}

fn validate_problem(x0: &Array1<f64>, U: &[Array1<f64>], xref_traj: &[Array1<f64>], Q: &Array2<f64>, R: &Array2<f64>, QN: &Array2<f64>, plant: &PlantModel) -> Result<(), String> {
    let N = U.len();
    if N == 0 {
        return Err("empty horizon (N = 0)".into());
    }
    if x0.len() != NX || !finite(x0) {
        return Err(format!("x0 must be {NX} finite values"));
    }
    if U.iter().any(|u| u.len() != NU || !finite(u)) {
        return Err(format!("every control must be {NU} finite values"));
    }
    if xref_traj.len() < N + 1 {
        return Err(format!("reference has {} states, need N + 1 = {}", xref_traj.len(), N + 1));
    }
    if xref_traj.iter().take(N + 1).any(|x| x.len() != NX || !finite(x)) {
        return Err(format!("every reference state must be {NX} finite values"));
    }
    if Q.dim() != (NX, NX) || QN.dim() != (NX, NX) || R.dim() != (NU, NU) {
        return Err("Q and QN must be 13x13, R 3x3".into());
    }
    plant.validate()
}

fn project_controls(U: &[Array1<f64>], u_min: &Array1<f64>, u_max: &Array1<f64>) -> (Vec<Array1<f64>>, f64) {
    let mut worst = 0.0_f64;
    let out = U.iter().map(|u| {
        let mut p = u.clone();
        for i in 0..p.len().min(u_min.len()) {
            p[i] = p[i].max(u_min[i]).min(u_max[i]);
            worst = worst.max((p[i] - u[i]).abs());
        }
        p
    }).collect();
    (out, worst)
}

// ---------------------------------------------------------------------------------------------
// SQP with a projected-Newton QP (vehicles/monarch/flight-software)
// ---------------------------------------------------------------------------------------------

/// Sequential QP from the warm start `U_init`. Returns the control sequence, the predicted
/// 13-state trajectory (len N+1) and diagnostics.
fn nmpc_step(x0: &Array1<f64>, U_init: &[Array1<f64>], xref_traj: &[Array1<f64>], Q: &Array2<f64>, R: &Array2<f64>, QN: &Array2<f64>, u_min: &Array1<f64>, u_max: &Array1<f64>, sqp_iters: usize, plant: &PlantModel, dt: f64) -> (Vec<Array1<f64>>, Vec<Array1<f64>>, MPCDebugInfo) {
    let start = Instant::now();
    let mut info = MPCDebugInfo::new();
    let N = U_init.len();
    let m = NU;

    if let Err(e) = validate_problem(x0, U_init, xref_traj, Q, R, QN, plant)
        .and_then(|_| if u_min.len() == NU && u_max.len() == NU { Ok(()) } else { Err("bounds must have 3 entries".into()) })
    {
        info.status = MpcStatus::InvalidInput;
        info.message = Some(e);
        let (U, _) = project_controls(U_init, u_min, u_max);
        return (U, vec![x0.clone(); N + 1], info);
    }

    let x0a = augment(&canonical_state(x0), plant.mass_kg);
    let xref: Vec<Array1<f64>> = xref_traj.iter().map(canonical_state).collect();

    // Reference resets and external callers may supply infeasible warm starts.
    let (mut U, proj) = project_controls(U_init, u_min, u_max);
    info.warm_start_projection = proj;

    let mut xs = rollout(&x0a, &U, plant, dt);
    let uref = hover_reference(&xs, N, plant);
    let J_init = trajectory_cost(&xs, &U, &uref, &xref, Q, R, QN);
    let mut J = J_init;
    info.cost_initial = J_init;
    info.status = if sqp_iters == 0 { MpcStatus::MaxIterations } else { MpcStatus::Converged };

    for it in 0..sqp_iters {
        let (A_seq, B_seq) = linearize_trajectory(&xs, &U, plant, dt);
        let qp = assemble_qp(&xs, &U, &uref, &xref, &A_seq, &B_seq, Q, R, QN);
        let Uflat = stack(&U);
        let mut lo = Array1::zeros(m * N);
        let mut hi = Array1::zeros(m * N);
        for k in 0..N {
            for i in 0..m {
                lo[k * m + i] = u_min[i] - Uflat[k * m + i];
                hi[k * m + i] = u_max[i] - Uflat[k * m + i];
            }
        }
        let (dU, qp_iters) = solve_box_qp(&qp.H, &qp.g, &lo, &hi, &Array1::zeros(m * N), 50);
        info.iterations = qp_iters;

        // Already at the QP solution: another outer iteration would rebuild the same problem.
        if dU.norm() < 1e-8 {
            info.status = MpcStatus::Converged;
            break;
        }

        let mut step = 1.0;
        let mut accepted = false;
        while step > 1e-3 {
            let U_try: Vec<Array1<f64>> = (0..N)
                .map(|k| {
                    let mut u = Uflat.slice(s![k * m..(k + 1) * m]).to_owned() + step * &dU.slice(s![k * m..(k + 1) * m]);
                    for i in 0..m {
                        u[i] = u[i].max(u_min[i]).min(u_max[i]);
                    }
                    u
                })
                .collect();
            let xs_try = rollout(&x0a, &U_try, plant, dt);
            let J_try = trajectory_cost(&xs_try, &U_try, &uref, &xref, Q, R, QN);
            if J_try < J {
                U = U_try;
                xs = xs_try;
                J = J_try;
                info.step = step;
                accepted = true;
                break;
            }
            step *= 0.5;
        }
        if !accepted {
            tracing::debug!(J, dU_norm = dU.norm(), "MPC line search failed");
            // U is unchanged, so the next iteration would solve an identical QP.
            info.status = if it == 0 { MpcStatus::LineSearchFailed } else { MpcStatus::Converged };
            break;
        }
        if it + 1 == sqp_iters {
            info.status = MpcStatus::MaxIterations;
        }
    }

    info.cost_final = J;
    info.solve_time_s = start.elapsed().as_secs_f64();
    let xs13 = xs.iter().map(|x| x.slice(s![0..NX]).to_owned()).collect();
    (U, xs13, info)
}

/// One MPC cycle with an explicit plant model. Returns the shifted warm start for the next cycle,
/// the model's prediction of the next state, the control to apply now, and diagnostics.
///
/// On `InvalidInput` the warm start is returned projected but unshifted and `u_apply` is its
/// first element (or zeros when the horizon is empty): check `info.status` before flying it.
pub fn mpc_step(x: &Array1<f64>, U_warm: &mut Vec<Array1<f64>>, xref_traj: &Vec<Array1<f64>>, Q: &Array2<f64>, R: &Array2<f64>, QN: &Array2<f64>, u_min: &Array1<f64>, u_max: &Array1<f64>, sqp_iters: usize, plant: &PlantModel, dt: f64) -> (Vec<Array1<f64>>, Array1<f64>, Array1<f64>, MPCDebugInfo) {
    let (U, xs, mut info) = nmpc_step(x, U_warm, xref_traj, Q, R, QN, u_min, u_max, sqp_iters, plant, dt);
    if info.status == MpcStatus::InvalidInput || U.is_empty() {
        let u_apply = U.first().cloned().unwrap_or_else(|| Array1::zeros(NU));
        *U_warm = U;
        return (U_warm.clone(), x.clone(), u_apply, info);
    }
    info.predicted_states = xs;
    let u_apply = U[0].clone();
    let x_new = dynamics_with_plant(x, &u_apply, plant, dt);
    // Shift the warm start and repeat the last control.
    let last = U[U.len() - 1].clone();
    *U_warm = U[1..].to_vec();
    U_warm.push(last);
    (U_warm.clone(), x_new, u_apply, info)
}

/// Main MPC function called by `vehicles/monarch/flight-software`. Same as [`mpc_step`] with
/// [`PlantModel::full_scale`]`(mass, moi)` and without the diagnostics.
///
/// Returns the next warm start sequence, the predicted next state (not used in flight; the
/// navigator provides it) and the control to apply. `_alpha_pgd` is ignored (the QP solver
/// has no step size to tune); it is kept so existing callers compile.
pub fn mpc_main(x: &Array1<f64>, U_warm: &mut Vec<Array1<f64>>, xref_traj: &Vec<Array1<f64>>, Q: &Array2<f64>, R: &Array2<f64>, QN: &Array2<f64>, u_min: &Array1<f64>, u_max: &Array1<f64>, sqp_iters: usize, _alpha_pgd: f64, mass: f64, moi: &Array2<f64>, dt: f64) -> (Vec<Array1<f64>>, Array1<f64>, Array1<f64>) {
    let plant = PlantModel::full_scale(mass, moi);
    let (U, x_new, u_apply, _info) = mpc_step(x, U_warm, xref_traj, Q, R, QN, u_min, u_max, sqp_iters, &plant, dt);
    (U, x_new, u_apply)
}

// ---------------------------------------------------------------------------------------------
// OpEn (PANOC) solver (sim)
// ---------------------------------------------------------------------------------------------

pub fn QP_cost(H: &Array2<f64>, g: &Array1<f64>, U: &Array1<f64>) -> f64 {
    0.5 * U.dot(&H.dot(U)) + g.dot(U)
}

pub fn QP_gradient(H: &Array2<f64>, g: &Array1<f64>, U_flat: &Array1<f64>) -> Array1<f64> {
    H.dot(U_flat) + g
}

/// Successive differences `u_{k+1} - u_k` of a flat control sequence with `m` inputs per step.
pub fn calculate_delta_U(U: &Array1<f64>, m: usize) -> Array1<f64> {
    let N = U.len() / m;
    let mut delta_U = Array1::<f64>::zeros(N.saturating_sub(1) * m);
    for k in 0..N.saturating_sub(1) {
        for i in 0..m {
            delta_U[k * m + i] = U[(k + 1) * m + i] - U[k * m + i];
        }
    }
    delta_U
}

pub fn smoothing_cost(U: &Array1<f64>, weight: &Array1<f64>, m: usize) -> f64 {
    let d = calculate_delta_U(U, m);
    d.iter().enumerate().map(|(j, v)| weight[j % m] * v * v).sum()
}

pub fn smoothing_cost_grad(U: &Array1<f64>, weight: &Array1<f64>, m: usize) -> Array1<f64> {
    let N = U.len() / m;
    let mut grad = Array1::<f64>::zeros(U.len());
    for k in 0..N.saturating_sub(1) {
        for i in 0..m {
            let d = U[(k + 1) * m + i] - U[k * m + i];
            grad[k * m + i] -= 2.0 * weight[i] * d;
            grad[(k + 1) * m + i] += 2.0 * weight[i] * d;
        }
    }
    grad
}

/// One SQP step solved with OpEn PANOC, full-scale plant at the caller's mass and inertia.
pub fn OpEnSolve(
    x0: &Array1<f64>,
    U: &Vec<Array1<f64>>,
    xref_traj: &Vec<Array1<f64>>,
    Q: &Array2<f64>,
    R: &Array2<f64>,
    QN: &Array2<f64>,
    smoothing_weight: &Array1<f64>,
    panoc_cache: &mut PANOCCache,
    mass: f64,
    moi: &Array2<f64>,
    min_thrust: f64,
    max_thrust: f64,
    gimbal_limit_rad: f64,
    dt: f64,
) -> (Array1<f64>, Array2<f64>, MPCDebugInfo) {
    OpEnSolveWithPrev(x0, U, xref_traj, Q, R, QN, smoothing_weight, panoc_cache, mass, moi,
                      min_thrust, max_thrust, gimbal_limit_rad, dt, None)
}

/// Same as [`OpEnSolve`] but takes the control that was actually commanded last cycle. The
/// smoothing sum starts at k=0, so without this u_0 is free to jump anywhere inside the box
/// between cycles, which is the step the gimbal servo actually has to slew.
pub fn OpEnSolveWithPrev(
    x0: &Array1<f64>,
    U: &Vec<Array1<f64>>,
    xref_traj: &Vec<Array1<f64>>,
    Q: &Array2<f64>,
    R: &Array2<f64>,
    QN: &Array2<f64>,
    smoothing_weight: &Array1<f64>,
    panoc_cache: &mut PANOCCache,
    mass: f64,
    moi: &Array2<f64>,
    min_thrust: f64,
    max_thrust: f64,
    gimbal_limit_rad: f64,
    dt: f64,
    u_prev: Option<&Array1<f64>>,
) -> (Array1<f64>, Array2<f64>, MPCDebugInfo) {
    let plant = PlantModel::full_scale(mass, moi);
    OpEnSolveWithPlant(x0, U, xref_traj, Q, R, QN, smoothing_weight, panoc_cache, &plant,
                       min_thrust, max_thrust, gimbal_limit_rad, dt, u_prev)
}

/// One SQP step solved with OpEn PANOC on an explicit plant model. Returns the control to apply,
/// the full (N x 3) sequence and diagnostics. When `info.status` is not optimized the returned
/// sequence is the bound-projected warm start (zeros for an empty horizon).
///
/// `panoc_cache` must have been created with problem size `3 * U.len()`.
pub fn OpEnSolveWithPlant(
    x0: &Array1<f64>,
    U: &Vec<Array1<f64>>,
    xref_traj: &Vec<Array1<f64>>,
    Q: &Array2<f64>,
    R: &Array2<f64>,
    QN: &Array2<f64>,
    smoothing_weight: &Array1<f64>,
    panoc_cache: &mut PANOCCache,
    plant: &PlantModel,
    min_thrust: f64,
    max_thrust: f64,
    gimbal_limit_rad: f64,
    dt: f64,
    u_prev: Option<&Array1<f64>>,
) -> (Array1<f64>, Array2<f64>, MPCDebugInfo) {
    let start = Instant::now();
    let mut info = MPCDebugInfo::new();
    let N = U.len();
    let m = NU;
    let n_dim_u = N * m;
    let u_min = Array1::from(vec![-gimbal_limit_rad, -gimbal_limit_rad, min_thrust]);
    let u_max = Array1::from(vec![gimbal_limit_rad, gimbal_limit_rad, max_thrust]);

    let to_output = |seq: &[Array1<f64>]| -> (Array1<f64>, Array2<f64>) {
        let n = seq.len();
        let flat: Vec<f64> = seq.iter().flat_map(|u| u.iter().copied()).collect();
        let first = seq.first().cloned().unwrap_or_else(|| Array1::zeros(m));
        let mat = Array2::from_shape_vec((n, m), flat).unwrap_or_else(|_| Array2::zeros((n, m)));
        (first, mat)
    };

    let check = validate_problem(x0, U, xref_traj, Q, R, QN, plant).and_then(|_| {
        if smoothing_weight.len() != m || !finite(smoothing_weight) {
            Err("smoothing_weight must be 3 finite values".to_string())
        } else if u_prev.is_some_and(|p| p.len() != m || !finite(p)) {
            Err("u_prev must be 3 finite values".to_string())
        } else if !(min_thrust <= max_thrust && gimbal_limit_rad >= 0.0) {
            Err("inconsistent bounds".to_string())
        } else {
            Ok(())
        }
    });
    let (U_proj, proj) = project_controls(U, &u_min, &u_max);
    info.warm_start_projection = proj;
    if let Err(e) = check {
        info.status = MpcStatus::InvalidInput;
        info.message = Some(e);
        info.solve_time_s = start.elapsed().as_secs_f64();
        let (a, b) = if U_proj.iter().all(|u| u.len() == m) { to_output(&U_proj) } else { (Array1::zeros(m), Array2::zeros((0, m))) };
        return (a, b, info);
    }

    let x0a = augment(&canonical_state(x0), plant.mass_kg);
    let xref: Vec<Array1<f64>> = xref_traj.iter().map(canonical_state).collect();
    let u_nom = stack(&U_proj);

    // Linearize about the projected warm start, assemble the QP in dU.
    let xs = rollout(&x0a, &U_proj, plant, dt);
    let uref = hover_reference(&xs, N, plant);
    let (A_seq, B_seq) = linearize_trajectory(&xs, &U_proj, plant, dt);
    let qp = assemble_qp(&xs, &U_proj, &uref, &xref, &A_seq, &B_seq, Q, R, QN);
    let (H, g) = (qp.H, qp.g);

    // Gradient and cost are in dU space: min 0.5 dU'H dU + g'dU + smoothing. The smoothing
    // penalty is on the ABSOLUTE control, so it gets u_nom + dU (otherwise its gradient vanishes
    // at the warm start and a jagged warm start is never smoothed).
    //
    // PANOC works on scaled variables y = dU / scale, scale = half the input range. Gimbal is in
    // rad and thrust in N, so unscaled the thrust gradient is orders of magnitude below PANOC's
    // tolerance and the solver "converges" without ever moving thrust.
    let scale = Array1::from_iter((0..n_dim_u).map(|j| (0.5 * (u_max[j % m] - u_min[j % m])).max(1e-6)));
    let df = |y_slice: &[f64], grad_slice: &mut [f64]| -> Result<(), SolverError> {
        let du = Array1::from(y_slice.to_vec()) * &scale;
        let u_abs = &u_nom + &du;
        let mut total = QP_gradient(&H, &g, &du) + smoothing_cost_grad(&u_abs, smoothing_weight, m);
        if let Some(up) = u_prev {
            for i in 0..m {
                total[i] += 2.0 * smoothing_weight[i] * (u_abs[i] - up[i]);
            }
        }
        if !finite(&total) {
            return Err(SolverError::NotFiniteComputation);
        }
        for ((o, v), sc) in grad_slice.iter_mut().zip(total.iter()).zip(scale.iter()) {
            *o = v * sc;
        }
        Ok(())
    };
    let f = |y_slice: &[f64], cost: &mut f64| -> Result<(), SolverError> {
        let du = Array1::from(y_slice.to_vec()) * &scale;
        let u_abs = &u_nom + &du;
        let mut c = QP_cost(&H, &g, &du) + smoothing_cost(&u_abs, smoothing_weight, m);
        if let Some(up) = u_prev {
            for i in 0..m {
                let e = u_abs[i] - up[i];
                c += smoothing_weight[i] * e * e;
            }
        }
        if !c.is_finite() {
            return Err(SolverError::NotFiniteComputation);
        }
        *cost = c;
        Ok(())
    };

    // Box bounds shifted into dU space, then scaled.
    let du_min: Vec<f64> = (0..n_dim_u).map(|j| (u_min[j % m] - u_nom[j]) / scale[j]).collect();
    let du_max: Vec<f64> = (0..n_dim_u).map(|j| (u_max[j % m] - u_nom[j]) / scale[j]).collect();
    let bounds = constraints::Rectangle::new(Some(&du_min[..]), Some(&du_max[..]));
    let problem = Problem::new(&bounds, df, f);
    let mut panoc = PANOCOptimizer::new(problem, panoc_cache).with_max_iter(150);

    // Start at zero: "the warm start, no change".
    let mut du_flat: Vec<f64> = vec![0.0; n_dim_u];
    let mut panoc_converged = false;
    match panoc.solve(&mut du_flat) {
        Ok(status) => {
            info.iterations = status.iterations();
            panoc_converged = status.has_converged();
        }
        Err(e) => {
            // Hold the warm start rather than panicking mid-flight; the caller sees the status.
            tracing::debug!(error = ?e, "MPC PANOC solve failed");
            info.status = MpcStatus::SolverFailed;
            info.message = Some(format!("PANOC: {e:?}"));
            du_flat.iter_mut().for_each(|v| *v = 0.0);
        }
    }
    // Back from scaled variables to dU.
    for (v, sc) in du_flat.iter_mut().zip(scale.iter()) {
        *v *= sc;
    }

    // Nonlinear merit of a clamped step along dU. The factor 2 puts the smoothing on the same
    // footing as trajectory_cost, which models J while the QP models J / 2.
    let merit = |step: f64| -> (f64, Vec<Array1<f64>>) {
        let U_try: Vec<Array1<f64>> = (0..N)
            .map(|k| Array1::from_iter((0..m).map(|i| {
                let j = k * m + i;
                (u_nom[j] + step * du_flat[j]).clamp(u_min[i], u_max[i])
            })))
            .collect();
        let flat = stack(&U_try);
        let mut cost = true_cost(&x0a, &U_try, &uref, &xref, Q, R, QN, plant, dt);
        cost += 2.0 * smoothing_cost(&flat, smoothing_weight, m);
        if let Some(up) = u_prev {
            for i in 0..m {
                let e = flat[i] - up[i];
                cost += 2.0 * smoothing_weight[i] * e * e;
            }
        }
        (cost, U_try)
    };

    // Globalisation: back off along dU until the step improves the nonlinear cost. step = 0 is
    // the projected warm start, which is always feasible.
    let (J0, U_hold) = merit(0.0);
    info.cost_initial = J0;
    info.cost_final = J0;
    let mut U_new = U_hold;
    if info.status != MpcStatus::SolverFailed {
        let mut step = 1.0;
        let mut accepted = false;
        while step > 1e-3 {
            let (J_try, U_try) = merit(step);
            if J_try < J0 {
                U_new = U_try;
                info.cost_final = J_try;
                info.step = step;
                accepted = true;
                break;
            }
            step *= 0.5;
        }
        let at_optimum = du_flat.iter().all(|v| v.abs() < 1e-12);
        info.status = if accepted {
            if panoc_converged { MpcStatus::Converged } else { MpcStatus::MaxIterations }
        } else if at_optimum && panoc_converged {
            MpcStatus::Converged
        } else {
            tracing::debug!(J0, "MPC OpEn line search failed, holding warm start");
            MpcStatus::LineSearchFailed
        };
    }

    info.solve_time_s = start.elapsed().as_secs_f64();
    let (u_apply, U_seq) = to_output(&U_new);
    (u_apply, U_seq, info)
}

#[cfg(test)]
mod constraint_tests {
    use super::*;

    #[test]
    fn qp_projects_initial_and_final_delta() {
        let h = Array2::eye(3);
        let g = Array1::from(vec![-100.0, 100.0, 0.0]);
        let lo = Array1::from(vec![-0.2, -0.2, -1.0]);
        let hi = -&lo;
        for iters in [0, 20] {
            let (u, _) = solve_box_qp(&h, &g, &lo, &hi, &Array1::from(vec![9.0, -9.0, 8.0]), iters);
            for i in 0..3 {
                assert!(u[i] >= lo[i] && u[i] <= hi[i]);
            }
        }
    }

    #[test]
    fn box_qp_reaches_the_optimum_of_an_ill_conditioned_problem() {
        // H = L L' with row scales spanning 1e3 (condition number about 1e8), some bounds active.
        let n = 12;
        let l = Array2::from_shape_fn((n, n), |(r, c)| {
            let scale = 10f64.powf(3.0 * r as f64 / (n - 1) as f64);
            if r == c { scale } else if c < r { 0.6 * scale * ((3 * r + 5 * c) as f64).sin() } else { 0.0 }
        });
        let h = l.dot(&l.t());
        let g = Array1::from_shape_fn(n, |i| 50.0 * (i as f64 + 1.0).cos());
        let (lo, hi) = (Array1::from_elem(n, -0.5), Array1::from_elem(n, 0.5));
        let (u, iters) = solve_box_qp(&h, &g, &lo, &hi, &Array1::zeros(n), 50);
        assert!(iters < 50, "did not converge");
        // Optimality for a box: a projected, diagonally scaled gradient step does not move.
        let grad = h.dot(&u) + &g;
        let mut active = 0;
        for i in 0..n {
            let step = (u[i] - grad[i] / h[(i, i)]).max(lo[i]).min(hi[i]) - u[i];
            assert!(step.abs() < 1e-6, "variable {i} is not optimal: {step}");
            active += (u[i] == lo[i] || u[i] == hi[i]) as usize;
        }
        assert!(active > 0 && active < n, "{active} of {n} bounds active");
    }

    #[test]
    fn zero_iteration_warm_start_is_projected() {
        let mut x = Array1::zeros(13);
        x[6] = 1.0;
        let u = vec![Array1::from(vec![1.0, -1.0, 0.0]); 2];
        let lo = Array1::from(vec![-0.261799, -0.261799, 300.0]);
        let hi = Array1::from(vec![0.261799, 0.261799, 1200.0]);
        let plant = PlantModel::full_scale(80.0, &Array2::eye(3));
        let (out, _, info) = nmpc_step(&x, &u, &vec![x.clone(); 3], &Array2::eye(13), &Array2::eye(3), &Array2::eye(13), &lo, &hi, 0, &plant, 0.2);
        assert!(info.warm_start_projection > 0.0);
        for v in out {
            assert_eq!(v, Array1::from(vec![hi[0], lo[1], lo[2]]));
        }
    }
}

#[cfg(test)]
mod sensitivity_tests;

#[cfg(test)]
mod cost_consistency;
