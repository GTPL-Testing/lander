//! The flat map (`flat.flat_map`, `flat.FlatTrajectory`).
//!
//! The centre of percussion y = r + eps b obeys y'' = f b - g e3 exactly, so with
//! u = y'' + g e3 everything follows from y in closed form:
//!
//! ```text
//! f = |u|, b = u / f, b' = P u' / f (P = I - b b^T), a = f + eps |b'|^2 (axial thrust / mass),
//! l = -eps P b'' (lateral thrust / mass), T/m = sqrt(a^2 + |l|^2), ln m = ln m0 - alpha int T/m,
//! gimbal tangent |l| / a, r = y - eps b, v = y' - eps b'.
//! ```

use std::sync::{Arc, OnceLock};

use nalgebra::Vector3;

use crate::config::G0;
use crate::spline::{SplineBasis, DEG};

const E3: Vector3<f64> = Vector3::new(0.0, 0.0, 1.0);

/// 4-point Gauss-Legendre nodes and weights on [-1, 1] (`np.polynomial.legendre.leggauss(4)`).
const GL_X: [f64; 4] = [
    -0.8611363115940526,
    -0.3399810435848563,
    0.3399810435848563,
    0.8611363115940526,
];
const GL_W: [f64; 4] = [
    0.3478548451374538,
    0.6521451548625461,
    0.6521451548625461,
    0.3478548451374538,
];

/// Flat map at one instant (no mass). Names follow `flat.flat_map`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlatJet {
    pub f: f64,
    pub b: Vector3<f64>,
    pub bd: Vector3<f64>,
    pub bdd: Vector3<f64>,
    pub pbdd: Vector3<f64>,
    pub bddd: Vector3<f64>,
    /// Axial specific thrust, m/s^2.
    pub a: f64,
    pub a_dot: f64,
    /// Lateral specific thrust (world frame, perpendicular to b), m/s^2.
    pub lvec: Vector3<f64>,
    pub lvec_dot_perp: Vector3<f64>,
    /// Thrust / mass, m/s^2.
    pub tau: f64,
    pub fd: f64,
    pub fdd: f64,
    /// |b'|^2.
    pub w2: f64,
}

/// Closed-form flat map from u = y'' + g e3 and its first three derivatives.
pub fn flat_map(
    u: Vector3<f64>,
    u1: Vector3<f64>,
    u2: Vector3<f64>,
    u3: Vector3<f64>,
    eps: f64,
) -> FlatJet {
    let f = u.norm();
    let b = u / f;
    let fd = b.dot(&u1);
    let bd = (u1 - fd * b) / f;
    let w2 = bd.dot(&bd);
    let fdd = b.dot(&u2) + f * w2;
    let bdd = (u2 - fdd * b - 2.0 * fd * bd) / f;
    let pbdd = bdd + w2 * b;
    let bd_bdd = bd.dot(&bdd);
    let fddd = b.dot(&u3) + 3.0 * fd * w2 + 3.0 * f * bd_bdd;
    let bddd = (u3 - fddd * b - 3.0 * fdd * bd - 3.0 * fd * bdd) / f;
    let a = f + eps * w2;
    let a_dot = fd + 2.0 * eps * bd_bdd;
    let lvec = -eps * pbdd;
    let pbddd = bddd - b.dot(&bddd) * b;
    let lvec_dot_perp = -eps * (pbddd + w2 * bd);
    let tau = (a * a + lvec.dot(&lvec)).sqrt();
    FlatJet {
        f,
        b,
        bd,
        bdd,
        pbdd,
        bddd,
        a,
        a_dot,
        lvec,
        lvec_dot_perp,
        tau,
        fd,
        fdd,
        w2,
    }
}

/// Full state and control of the plan at one instant (`FlatTrajectory.eval`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlatPoint {
    pub t: f64,
    pub y: Vector3<f64>,
    pub yd: Vector3<f64>,
    pub u: Vector3<f64>,
    pub jet: FlatJet,
    /// CG position, velocity and acceleration (world), SI.
    pub r: Vector3<f64>,
    pub v: Vector3<f64>,
    pub acc: Vector3<f64>,
    /// Gimbal tangent |l| / a and its body-frame rate magnitude, 1/s.
    pub gim_tan: f64,
    pub gim_rate: f64,
    /// Present when evaluated with mass.
    pub mass: Option<MassPoint>,
}

/// Mass-dependent part of [`FlatPoint`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MassPoint {
    pub m: f64,
    /// Thrust magnitude, N.
    pub thrust: f64,
    /// Axial thrust, N.
    pub axial: f64,
    /// Lateral thrust, world frame, N.
    pub lateral_world: Vector3<f64>,
    /// d|T|/dt, N/s.
    pub thrust_dot: f64,
}

/// A flat-output trajectory y(t) on [0, tf]: (S + 5) spline coefficients per axis.
#[derive(Debug, Clone)]
pub struct FlatTrajectory {
    pub coeffs: Vec<Vector3<f64>>,
    pub tf: f64,
    pub eps: f64,
    pub m0: f64,
    pub alpha: f64,
    pub basis: Arc<SplineBasis>,
    logmass: OnceLock<(Vec<f64>, Vec<f64>)>,
}

impl FlatTrajectory {
    pub fn new(
        coeffs: Vec<Vector3<f64>>,
        tf: f64,
        eps: f64,
        m0: f64,
        alpha: f64,
        basis: Arc<SplineBasis>,
    ) -> Self {
        assert_eq!(
            coeffs.len(),
            basis.n,
            "coefficient count must match the basis"
        );
        Self {
            coeffs,
            tf,
            eps,
            m0,
            alpha,
            basis,
            logmass: OnceLock::new(),
        }
    }

    pub fn spans(&self) -> usize {
        self.basis.s
    }

    /// y and its time derivatives 0..=5 at t (clamped to [0, tf]).
    pub fn derivs(&self, t: f64) -> [Vector3<f64>; DEG + 1] {
        let x = (t / self.tf).clamp(0.0, 1.0);
        let (first, ders) = self.basis.ders(x);
        let mut out = [Vector3::zeros(); DEG + 1];
        let mut scale = 1.0;
        for (d, o) in out.iter_mut().enumerate() {
            let mut acc = Vector3::zeros();
            for j in 0..=DEG {
                acc += ders[d][j] * self.coeffs[first + j];
            }
            *o = acc / scale;
            scale *= self.tf;
        }
        out
    }

    fn eval_nomass(&self, t: f64) -> FlatPoint {
        let [y, yd, ydd, y3, y4, y5] = self.derivs(t);
        let u = ydd + G0 * E3;
        let jet = flat_map(u, y3, y4, y5, self.eps);
        let gim_tan = jet.lvec.norm() / jet.a;
        let g_w = jet.lvec / jet.a;
        let gim_rate = (jet.lvec_dot_perp / jet.a - g_w * (jet.a_dot / jet.a)).norm();
        FlatPoint {
            t,
            y,
            yd,
            u,
            jet,
            r: y - self.eps * jet.b,
            v: yd - self.eps * jet.bd,
            acc: ydd - self.eps * jet.bdd,
            gim_tan,
            gim_rate,
            mass: None,
        }
    }

    /// ln-mass table: integral of T/m on a fine grid by composite 4-point Gauss quadrature.
    fn logmass_table(&self) -> &(Vec<f64>, Vec<f64>) {
        self.logmass.get_or_init(|| {
            let k = self.spans() * 16;
            let edges: Vec<f64> = linspace(0.0, self.tf, k + 1);
            let hc = edges[1] - edges[0];
            let mut cum = Vec::with_capacity(k + 1);
            cum.push(0.0);
            let mut total = 0.0;
            for e in &edges[..k] {
                let mut s = 0.0;
                for (gx, gw) in GL_X.iter().zip(GL_W.iter()) {
                    s += self.eval_nomass(e + 0.5 * hc * (gx + 1.0)).jet.tau * gw;
                }
                total += 0.5 * hc * s;
                cum.push(total);
            }
            (edges, cum)
        })
    }

    /// Integral of T/m from 0 to t.
    fn tau_integral(&self, t: f64) -> f64 {
        let (edges, cum) = self.logmass_table();
        let k_max = edges.len() - 2;
        // searchsorted(edges, t, 'right') - 1, clipped
        let idx = edges.partition_point(|&e| e <= t);
        let k = (idx as isize - 1).clamp(0, k_max as isize) as usize;
        let dt = t - edges[k];
        let mut s = 0.0;
        for (gx, gw) in GL_X.iter().zip(GL_W.iter()) {
            s += self.eval_nomass(edges[k] + 0.5 * dt * (gx + 1.0)).jet.tau * gw;
        }
        cum[k] + 0.5 * dt * s
    }

    /// Everything at time t (seconds from the start of the plan). Mass and thrust in N if `mass`.
    pub fn eval(&self, t: f64, mass: bool) -> FlatPoint {
        let mut p = self.eval_nomass(t);
        if mass {
            let m = self.m0 * (-self.alpha * self.tau_integral(t)).exp();
            let j = &p.jet;
            let thrust_dot = m
                * (-self.alpha * j.tau * j.tau
                    + (j.a * j.a_dot + j.lvec.dot(&j.lvec_dot_perp)) / j.tau);
            p.mass = Some(MassPoint {
                m,
                thrust: m * j.tau,
                axial: m * j.a,
                lateral_world: m * j.lvec,
                thrust_dot,
            });
        }
        p
    }

    /// Mass at the end of the plan.
    pub fn final_mass(&self) -> f64 {
        self.m0 * (-self.alpha * self.tau_integral(self.tf)).exp()
    }
}

/// `np.linspace(a, b, n)`: a + k * step, with the last point exactly b.
pub fn linspace(a: f64, b: f64, n: usize) -> Vec<f64> {
    if n == 1 {
        return vec![a];
    }
    let step = (b - a) / (n - 1) as f64;
    (0..n)
        .map(|k| if k == n - 1 { b } else { a + k as f64 * step })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::VehicleModel;

    struct Lcg(u64);
    impl Lcg {
        fn uni(&mut self) -> f64 {
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }
        fn normal(&mut self, s: f64) -> f64 {
            let (a, b) = (self.uni().max(1e-300), self.uni());
            s * (-2.0 * a.ln()).sqrt() * (std::f64::consts::TAU * b).cos()
        }
        fn v3(&mut self, s: f64) -> Vector3<f64> {
            Vector3::new(self.normal(s), self.normal(s), self.normal(s))
        }
    }

    fn rand_point(r: &mut Lcg) -> [Vector3<f64>; 4] {
        let b = Vector3::new(r.normal(0.15), r.normal(0.15), 1.0);
        let u = (5.0 + 8.0 * r.uni()) * b.normalize();
        [u, r.v3(4.0), r.v3(8.0), r.v3(20.0)]
    }

    fn eps() -> f64 {
        VehicleModel::paper().eps_nominal()
    }

    /// Port of `test_flat_map_matches_finite_differences_of_the_body_axis`.
    #[test]
    fn flat_map_matches_finite_differences_of_the_body_axis() {
        let bs = Arc::new(SplineBasis::new(6));
        let mut r = Lcg(1);
        let c: Vec<Vector3<f64>> = (0..bs.n)
            .map(|j| {
                let mut v = r.v3(0.5);
                let z = 3.0 * j as f64 / (bs.n - 1) as f64;
                v.z += z * z;
                v
            })
            .collect();
        let tr = FlatTrajectory::new(c, 4.0, eps(), 80.0, VehicleModel::paper().alpha(), bs);
        let (t, h) = (1.3, 1e-4);
        let e = tr.eval(t, false).jet;
        let bm = tr.eval(t - h, false).jet;
        let bp = tr.eval(t + h, false).jet;
        assert!(((bp.b - bm.b) / (2.0 * h) - e.bd).amax() < 1e-6);
        assert!(((bp.b - 2.0 * e.b + bm.b) / (h * h) - e.bdd).amax() < 1e-4);
        assert!(((bp.bdd - bm.bdd) / (2.0 * h) - e.bddd).amax() < 1e-4);
    }

    /// Port of `test_centre_of_percussion_identity_with_flat_controls`: the rigid body driven by
    /// the flat map's thrust has the planned CG acceleration, angular acceleration and mass flow.
    #[test]
    fn centre_of_percussion_identity_with_flat_controls() {
        let mut r = Lcg(2);
        let eps = eps();
        let alpha = VehicleModel::paper().alpha();
        for _ in 0..50 {
            let [u, u1, u2, u3] = rand_point(&mut r);
            let m = 60.0 + 20.0 * r.uni();
            let l = 0.5 + 0.1 * r.uni();
            let jt = eps * m * l;
            let fm = flat_map(u, u1, u2, u3, eps);
            let b = fm.b;
            let x_ax = b.cross(&Vector3::new(0.3, 0.9, 0.1)).normalize();
            let rm = nalgebra::Matrix3::from_columns(&[x_ax, b.cross(&x_ax), b]);
            let w_world = b.cross(&fm.bd);
            let w_body = rm.transpose() * w_world;
            let tw = m * (fm.a * b + fm.lvec);
            let tb = rm.transpose() * tw;
            // dynamics.deriv: a = R T / m - g e3, tau = (L Ty, -L Tx, 0), wdot = (tau - w x J w) / J
            let acc = tw / m - G0 * E3;
            let jv = Vector3::new(jt, jt, 3.74);
            let tau = Vector3::new(l * tb.y, -l * tb.x, 0.0);
            let wdot = (tau - w_body.cross(&jv.component_mul(&w_body))).component_div(&jv);
            let mdot = -alpha * tb.norm();
            assert!((acc - (u - G0 * E3 - eps * fm.bdd)).amax() < 1e-9);
            let wdot_w = rm * wdot;
            assert!((wdot_w.cross(&b) + b.cross(&fm.bd).cross(&fm.bd) - fm.bdd).amax() < 1e-9);
            assert!((mdot + alpha * m * fm.tau).abs() < 1e-12);
        }
    }

    /// Port of `test_pointwise_bounds_used_by_the_restriction` (math/10, Lemma 4).
    #[test]
    fn pointwise_bounds_used_by_the_restriction() {
        let mut r = Lcg(3);
        let eps = eps();
        for _ in 0..4000 {
            let [u, u1, u2, u3] = rand_point(&mut r);
            let (rho, kap, k) = (r.normal(1.5), r.normal(3.0), r.normal(10.0));
            let fm = flat_map(u, u1, u2, u3, eps);
            let (f, b, p) = (fm.f, fm.b, u.z);
            let s = (b.x * b.x + b.y * b.y).sqrt() * (1.0 + 0.5 * r.uni());
            let lb = p * (0.5 + 0.5 * r.uni());
            let e1 = (u1 - rho * u).norm();
            let q = e1 * e1 / p;
            let g = (u2 - 2.0 * rho * u1 - kap * u - k * E3).norm() + s * k.abs() + q;
            assert!(f * fm.w2.sqrt() <= e1 + 1e-9);
            assert!(f * fm.w2 <= q + 1e-9);
            assert!(f * fm.pbdd.norm() <= g + 1e-9);
            let sig = (f + eps * q / lb).hypot(eps * g / lb);
            assert!(p <= fm.tau + 1e-12 && fm.tau <= sig + 1e-9);
            let phi = 4.0 + 10.0 * r.uni();
            assert!(2.0 * phi * p - phi * phi <= f * f + 1e-9);
        }
    }

    #[test]
    fn linspace_matches_numpy_endpoints() {
        let l = linspace(0.0, 8.19, 9);
        assert_eq!(l[0], 0.0);
        assert_eq!(l[8], 8.19);
        assert!((l[4] - 4.095).abs() < 1e-15);
    }
}
