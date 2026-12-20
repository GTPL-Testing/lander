//! Clamped uniform quintic B-spline on [0, 1] and the Bezier control polygons of its derivatives
//! (`flat.SplineBasis`).
//!
//! The convex program imposes its limits on the cubic control tuples `ctrl[d]` of the derivatives
//! d = 2..5; by the convex-hull property of Bernstein polynomials those limits then hold at every
//! instant of every span, not only at nodes.

use nalgebra::{DMatrix, DVector};

/// Spline degree. Quintic: y is C^4, so gimbal angle and throttle are continuous.
pub const DEG: usize = 5;

/// Spline basis with `s` spans and `n = s + 5` coefficients. Built once per span count.
#[derive(Debug, Clone)]
pub struct SplineBasis {
    pub s: usize,
    pub n: usize,
    pub knots: Vec<f64>,
    /// `bez[d][span]`: (6 - d) x n matrix of the Bezier control points of the d-th derivative
    /// (normalised time) on that span.
    pub bez: Vec<Vec<DMatrix<f64>>>,
    /// `ctrl[d - 2]` for d = 2..5: the same polygons degree-elevated to cubic, stacked span by
    /// span, (4 s) x n.
    pub ctrl: Vec<DMatrix<f64>>,
}

fn binom(n: usize, k: usize) -> f64 {
    let mut r = 1.0;
    for i in 0..k {
        r = r * (n - i) as f64 / (i + 1) as f64;
    }
    r
}

/// Bernstein basis of degree q at x: q + 1 values.
pub fn bernstein(q: usize, x: f64) -> Vec<f64> {
    (0..=q)
        .map(|j| binom(q, j) * x.powi(j as i32) * (1.0 - x).powi((q - j) as i32))
        .collect()
}

/// Degree-elevation matrix for Bezier control points, degree q to `to`: (to + 1) x (q + 1).
fn elevate(q: usize, to: usize) -> DMatrix<f64> {
    let mut m = DMatrix::<f64>::identity(q + 1, q + 1);
    for d in q..to {
        let mut e = DMatrix::<f64>::zeros(d + 2, d + 1);
        for i in 0..(d + 2) {
            if i > 0 {
                e[(i, i - 1)] = i as f64 / (d + 1) as f64;
            }
            if i < d + 1 {
                e[(i, i)] = 1.0 - i as f64 / (d + 1) as f64;
            }
        }
        m = e * m;
    }
    m
}

impl SplineBasis {
    pub fn new(s: usize) -> Self {
        assert!(s >= 1, "a spline needs at least one span");
        let n = s + DEG;
        let mut knots = vec![0.0; DEG];
        // np.linspace(0, 1, s + 1): k * (1 / s), last point exactly 1
        let step = 1.0 / s as f64;
        for k in 0..=s {
            knots.push(if k == s { 1.0 } else { k as f64 * step });
        }
        knots.extend(std::iter::repeat_n(1.0, DEG));
        let mut basis = Self {
            s,
            n,
            knots,
            bez: Vec::new(),
            ctrl: Vec::new(),
        };
        let h = 1.0 / s as f64;
        for d in 0..=DEG {
            let q = DEG - d;
            let xl: Vec<f64> = (0..=q).map(|j| (j as f64 + 0.5) / (q + 1) as f64).collect();
            let vb = DMatrix::from_fn(q + 1, q + 1, |i, j| bernstein(q, xl[i])[j]);
            let lu = vb.lu();
            let mut per_span = Vec::with_capacity(s);
            for sp in 0..s {
                let e = DMatrix::from_fn(q + 1, n, |i, j| {
                    basis.design_value(sp as f64 * h + xl[i] * h, d, j)
                });
                per_span.push(
                    lu.solve(&e)
                        .expect("Bernstein collocation matrix is invertible"),
                );
            }
            basis.bez.push(per_span);
        }
        for d in 2..=DEG {
            let el = elevate(DEG - d, 3);
            let mut m = DMatrix::<f64>::zeros(4 * s, n);
            for sp in 0..s {
                let blk = &el * &basis.bez[d][sp];
                m.view_mut((4 * sp, 0), (4, n)).copy_from(&blk);
            }
            basis.ctrl.push(m);
        }
        basis
    }

    /// Cubic control tuples of the d-th derivative, d in 2..=5.
    pub fn ctrl(&self, d: usize) -> &DMatrix<f64> {
        &self.ctrl[d - 2]
    }

    fn find_span(&self, x: f64) -> usize {
        let (p, n) = (DEG, self.n);
        if x >= self.knots[n] {
            return n - 1;
        }
        if x <= self.knots[p] {
            return p;
        }
        let (mut lo, mut hi) = (p, n);
        while hi - lo > 1 {
            let mid = (lo + hi) / 2;
            if x < self.knots[mid] {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        lo
    }

    /// Derivatives 0..=5 of the six basis functions that are nonzero at x (clipped to [0, 1]).
    /// Returns the index of the first one and `ders[k][j]` = k-th derivative of N_{first + j}.
    /// (Piegl and Tiller, The NURBS Book, algorithm A2.3.)
    pub fn ders(&self, x: f64) -> (usize, [[f64; DEG + 1]; DEG + 1]) {
        const P: usize = DEG;
        let u = x.clamp(0.0, 1.0);
        let i = self.find_span(u);
        let kn = &self.knots;
        let mut ndu = [[0.0f64; P + 1]; P + 1];
        let mut left = [0.0f64; P + 1];
        let mut right = [0.0f64; P + 1];
        ndu[0][0] = 1.0;
        for j in 1..=P {
            left[j] = u - kn[i + 1 - j];
            right[j] = kn[i + j] - u;
            let mut saved = 0.0;
            for r in 0..j {
                ndu[j][r] = right[r + 1] + left[j - r];
                let temp = ndu[r][j - 1] / ndu[j][r];
                ndu[r][j] = saved + right[r + 1] * temp;
                saved = left[j - r] * temp;
            }
            ndu[j][j] = saved;
        }
        let mut ders = [[0.0f64; P + 1]; P + 1];
        for j in 0..=P {
            ders[0][j] = ndu[j][P];
        }
        let mut a = [[0.0f64; P + 1]; 2];
        for r in 0..=P {
            let (mut s1, mut s2) = (0usize, 1usize);
            a[0][0] = 1.0;
            for k in 1..=P {
                let mut d = 0.0;
                let rk = r as isize - k as isize;
                let pk = P - k;
                if r >= k {
                    let rk = rk as usize;
                    a[s2][0] = a[s1][0] / ndu[pk + 1][rk];
                    d = a[s2][0] * ndu[rk][pk];
                }
                let j1: usize = if rk >= -1 { 1 } else { (-rk) as usize };
                let j2: usize = if r as isize - 1 <= pk as isize {
                    k - 1
                } else {
                    P - r
                };
                let mut j = j1;
                while j <= j2 {
                    let idx = (rk + j as isize) as usize;
                    a[s2][j] = (a[s1][j] - a[s1][j - 1]) / ndu[pk + 1][idx];
                    d += a[s2][j] * ndu[idx][pk];
                    j += 1;
                }
                if r <= pk {
                    a[s2][k] = -a[s1][k - 1] / ndu[pk + 1][r];
                    d += a[s2][k] * ndu[r][pk];
                }
                ders[k][r] = d;
                std::mem::swap(&mut s1, &mut s2);
            }
        }
        let mut fac = P as f64;
        for k in 1..=P {
            for j in 0..=P {
                ders[k][j] *= fac;
            }
            fac *= (P - k) as f64;
        }
        (i - P, ders)
    }

    /// d-th derivative (normalised time) of basis function `j` at x.
    fn design_value(&self, x: f64, d: usize, j: usize) -> f64 {
        let (first, ders) = self.ders(x);
        if j >= first && j <= first + DEG {
            ders[d][j - first]
        } else {
            0.0
        }
    }

    /// Row of the design matrix: d-th derivative (normalised time) of every basis function at x.
    pub fn design_row(&self, x: f64, d: usize) -> DVector<f64> {
        let (first, ders) = self.ders(x);
        let mut row = DVector::zeros(self.n);
        for j in 0..=DEG {
            row[first + j] = ders[d][j];
        }
        row
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Port of `test_bezier_control_polygons_reproduce_every_derivative`.
    #[test]
    fn bezier_control_polygons_reproduce_every_derivative() {
        let s = 7;
        let bs = SplineBasis::new(s);
        // deterministic pseudo-random coefficients
        let mut seed = 12345u64;
        let mut rnd = || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((seed >> 11) as f64 / (1u64 << 53) as f64) * 2.0 - 1.0
        };
        let c = DVector::from_fn(bs.n, |_, _| rnd());
        for sp in 0..s {
            for _ in 0..5 {
                let xl = 0.5 * (rnd() + 1.0);
                let x = (sp as f64 + xl) / s as f64;
                for d in 0..=DEG {
                    let direct = bs.design_row(x, d).dot(&c);
                    let bz = &bs.bez[d][sp] * &c;
                    let bern = bernstein(DEG - d, xl);
                    let via: f64 = bern.iter().zip(bz.iter()).map(|(a, b)| a * b).sum();
                    let tol = 1e-6 * (s as f64).powi(d as i32);
                    assert!(
                        (via - direct).abs() < tol,
                        "bez d={d} span={sp}: {via} vs {direct}"
                    );
                    if d >= 2 {
                        let cc = bs.ctrl(d).rows(4 * sp, 4) * &c;
                        let b3 = bernstein(3, xl);
                        let via3: f64 = b3.iter().zip(cc.iter()).map(|(a, b)| a * b).sum();
                        assert!((via3 - direct).abs() < tol, "ctrl d={d} span={sp}");
                    }
                }
            }
        }
    }

    #[test]
    fn partition_of_unity_and_end_interpolation() {
        let bs = SplineBasis::new(16);
        for k in 0..=100 {
            let x = k as f64 / 100.0;
            let r0 = bs.design_row(x, 0);
            assert!((r0.sum() - 1.0).abs() < 1e-12);
            for d in 1..=DEG {
                assert!(bs.design_row(x, d).sum().abs() < 1e-6 * 16f64.powi(d as i32));
            }
        }
        assert!((bs.design_row(0.0, 0)[0] - 1.0).abs() < 1e-14);
        assert!((bs.design_row(1.0, 0)[bs.n - 1] - 1.0).abs() < 1e-14);
    }

    #[test]
    fn derivatives_match_finite_differences() {
        let bs = SplineBasis::new(5);
        let h = 1e-6;
        for &x in &[0.13, 0.41, 0.5, 0.77] {
            for d in 0..DEG {
                let fd = (bs.design_row(x + h, d) - bs.design_row(x - h, d)) / (2.0 * h);
                let an = bs.design_row(x, d + 1);
                assert!(
                    (fd - an).amax() < 1e-4 * 5f64.powi(d as i32 + 1),
                    "d={d} x={x}"
                );
            }
        }
    }
}
