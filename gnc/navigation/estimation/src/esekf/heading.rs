//! Magnetometer as a heading (yaw) sensor only.
//!
//! `update_mag` (sensors.rs) uses the full field direction, so a disturbed magnetometer (motor
//! currents, steel, a hard-iron offset) also pulls roll and pitch. Here the measured field is rotated
//! into the navigation frame with the current attitude, only its horizontal direction is kept, and
//! the innovation is the heading difference to the reference field's horizontal direction.
//!
//! Model, with R the attitude matrix, phi = R dtheta the attitude error in navigation axes and
//! m = m_ref, h^2 = m_x^2 + m_y^2:
//!   R m_body = m - phi x m (to first order)
//!   y = heading(R m_body) - heading(m), wrapped to [-pi, pi]
//!     = m_z (m_x phi_x + m_y phi_y) / h^2 - phi_z
//! Tilt error leaks into heading at first order through the vertical field: where the field dips
//! steeply (m_z / h is about 2 at the default site) a 3 degree tilt error looks like 6 degrees of
//! heading. H carries that term, so the innovation variance and the covariance account for it. The
//! gain is then restricted to rotation about the vertical and the gyro bias (a consider, or Schmidt,
//! update), so the magnetometer still never tilts the estimate.
use crate::*;

/// Heading (rad, counter-clockwise from navigation +x) of the horizontal part of v.
/// None if v has (almost) no horizontal component, e.g. at the magnetic poles.
pub fn horizontal_heading(v: &V3) -> Option<f64> {
    let h = (v.x * v.x + v.y * v.y).sqrt();
    if !(h > 1e-12 * (1.0 + v.norm())) || !h.is_finite() {
        return None;
    }
    Some(v.y.atan2(v.x))
}

/// H for the heading update against the reference field `m_ref`: 1 x 15, attitude columns only.
/// `m_ref` must have a horizontal component.
pub fn heading_jacobian(x: &Nominal, m_ref: &V3) -> Mat<1, 15> {
    let h2 = m_ref.x * m_ref.x + m_ref.y * m_ref.y;
    let d_phi = V3::new(m_ref.z * m_ref.x / h2, m_ref.z * m_ref.y / h2, -1.0);
    let d_theta = quat_to_rot(&x.q).transpose() * d_phi;
    let mut h = Mat::<1, 15>::zeros();
    for j in 0..3 {
        h[(0, 6 + j)] = d_theta[j];
    }
    h
}

/// Wrap an angle to [-pi, pi].
pub fn wrap_angle(a: f64) -> f64 {
    let mut a = a % TAU;
    if a > PI {
        a -= TAU;
    } else if a < -PI {
        a += TAU;
    }
    a
}

impl Esekf {
    /// Magnetometer reading `m_meas` (body axes, any unit) used for heading only, against the
    /// navigation-frame reference field `m_ref` (any unit). `sigma_heading` is the heading standard
    /// deviation in radians (field noise and disturbance divided by the horizontal field strength).
    /// Returns false, changing nothing but `rejected`, for a non-finite or zero reading, a reading or
    /// reference with no horizontal component, or an outlier by the 1-DOF gate.
    pub fn update_mag_heading(&mut self, m_meas: &V3, m_ref: &V3, sigma_heading: f64) -> bool {
        self.last_nis = None;
        if !(sigma_heading > 0.0) || !sigma_heading.is_finite() {
            return false;
        }
        if !m_meas.iter().all(|v| v.is_finite()) {
            self.rejected += 1;
            return false;
        }
        let (Some(measured), Some(reference)) = (horizontal_heading(&(self.x.q * m_meas)), horizontal_heading(m_ref))
        else {
            self.rejected += 1;
            return false;
        };
        let y = wrap_angle(measured - reference);
        let h = heading_jacobian(&self.x, m_ref);
        let r = sigma_heading * sigma_heading;
        let pht = self.p * h.transpose();
        let s = (h * pht)[(0, 0)] + r;
        self.last_nis = Some(y * y / s);
        if !(y * y <= GATE_1DOF * s) {
            self.rejected += 1;
            return false;
        }
        // Optimal gain, kept only for rotation about the vertical and the gyro bias.
        let optimal = pht / s;
        let up = self.x.q.inverse() * V3::z();
        let mut k = Mat::<15, 1>::zeros();
        k.fixed_rows_mut::<3>(6).copy_from(&(up * up.dot(&sub3(&optimal, 6))));
        k.fixed_rows_mut::<3>(12).copy_from(&sub3(&optimal, 12));
        // The Joseph form is the covariance for any gain, not just the optimal one.
        let dx = k * y;
        let ikh = Mat::<15, 15>::identity() - k * h;
        let p = ikh * self.p * ikh.transpose() + k * k.transpose() * r;
        self.x = inject(&self.x, &dx);
        let g = reset_jacobian(&sub3(&dx, 6));
        self.p = symmetrized(&(g * p * g.transpose()));
        true
    }
}
