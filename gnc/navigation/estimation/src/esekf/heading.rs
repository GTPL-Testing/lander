//! Magnetometer as a heading (yaw) sensor only.
//!
//! `update_mag` (sensors.rs) uses the full field direction, so a disturbed magnetometer (motor
//! currents, steel, a hard-iron offset) also pulls roll and pitch. Here the measured field is rotated
//! into the navigation frame with the current attitude, only its horizontal direction is kept, and
//! the innovation is the heading difference to the reference field's horizontal direction.
//!
//! Model, with R the attitude matrix and phi = R dtheta the attitude error in navigation axes:
//!   R m_body = Exp(-phi) m_ref, so heading(R m_body) = heading(m_ref) - phi_z (to first order)
//!   y = heading(R m_body) - heading(m_ref), wrapped to [-pi, pi]
//!   H = -e_z^T R in the attitude columns, zero elsewhere.
//! Tilt errors only enter at second order, so this update does not correct roll or pitch.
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

/// H for the heading update: 1 x 15, -e_z^T R in the attitude columns.
pub fn heading_jacobian(x: &Nominal) -> Mat<1, 15> {
    let r = quat_to_rot(&x.q);
    let mut h = Mat::<1, 15>::zeros();
    for j in 0..3 {
        h[(0, 6 + j)] = -r[(2, j)];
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
        let y = Vector::<1>::new(wrap_angle(measured - reference));
        let h = heading_jacobian(&self.x);
        self.update(&y, &h, &Mat::<1, 1>::new(sigma_heading * sigma_heading), GATE_1DOF)
    }
}
