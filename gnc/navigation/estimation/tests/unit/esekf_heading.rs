// Tests for src/esekf/heading.rs and the dt-scaled process noise (src/errprop/continuous.rs).
#![allow(unused_imports, dead_code)]
use crate::support::*;
use Estimation::*;

fn filter(q: Quat) -> Esekf {
    let x = Nominal { p: V3::zeros(), v: V3::zeros(), q, ab: V3::zeros(), wb: V3::zeros() };
    Esekf::new(x, diag([1.0, 1.0, 1.0, 0.25, 0.25, 0.25, 0.01, 0.01, 0.01, 0.04, 0.04, 0.04, 1e-3, 1e-3, 1e-3]), ImuSpec::vn200(200.0))
}

fn heading_prediction(x: &Nominal, m_body: &V3) -> f64 {
    horizontal_heading(&(x.q * m_body)).unwrap()
}

pub fn run() {
    test("H matches finite differences for every attitude error axis", || {
        let f = filter(quat_exp(&V3::new(0.1, -0.2, 0.7)));
        let m_body = f.x.q.inverse() * mag_field_enu();
        let h = heading_jacobian(&f.x, &mag_field_enu());
        for j in (0..6).chain(9..15) {
            assert_close(h[(0, j)], 0.0, 0.0, "only attitude columns are nonzero");
        }
        // The measurement is the heading of R_true m_body as seen through the estimate: a true-state
        // error +delta makes the estimate's rotation of the same reading turn by -delta.
        let eps = 1e-6;
        for axis in [V3::x(), V3::y(), V3::z()] {
            let body = f.x.q.inverse() * axis;
            let mut d = Vector::<15>::zeros();
            d.fixed_rows_mut::<3>(6).copy_from(&(body * eps));
            let plus = heading_prediction(&inject(&f.x, &(-d)), &m_body);
            let minus = heading_prediction(&inject(&f.x, &d), &m_body);
            let num = wrap_angle(plus - minus) / (2.0 * eps);
            let model = (h.fixed_view::<1, 3>(0, 6) * body)[(0, 0)];
            assert_close(model, num, 1e-6, "dh/d(attitude error)");
        }
        let yaw = (h.fixed_view::<1, 3>(0, 6) * (f.x.q.inverse() * V3::z()))[(0, 0)];
        assert_close(yaw, -1.0, 1e-12, "a yaw error maps one to one onto heading");
    });
    test("a tilt error does not become false heading confidence", || {
        // Level in truth; the estimate is tilted 3 degrees about north, which reads as about
        // 6 degrees of heading. However many samples arrive, that is one error, not many.
        let m_body = mag_field_enu();
        let mut f = filter(quat_exp(&V3::new(0.0, 3f64.to_radians(), 0.0)));
        for _ in 0..500 {
            f.update_mag_heading(&m_body, &mag_field_enu(), 0.02);
        }
        let yaw_error = heading_prediction(&f.x, &V3::x()).abs();
        let up = f.x.q.inverse() * V3::z();
        let yaw_sigma = (up.transpose() * f.p.fixed_view::<3, 3>(6, 6) * up)[(0, 0)].sqrt();
        assert!(yaw_error < 3.0 * yaw_sigma, "heading error {yaw_error} rad but the filter claims {yaw_sigma} rad");
    });
    test("a 10 degree yaw error is corrected; roll and pitch are left alone", || {
        let truth = quat_exp(&V3::new(0.05, -0.03, 0.4));
        let m_body = truth.inverse() * mag_field_enu();
        let mut f = filter(quat_exp(&V3::new(0.0, 0.0, 10f64.to_radians())) * truth);
        // Tilt known to 0.06 degrees, heading to 6 degrees.
        let r = quat_to_rot(&f.x.q);
        set_block3(&mut f.p, 6, 6, &(r.transpose() * M3::from_diagonal(&V3::new(1e-6, 1e-6, 0.01)) * r));
        let before_tilt = (f.x.q * V3::z()).z;
        for _ in 0..20 {
            assert!(f.update_mag_heading(&m_body, &mag_field_enu(), 0.01));
        }
        let yaw_error = wrap_angle(heading_prediction(&f.x, &m_body) - horizontal_heading(&mag_field_enu()).unwrap());
        assert_close(yaw_error, 0.0, 1e-3, "heading error after updates");
        assert_close((f.x.q * V3::z()).z, before_tilt, 1e-4, "tilt is not changed by the heading update");
        assert!(is_spd(&f.p), "P must stay symmetric positive definite");
    });
    test("NaN, zero and vertical readings are rejected and change nothing", || {
        let mut f = filter(Quat::identity());
        let (x0, p0) = (f.x, f.p);
        assert!(!f.update_mag_heading(&V3::new(f64::NAN, 0.0, 0.0), &mag_field_enu(), 0.01));
        assert!(!f.update_mag_heading(&V3::zeros(), &mag_field_enu(), 0.01));
        assert!(!f.update_mag_heading(&V3::new(0.0, 0.0, -1.0), &mag_field_enu(), 0.01));
        assert_eq!(f.rejected, 3);
        assert!(f.x == x0 && f.p == p0);
    });
    test("dt-scaled Q: two half steps add the same noise as one full step", || {
        let d = ImuDensities::vn200();
        let q1 = d.process_noise(0.01);
        let q2 = d.process_noise(0.005) * 2.0;
        assert!((q1 - q2).amax() < 1e-20);
        assert_close(q1[(3, 3)], d.accel_noise_density * d.accel_noise_density * 0.01, 1e-20, "velocity block");
        // At the nominal rate the density model agrees with the per-sample ImuSpec model.
        let spec = ImuSpec::vn200(200.0);
        assert!((process_noise(&spec, 0.005) - d.process_noise(0.005)).amax() < 1e-18);
    });
    test("predict_with_noise matches predict for the same Q and refuses bad input", || {
        let mut a = filter(quat_exp(&V3::new(0.1, 0.0, 0.2)));
        let mut b = filter(quat_exp(&V3::new(0.1, 0.0, 0.2)));
        let (am, wm) = (V3::new(0.1, 0.2, 9.8), V3::new(0.01, -0.02, 0.03));
        assert!(a.predict(&am, &wm, 0.005));
        assert!(b.predict_with_noise(&am, &wm, 0.005, &process_noise(&b.spec, 0.005)));
        assert!(a.x == b.x && (a.p - b.p).amax() < 1e-15);
        let (x0, p0) = (b.x, b.p);
        assert!(!b.predict_with_noise(&am, &wm, 0.0, &process_noise(&b.spec, 0.005)));
        assert!(!b.predict_with_noise(&am, &wm, 0.005, &(process_noise(&b.spec, 0.005) * f64::NAN)));
        assert!(b.x == x0 && b.p == p0);
    });
}
