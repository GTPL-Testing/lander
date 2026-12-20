//! Tests of the generic ES-EKF update (Joseph form, reset Jacobian, singular-S handling), run
//! through the `RocketState` model, plus a static-attitude convergence check and a replay of the
//! recorded `src/testing/flight_data.csv` fixture.

use super::filter::{ErrorStateKalmanFilter, UpdateOutcome};
use super::model::ESEKFModel;
use crate::models::full_state_esekf::RocketState;
use nalgebra::{Quaternion, UnitQuaternion, Vector3};
use ndarray::{array, Array1, Array2};

fn state_with_attitude(q: &UnitQuaternion<f64>) -> Array1<f64> {
    let mut s = Array1::<f64>::zeros(16);
    s[6] = q.w;
    s[7] = q.i;
    s[8] = q.j;
    s[9] = q.k;
    s
}

fn attitude_of(s: &Array1<f64>) -> UnitQuaternion<f64> {
    UnitQuaternion::from_quaternion(Quaternion::new(s[6], s[7], s[8], s[9]))
}

fn max_asymmetry(p: &Array2<f64>) -> f64 {
    let n = p.nrows();
    let mut m = 0.0f64;
    for i in 0..n {
        for j in 0..n {
            m = m.max((p[[i, j]] - p[[j, i]]).abs());
        }
    }
    m
}

fn min_eigenvalue(p: &Array2<f64>) -> f64 {
    let m = nalgebra::DMatrix::from_fn(p.nrows(), p.ncols(), |i, j| p[[i, j]]);
    nalgebra::SymmetricEigen::new(m).eigenvalues.iter().cloned().fold(f64::INFINITY, f64::min)
}

fn new_filter(initial: Array1<f64>) -> ErrorStateKalmanFilter<RocketState> {
    ErrorStateKalmanFilter::new(
        initial,
        RocketState::initial_covariance(),
        RocketState::process_noise(0.01),
        RocketState,
    )
}

/// Mag noise used in the fixture replay: 14 nT/sqrt(Hz) sampled at 300 Hz (see esekf_test.rs).
fn r_mag() -> Array2<f64> {
    Array2::<f64>::eye(3) * (2.4e-7_f64).powi(2)
}

#[test]
fn covariance_is_exactly_symmetric_and_psd_after_mixed_updates() {
    let mut ekf = new_filter(state_with_attitude(&UnitQuaternion::from_euler_angles(0.05, -0.03, 0.4)));
    let m_w = RocketState::mag_world();
    let imu = [0.2, -0.1, 9.85, 0.05, -0.02, 0.03];
    let r_pos = Array2::<f64>::eye(3) * 0.04;

    for k in 0..2000 {
        assert!(ekf.predict(&imu, 0.01));
        // Mag every step (tiny R: the case where the short form loses symmetry fastest),
        // position every 10 steps.
        let pred = RocketState::mag_prediction(&ekf.nominal_state, &m_w);
        let h = RocketState::mag_jacobian(&ekf.nominal_state, &m_w);
        let z = array![m_w.x, m_w.y, m_w.z];
        assert!(matches!(ekf.update_with(&z, &pred, &h, &r_mag()), UpdateOutcome::Fused { .. }));
        if k % 10 == 0 {
            assert!(matches!(ekf.update(&array![0.0, 0.0, 0.0], &r_pos), UpdateOutcome::Fused { .. }));
        }
        let p = &ekf.error_covariance;
        assert_eq!(max_asymmetry(p), 0.0, "P not symmetric at step {k}");
    }
    let min_eig = min_eigenvalue(&ekf.error_covariance);
    assert!(min_eig > 0.0, "P lost positive definiteness: min eigenvalue {min_eig}");
}

#[test]
fn singular_innovation_covariance_skips_update_and_leaves_p_unchanged() {
    let mut ekf = new_filter(state_with_attitude(&UnitQuaternion::identity()));
    ekf.predict(&[0.0, 0.0, 9.81, 0.0, 0.0, 0.0], 0.01);
    let p_before = ekf.error_covariance.clone();
    let x_before = ekf.nominal_state.clone();

    // H = 0 and R = 0 give S = 0: not positive definite.
    let h = Array2::<f64>::zeros((3, 15));
    let r = Array2::<f64>::zeros((3, 3));
    let outcome = ekf.update_with(&array![1.0, 2.0, 3.0], &array![0.0, 0.0, 0.0], &h, &r);
    assert_eq!(outcome, UpdateOutcome::RejectedSingular);
    assert_eq!(ekf.error_covariance, p_before, "P changed on a skipped update");
    assert_eq!(ekf.nominal_state, x_before, "state changed on a skipped update");

    // An indefinite R (negative variance) must also be refused rather than fused.
    let r_bad = Array2::<f64>::eye(3) * -1.0;
    let outcome = ekf.update(&array![0.0, 0.0, 0.0], &r_bad);
    assert_eq!(outcome, UpdateOutcome::RejectedSingular);
    assert_eq!(ekf.error_covariance, p_before);
}

#[test]
fn rocket_state_reset_jacobian_is_identity_except_attitude_block() {
    let mut dx = Array1::<f64>::zeros(15);
    for i in 0..15 {
        dx[i] = 0.01 * (i as f64 + 1.0);
    }
    let x = state_with_attitude(&UnitQuaternion::identity());
    let g = RocketState.reset_jacobian(&x, &dx).expect("RocketState provides G");
    let (a, b, c) = (dx[6] / 2.0, dx[7] / 2.0, dx[8] / 2.0);
    // I - skew(dtheta / 2)
    let att = [[1.0, c, -b], [-c, 1.0, a], [b, -a, 1.0]];
    for i in 0..15 {
        for j in 0..15 {
            let expected = if (6..9).contains(&i) && (6..9).contains(&j) {
                att[i - 6][j - 6]
            } else if i == j {
                1.0
            } else {
                0.0
            };
            assert!((g[[i, j]] - expected).abs() < 1e-15, "G[{i},{j}] = {} expected {expected}", g[[i, j]]);
        }
    }
}

#[test]
fn update_applies_joseph_form_then_reset_jacobian() {
    // Start with a yaw error so the mag update injects a non-trivial dtheta.
    let mut ekf = new_filter(state_with_attitude(&UnitQuaternion::from_euler_angles(0.0, 0.0, 0.2)));
    let m_w = RocketState::mag_world();
    let z = array![m_w.x, m_w.y, m_w.z];
    let pred = RocketState::mag_prediction(&ekf.nominal_state, &m_w);
    let h = RocketState::mag_jacobian(&ekf.nominal_state, &m_w);
    let r = Array2::<f64>::eye(3) * (1.0e-6_f64).powi(2);

    // Reference computation with a plain matrix inverse.
    let p = ekf.error_covariance.clone();
    let s = h.dot(&p).dot(&h.t()) + &r;
    let s_inv = {
        let m = nalgebra::DMatrix::from_fn(3, 3, |i, j| s[[i, j]]).try_inverse().unwrap();
        Array2::from_shape_fn((3, 3), |(i, j)| m[(i, j)])
    };
    let k = p.dot(&h.t()).dot(&s_inv);
    let dx = k.dot(&(&z - &pred));
    let ikh = Array2::<f64>::eye(15) - k.dot(&h);
    let joseph = ikh.dot(&p).dot(&ikh.t()) + k.dot(&r).dot(&k.t());
    let g = RocketState.reset_jacobian(&ekf.nominal_state, &dx).unwrap();
    let expected = g.dot(&joseph).dot(&g.t());
    let expected = (&expected + &expected.t()) * 0.5;

    assert!(dx.slice(ndarray::s![6..9]).iter().map(|v| v.abs()).fold(0.0, f64::max) > 1e-3,
        "test needs a non-trivial attitude correction");
    assert!(matches!(ekf.update_with(&z, &pred, &h, &r), UpdateOutcome::Fused { .. }));

    let scale = expected.iter().map(|v| v.abs()).fold(0.0, f64::max);
    let mut max_err = 0.0f64;
    let mut max_err_no_reset = 0.0f64;
    for i in 0..15 {
        for j in 0..15 {
            max_err = max_err.max((ekf.error_covariance[[i, j]] - expected[[i, j]]).abs());
            max_err_no_reset = max_err_no_reset.max((ekf.error_covariance[[i, j]] - joseph[[i, j]]).abs());
        }
    }
    assert!(max_err < 1e-12 * scale, "P differs from G * Joseph * G^T by {max_err}");
    // ...and the reset really changed something (so the test would catch it being dropped).
    assert!(max_err_no_reset > 1e3 * max_err.max(1e-18), "reset Jacobian had no effect");
}

#[test]
fn static_attitude_converges_from_initial_error() {
    // Vehicle at rest with a fixed attitude; the filter starts 5 deg off on every axis.
    // Accelerometer (through the position updates) fixes roll/pitch, the magnetometer yaw.
    let truth = UnitQuaternion::from_euler_angles(0.1, -0.05, 0.6);
    let m_w = RocketState::mag_world();
    let accel_b = truth.inverse_transform_vector(&Vector3::new(0.0, 0.0, 9.81));
    let mag_b = truth.inverse_transform_vector(&m_w);
    let imu = [accel_b.x, accel_b.y, accel_b.z, 0.0, 0.0, 0.0];

    let off = UnitQuaternion::from_euler_angles(5f64.to_radians(), -5f64.to_radians(), 5f64.to_radians());
    let mut ekf = new_filter(state_with_attitude(&(truth * off)));
    let r_pos = Array2::<f64>::eye(3) * 0.01;

    let initial_err = (attitude_of(&ekf.nominal_state).inverse() * truth).angle();
    for k in 0..3000 {
        ekf.predict(&imu, 0.01);
        let pred = RocketState::mag_prediction(&ekf.nominal_state, &m_w);
        let h = RocketState::mag_jacobian(&ekf.nominal_state, &m_w);
        ekf.update_with(&array![mag_b.x, mag_b.y, mag_b.z], &pred, &h, &r_mag());
        if k % 10 == 0 {
            ekf.update(&array![0.0, 0.0, 0.0], &r_pos);
        }
    }
    let err = (attitude_of(&ekf.nominal_state).inverse() * truth).angle();
    assert!(
        err < 0.1f64.to_radians(),
        "attitude did not converge: {:.3} deg (started at {:.3} deg)",
        err.to_degrees(),
        initial_err.to_degrees()
    );
}

/// One row of flight_data.csv: time, accel xyz, gyro xyz, mag xyz, reference q (x, y, z, w).
fn load_fixture() -> Vec<[f64; 14]> {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/src/testing/flight_data.csv");
    let text = std::fs::read_to_string(path).expect("read flight_data.csv");
    text.lines()
        .skip(1)
        .filter(|l| !l.trim().is_empty())
        .map(|l| {
            let mut row = [0.0; 14];
            for (dst, v) in row.iter_mut().zip(l.split(',')) {
                *dst = v.trim().parse().expect("numeric field");
            }
            row
        })
        .collect()
}

#[test]
fn flight_data_replay_tracks_reference_attitude() {
    // Replay the recorded IMU + magnetometer through the filter, starting with a 3 deg attitude
    // error, and compare against the fixture's reference attitude.
    let rows = load_fixture();
    let ref_q = |r: &[f64; 14]| UnitQuaternion::from_quaternion(Quaternion::new(r[13], r[10], r[11], r[12]));

    let off = UnitQuaternion::from_euler_angles(3f64.to_radians(), -3f64.to_radians(), 0.0);
    let mut ekf = new_filter(state_with_attitude(&(ref_q(&rows[0]) * off)));
    let m_w = RocketState::mag_world();

    let mut prev_t = rows[0][0];
    let mut errs = Vec::with_capacity(rows.len());
    for r in &rows {
        let dt = if r[0] > prev_t { r[0] - prev_t } else { 0.01 };
        prev_t = r[0];
        assert!(ekf.predict(&[r[1], r[2], r[3], r[4], r[5], r[6]], dt));
        if r[7..10].iter().any(|v| v.abs() > 1e-12) {
            let pred = RocketState::mag_prediction(&ekf.nominal_state, &m_w);
            let h = RocketState::mag_jacobian(&ekf.nominal_state, &m_w);
            ekf.update_with(&array![r[7], r[8], r[9]], &pred, &h, &r_mag());
        }
        assert!(ekf.nominal_state.iter().all(|v| v.is_finite()));
        assert_eq!(max_asymmetry(&ekf.error_covariance), 0.0);
        errs.push((attitude_of(&ekf.nominal_state).inverse() * ref_q(r)).angle().to_degrees());
    }

    let tail = &errs[errs.len() / 2..];
    let tail_max = tail.iter().cloned().fold(0.0, f64::max);
    let first = errs[0];
    eprintln!("replay attitude error: first {first:.3} deg, second-half max {tail_max:.3} deg");
    assert!(tail_max < 2.0, "attitude error in the second half of the replay reached {tail_max:.3} deg");
    assert!(min_eigenvalue(&ekf.error_covariance) > 0.0);
}
