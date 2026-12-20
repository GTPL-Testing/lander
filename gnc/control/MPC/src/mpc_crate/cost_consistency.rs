// The QP must be the Gauss-Newton model of J / 2 for the nonlinear merit J used by the line
// search. These tests check that directly against finite differences of J.
use super::*;
use ndarray::array;

const MASS: f64 = 80.0;
const DT: f64 = 0.2;

fn initial_state() -> Array1<f64> {
    let mut x = Array1::zeros(13);
    x[2] = 8.0;
    x[6] = 1.0;
    x
}

fn plant() -> PlantModel {
    PlantModel::full_scale(MASS, &Array2::from_diag(&array![63.6, 63.6, 3.7]))
}

fn bounds() -> (Array1<f64>, Array1<f64>) {
    let angle = 15.0_f64.to_radians();
    (array![-angle, -angle, 300.0], array![angle, angle, 1200.0])
}

fn shifted(u: &[Array1<f64>], d: &Array1<f64>, step: f64) -> Vec<Array1<f64>> {
    u.iter()
        .enumerate()
        .map(|(k, value)| value + step * &d.slice(s![3 * k..3 * (k + 1)]))
        .collect()
}

fn close(actual: f64, expected: f64, tolerance: f64) {
    assert!((actual - expected).abs() <= tolerance,
            "actual={actual:.10e}, expected={expected:.10e}, tolerance={tolerance:.2e}");
}

/// QP model (H, g) and the pieces needed to evaluate J at the same nominal.
fn model(x0: &Array1<f64>, u: &[Array1<f64>], reference: &[Array1<f64>], q: &Array2<f64>, r: &Array2<f64>, qn: &Array2<f64>, p: &PlantModel)
    -> (Array2<f64>, Array1<f64>, Array1<f64>, Vec<Array1<f64>>) {
    let x0a = augment(x0, p.mass_kg);
    let xs = rollout(&x0a, u, p, DT);
    let uref = hover_reference(&xs, u.len(), p);
    let (a, b) = linearize_trajectory(&xs, u, p, DT);
    let qp = assemble_qp(&xs, u, &uref, reference, &a, &b, q, r, qn);
    (qp.H, qp.g, x0a, uref)
}

#[test]
fn input_cost_is_deviation_from_hover_in_qp_and_merit() {
    let x = initial_state();
    let p = plant();
    let u = vec![array![0.05, -0.02, 900.0], array![0.0, 0.03, 700.0]];
    let z = Array2::zeros((13, 13));
    let r = Array2::from_diag(&array![50.0, 50.0, 0.005]);
    let reference = vec![x.clone(); 3];
    let (h, g, x0a, uref) = model(&x, &u, &reference, &z, &r, &z, &p);

    // Hover reference follows the depleting mass.
    close(uref[0][2], MASS * GRAVITY, 1e-9);
    assert!(uref[1][2] < uref[0][2]);

    let d = array![0.0, 0.0, 1.0, 0.1, 0.0, -2.0];
    let cost = |step| true_cost(&x0a, &shifted(&u, &d, step), &uref, &reference, &z, &r, &z, &p, DT);
    let eps = 0.1;
    let slope = (cost(eps) - cost(-eps)) / (2.0 * eps);
    let curvature = (cost(eps) + cost(-eps) - 2.0 * cost(0.0)) / (eps * eps);
    // J is exactly quadratic in U here, so the model is exact (up to the 1e-8 regulariser).
    close(slope, 2.0 * g.dot(&d), 1e-8);
    close(curvature, 2.0 * d.dot(&h.dot(&d)), 1e-6);
    // At hover the input cost has no linear term (no depletion, so the hover profile of the
    // warm start and of the hover sequence coincide).
    let mut p0 = p.clone();
    p0.mdot_per_newton = 0.0;
    let hover = vec![array![0.0, 0.0, MASS * GRAVITY]; 2];
    let (_, g_hover, ..) = model(&x, &hover, &reference, &z, &r, &z, &p0);
    assert!(g_hover.iter().all(|v| v.abs() < 1e-9));
}

#[test]
fn terminal_state_is_weighted_once_by_qn() {
    let x = initial_state();
    let p = plant();
    let u = vec![array![0.0, 0.0, 800.0]; 3];
    let x0a = augment(&x, MASS);
    let xs = rollout(&x0a, &u, &p, DT);
    let mut reference: Vec<Array1<f64>> = xs.iter().map(|v| v.slice(s![0..13]).to_owned()).collect();
    reference[3][9] += 1.0; // terminal velocity error of 1 m/s
    reference[2][9] += 2.0; // stage error at k = 2
    let mut q = Array2::zeros((13, 13));
    let mut qn = q.clone();
    q[[9, 9]] = 10.0;
    qn[[9, 9]] = 250.0;
    let r = Array2::zeros((3, 3));
    let uref = hover_reference(&xs, 3, &p);
    let j = trajectory_cost(&xs, &u, &uref, &reference, &q, &r, &qn);
    close(j, 10.0 * 4.0 + 250.0 * 1.0, 1e-9);
}

#[test]
fn nonlinear_directional_derivatives_match_qp_gradient() {
    let mut x = initial_state();
    x[4] = 0.04;
    x[10] = 0.08;
    x[11] = -0.05;
    let n = x.slice(s![3..7]).mapv(|v: f64| v * v).sum().sqrt();
    x.slice_mut(s![3..7]).mapv_inplace(|v| v / n);
    let p = plant();
    let u = vec![
        array![0.02, -0.03, 810.0],
        array![-0.01, 0.04, 760.0],
        array![0.06, -0.01, 850.0],
        array![-0.03, -0.05, 730.0],
    ];
    let x0a = augment(&x, MASS);
    let xs = rollout(&x0a, &u, &p, DT);
    let mut reference: Vec<Array1<f64>> = xs.iter().map(|v| v.slice(s![0..13]).to_owned()).collect();
    for (k, target) in reference.iter_mut().enumerate().skip(1) {
        target[2] += 0.25 * k as f64;
        target[9] += 0.5;
    }
    let q = 150.0 * Array2::eye(13);
    let qn = 300.0 * Array2::eye(13);
    let r = Array2::from_diag(&array![50.0, 50.0, 0.005]);
    let (_, g, x0a, uref) = model(&x, &u, &reference, &q, &r, &qn, &p);

    for d in [
        array![0.1, -0.1, 3.0, -0.1, 0.0, 1.0, 0.05, 0.02, -2.0, 0.0, -0.1, 4.0],
        array![0.0, 0.0, 0.0, 0.0, 0.07, 0.0, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0],
    ] {
        let cost = |step| true_cost(&x0a, &shifted(&u, &d, step), &uref, &reference, &q, &r, &qn, &p, DT);
        for eps in [1e-3, 1e-4] {
            let fd = (cost(eps) - cost(-eps)) / (2.0 * eps);
            let model_slope = 2.0 * g.dot(&d);
            close(fd, model_slope, 1e-5 * fd.abs().max(1.0));
        }
    }
}

#[test]
fn quaternion_sign_does_not_change_cost_model_or_solution() {
    let mut x = initial_state();
    x[3] = 0.05;
    x[4] = -0.03;
    x[10] = 0.1;
    let n = x.slice(s![3..7]).mapv(|v: f64| v * v).sum().sqrt();
    x.slice_mut(s![3..7]).mapv_inplace(|v| v / n);
    let p = plant();
    let u = vec![array![0.02, -0.01, 800.0]; 4];
    let mut reference = vec![initial_state(); 5];
    for (k, rf) in reference.iter_mut().enumerate() {
        rf[2] = 8.0 - 0.1 * k as f64;
    }
    let q = 100.0 * Array2::eye(13);
    let r = Array2::from_diag(&array![50.0, 50.0, 0.005]);

    let flip = |v: &Array1<f64>| {
        let mut o = v.clone();
        o.slice_mut(s![3..7]).mapv_inplace(|c| -c);
        o
    };
    let x_neg = flip(&x);
    let ref_neg: Vec<Array1<f64>> = reference.iter().map(flip).collect();
    // Mixed signs along the reference too.
    let ref_mixed: Vec<Array1<f64>> = reference.iter().enumerate()
        .map(|(k, v)| if k % 2 == 0 { flip(v) } else { v.clone() }).collect();

    let (h0, g0, x0a, uref) = model(&x, &u, &reference, &q, &r, &q, &p);
    let j0 = true_cost(&x0a, &u, &uref, &reference, &q, &r, &q, &p, DT);
    for (xi, rf) in [(&x, &ref_neg), (&x_neg, &reference), (&x_neg, &ref_mixed)] {
        let (h, g, x0a, uref) = model(xi, &u, rf, &q, &r, &q, &p);
        let j = true_cost(&x0a, &u, &uref, rf, &q, &r, &q, &p, DT);
        close(j, j0, 1e-9 * j0.abs());
        assert!((&h - &h0).iter().all(|v| v.abs() < 1e-6 * h0.iter().fold(0.0_f64, |a, b| a.max(b.abs()))));
        assert!((&g - &g0).iter().all(|v| v.abs() < 1e-6 * g0.iter().fold(1.0_f64, |a, b| a.max(b.abs()))));
    }

    let (lo, hi) = bounds();
    let (u_pos, _, i_pos) = nmpc_step(&x, &u, &reference, &q, &r, &q, &lo, &hi, 2, &p, DT);
    let (u_neg, _, i_neg) = nmpc_step(&x_neg, &u, &ref_mixed, &q, &r, &q, &lo, &hi, 2, &p, DT);
    assert!(i_pos.status.is_optimized() && i_neg.status.is_optimized());
    for (a, b) in u_pos.iter().zip(&u_neg) {
        assert!((a - b).iter().all(|v| v.abs() < 1e-9));
    }
}

#[test]
fn sqp_step_decreases_true_cost() {
    // The old QP penalised dU while the merit penalised absolute U, so the line search
    // rejected this descent step and held the warm start.
    let x = initial_state();
    let p = plant();
    let u = vec![array![0.0, 0.0, 800.0]];
    let x0a = augment(&x, MASS);
    let xs = rollout(&x0a, &u, &p, DT);
    let mut reference: Vec<Array1<f64>> = xs.iter().map(|v| v.slice(s![0..13]).to_owned()).collect();
    reference[1][9] += 0.4;
    let lo = array![0.0, 0.0, 300.0];
    let hi = array![0.0, 0.0, 1200.0];
    let q = Array2::zeros((13, 13));
    let mut qn = q.clone();
    qn[[9, 9]] = 1000.0;
    let r = Array2::from_diag(&array![50.0, 50.0, 0.005]);
    let (out, _, info) = nmpc_step(&x, &u, &reference, &q, &r, &qn, &lo, &hi, 3, &p, DT);
    assert!(info.status.is_optimized(), "{info:?}");
    assert!(info.cost_final < info.cost_initial);
    assert!(out[0][2] > 800.0, "thrust should rise to chase the upward velocity reference");
}

#[test]
fn empty_horizon_and_bad_input_return_status_instead_of_panicking() {
    let x = initial_state();
    let p = plant();
    let (lo, hi) = bounds();
    let q = Array2::eye(13);
    let r = Array2::eye(3);

    let mut warm: Vec<Array1<f64>> = vec![];
    let (_, _, u_apply, info) = mpc_step(&x, &mut warm, &vec![x.clone()], &q, &r, &q, &lo, &hi, 3, &p, DT);
    assert_eq!(info.status, MpcStatus::InvalidInput);
    assert_eq!(u_apply.len(), 3);
    // Legacy wrapper too.
    let (_, _, u_apply) = mpc_main(&x, &mut warm, &vec![x.clone()], &q, &r, &q, &lo, &hi, 3, 1.0, MASS, &p.moi, DT);
    assert_eq!(u_apply.len(), 3);

    let mut cache = PANOCCache::new(3, 1e-4, 5);
    let (u0, seq, info) = OpEnSolve(&x, &vec![], &vec![x.clone()], &q, &r, &q, &Array1::ones(3), &mut cache, MASS, &p.moi, 300.0, 1200.0, 0.26, DT);
    assert_eq!(info.status, MpcStatus::InvalidInput);
    assert_eq!((u0.len(), seq.dim()), (3, (0, 3)));

    // Short reference and NaN state.
    let warm = vec![array![0.0, 0.0, 800.0]; 2];
    let (_, _, info) = OpEnSolve(&x, &warm, &vec![x.clone(); 2], &q, &r, &q, &Array1::ones(3), &mut PANOCCache::new(6, 1e-4, 5), MASS, &p.moi, 300.0, 1200.0, 0.26, DT);
    assert_eq!(info.status, MpcStatus::InvalidInput);
    let mut bad = x.clone();
    bad[0] = f64::NAN;
    let (u0, _, info) = OpEnSolve(&bad, &warm, &vec![x.clone(); 3], &q, &r, &q, &Array1::ones(3), &mut PANOCCache::new(6, 1e-4, 5), MASS, &p.moi, 300.0, 1200.0, 0.26, DT);
    assert_eq!(info.status, MpcStatus::InvalidInput);
    assert_eq!(u0, warm[0]);
}

#[test]
fn open_solve_tracks_hover_and_reports_status() {
    let x = initial_state();
    let p = plant();
    let n = 10;
    let mut reference = vec![x.clone(); n + 1];
    for rf in reference.iter_mut() {
        rf[2] = 9.0; // 1 m above
    }
    let q = Array2::from_diag(&array![10.0, 10.0, 100.0, 50.0, 50.0, 50.0, 50.0, 10.0, 10.0, 50.0, 5.0, 5.0, 5.0]);
    let r = Array2::from_diag(&array![50.0, 50.0, 0.005]);
    let warm = vec![array![0.0, 0.0, MASS * GRAVITY]; n];
    let mut cache = PANOCCache::new(3 * n, 1e-4, 10);
    let (u0, seq, info) = OpEnSolve(&x, &warm, &reference, &q, &r, &q, &array![10.0, 10.0, 1e-4], &mut cache, MASS, &p.moi, 300.0, 1200.0, 0.26, DT);
    assert!(info.status.is_optimized(), "{info:?}");
    assert!(info.cost_final <= info.cost_initial);
    assert_eq!(seq.dim(), (n, 3));
    assert!(u0[2] > MASS * GRAVITY, "should climb toward the reference, got {}", u0[2]);
}

#[test]
fn plant_from_vehicle_interpolates_lever_arm_and_inertia() {
    let v = vehicle::VehicleParams::full_scale();
    let wet = PlantModel::from_vehicle(&v, v.mass.wet_kg).unwrap();
    let dry = PlantModel::from_vehicle(&v, v.mass.dry_kg).unwrap();
    close(wet.thrust_arm_m, v.tvc.lever_arm_wet_m.unwrap(), 1e-12);
    close(dry.thrust_arm_m, v.tvc.lever_arm_dry_m.unwrap(), 1e-12);
    close(wet.moi[(0, 0)], v.mass.inertia_wet_kg_m2.unwrap()[0], 1e-12);
    close(wet.mdot_per_newton, v.propulsion.alpha().unwrap(), 1e-15);
    // Mass never depletes below dry.
    let x0a = augment(&initial_state(), dry.dry_mass_kg + 1e-3);
    let xs = rollout(&x0a, &vec![array![0.0, 0.0, 1000.0]; 5], &dry, DT);
    assert!(xs.iter().all(|v| v[13] >= dry.dry_mass_kg));
    // The monoprop file has no inertia yet.
    assert!(PlantModel::from_vehicle(&vehicle::VehicleParams::monoprop(), 1.0).is_err());
}

fn closed_loop(use_open: bool, steps: usize, offset: [f64; 3]) -> Vec<Array1<f64>> {
    let v = vehicle::VehicleParams::full_scale();
    // 2 s horizon. With the full-scale inertia a 1 s (N = 10) horizon is too short to stabilise
    // the lateral (tilt-then-translate) mode, with or without these fixes.
    let n = 20;
    let dt = 0.1;
    let mut x = initial_state();
    x[0] = offset[0];
    x[1] = offset[1];
    x[2] = 8.0 + offset[2];
    let mut reference = vec![initial_state(); n + 1];
    for rf in reference.iter_mut() {
        rf[2] = 8.0;
    }
    let q = Array2::from_diag(&array![10.0, 10.0, 80.0, 220.0, 220.0, 220.0, 220.0, 30.0, 30.0, 10.0, 10.0, 10.0, 10.0]);
    let r = Array2::from_diag(&array![5.0, 5.0, 1e-4]);
    let (lo, hi) = (array![-0.26, -0.26, 400.0], array![0.26, 0.26, 1000.0]);
    let mut mass = 79.0;
    let mut warm = vec![array![0.0, 0.0, mass * GRAVITY]; n];
    let mut cache = PANOCCache::new(3 * n, 1e-4, 10);
    let mut hist = vec![x.clone()];
    for _ in 0..steps {
        let plant = PlantModel::from_vehicle(&v, mass).unwrap();
        let u = if use_open {
            let (u0, seq, info) = OpEnSolveWithPlant(&x, &warm, &reference, &q, &r, &q, &array![100.0, 100.0, 1e-4], &mut cache, &plant, lo[2], hi[2], hi[0], dt, None);
            assert_ne!(info.status, MpcStatus::InvalidInput);
            for k in 0..n {
                warm[k] = seq.row((k + 1).min(n - 1)).to_owned();
            }
            u0
        } else {
            let (_, _, u0, info) = mpc_step(&x, &mut warm, &reference, &q, &r, &q, &lo, &hi, 3, &plant, dt);
            assert_ne!(info.status, MpcStatus::InvalidInput);
            u0
        };
        x = dynamics_with_plant(&x, &u, &plant, dt);
        mass = (mass - plant.mdot_per_newton * u[2] * dt).max(v.mass.dry_kg);
        hist.push(x.clone());
    }
    hist
}

#[test]
fn closed_loop_on_the_model_converges_toward_the_reference() {
    for use_open in [true, false] {
        let hist = closed_loop(use_open, 60, [0.5, -0.5, 1.0]);
        let err = |x: &Array1<f64>| (x[0].powi(2) + x[1].powi(2) + (x[2] - 8.0).powi(2)).sqrt();
        let worst_tilt = hist.iter().map(|x| (x[3] * x[3] + x[4] * x[4]).sqrt()).fold(0.0, f64::max);
        let last = hist.last().unwrap();
        assert!(err(last) < 0.25 * err(&hist[0]), "open={use_open}: {last:?}");
        assert!(worst_tilt < 0.1, "open={use_open}: tilt {worst_tilt}");
        // Altitude is the fast, directly actuated axis: it must have settled. (PANOC without
        // input scaling never moved thrust and failed this.)
        assert!((last[2] - 8.0).abs() < 0.05 && last[9].abs() < 0.05, "open={use_open}: z {} vz {}", last[2], last[9]);
    }
}
