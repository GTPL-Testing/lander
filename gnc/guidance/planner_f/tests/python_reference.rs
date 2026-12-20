//! The Rust port against the Python reference (tests/data/python_reference.json, written by
//! scripts/make_fixtures.py from gnc/guidance/python).

use std::sync::Arc;

use nalgebra::{Matrix3, UnitQuaternion, Vector3};
use planner_f::config::VehicleModel;
use planner_f::spline::SplineBasis;
use planner_f::{
    check_limits, Fcg, InitialState, LandingGuidance, PlanStatus, PlannerConfig, VehicleState,
};
use serde::Deserialize;

#[derive(Deserialize)]
struct Basis {
    ctrl: std::collections::HashMap<String, Vec<Vec<f64>>>,
    xs: Vec<f64>,
    design: std::collections::HashMap<String, Vec<Vec<f64>>>,
}

#[derive(Deserialize)]
struct Peaks {
    #[serde(rename = "T_min")]
    t_min: f64,
    #[serde(rename = "T_max")]
    t_max: f64,
    gimbal_cone_max_deg: f64,
    gimbal_rate_max_dps: f64,
    thrust_rate_max: f64,
    tilt_max_deg: f64,
}

#[derive(Deserialize)]
struct Solve {
    r0: [f64; 3],
    v0: [f64; 3],
    q0: [f64; 4],
    w0: [f64; 3],
    tf: f64,
    t_lat0: [f64; 2],
    status: String,
    eps: f64,
    coeffs: Option<Vec<[f64; 3]>>,
    fuel: Option<f64>,
    fuel_bound: Option<f64>,
    checks: Option<std::collections::HashMap<String, bool>>,
    peaks: Option<Peaks>,
}

#[derive(Deserialize)]
struct Samples {
    t: Vec<f64>,
    r: Vec<[f64; 3]>,
    v: Vec<[f64; 3]>,
    b: Vec<[f64; 3]>,
    thrust: Vec<f64>,
    gim_tan: Vec<f64>,
    m: Vec<f64>,
}

#[derive(Deserialize)]
struct Landing {
    name: String,
    eps_plan: f64,
    tof: f64,
    n_tf_solves: usize,
    fuel: f64,
    fuel_bound: f64,
    samples: Samples,
}

#[derive(Deserialize)]
struct Reference {
    basis16: Basis,
    solves: Vec<Solve>,
    landing: Vec<Landing>,
}

fn data() -> Reference {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/data/python_reference.json"
    );
    serde_json::from_str(&std::fs::read_to_string(path).expect("fixture present"))
        .expect("fixture parses")
}

fn rot(q: [f64; 4]) -> Matrix3<f64> {
    UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(q[0], q[1], q[2], q[3]))
        .to_rotation_matrix()
        .into_inner()
}

fn v3(a: [f64; 3]) -> Vector3<f64> {
    Vector3::new(a[0], a[1], a[2])
}

const TGT: Vector3<f64> = Vector3::new(0.0, 0.0, 1.5);

#[test]
fn spline_basis_matches_scipy() {
    let d = data();
    let bs = SplineBasis::new(16);
    for (k, m) in &d.basis16.ctrl {
        let dd: usize = k.parse().unwrap();
        let c = bs.ctrl(dd);
        for (i, row) in m.iter().enumerate() {
            for (j, v) in row.iter().enumerate() {
                let tol = 1e-9 * 16f64.powi(dd as i32);
                assert!(
                    (c[(i, j)] - v).abs() < tol,
                    "ctrl[{dd}][{i},{j}] {} vs {v}",
                    c[(i, j)]
                );
            }
        }
    }
    for (k, m) in &d.basis16.design {
        let dd: usize = k.parse().unwrap();
        for (x, row) in d.basis16.xs.iter().zip(m) {
            let r = bs.design_row(*x, dd);
            for (j, v) in row.iter().enumerate() {
                assert!(
                    (r[j] - v).abs() < 1e-9 * 16f64.powi(dd as i32),
                    "design d={dd} x={x} j={j}"
                );
            }
        }
    }
}

fn paper_fcg(hover: bool) -> Fcg {
    let cfg = PlannerConfig::paper();
    Fcg {
        basis: Arc::new(SplineBasis::new(16)),
        vehicle: cfg.vehicle.clone(),
        limits: cfg.limits.clone(),
        samples_per_span: 3,
        reg: 1e-6,
        phi0: 7.5,
        slew: false,
        hover_td: hover,
    }
}

/// Single SOCPs (tests/test_flat.py problems): same feasibility, same plan, same fuel, and the
/// limit checks of test_single_solve_is_flyable_at_every_instant hold.
#[test]
fn single_solves_match_python() {
    let d = data();
    let f = paper_fcg(false);
    let veh = VehicleModel::paper();
    for s in &d.solves {
        let init = InitialState {
            r: v3(s.r0),
            v: v3(s.v0),
            m: 80.0,
            rot: rot(s.q0),
            w: v3(s.w0),
        };
        let (traj, out) = f.plan(&init, &TGT, s.tf, s.t_lat0, s.eps, None);
        if s.status == "infeasible" {
            assert!(traj.is_none(), "tf {} should be infeasible", s.tf);
            continue;
        }
        let traj =
            traj.unwrap_or_else(|| panic!("tf {} should be feasible, got {:?}", s.tf, out.status));
        let pc = s.coeffs.as_ref().unwrap();
        let dc = traj
            .coeffs
            .iter()
            .zip(pc)
            .map(|(a, b)| (a - v3(*b)).amax())
            .fold(0.0, f64::max);
        let fuel = 80.0 - traj.final_mass();
        println!(
            "tf {:5.2}: max coeff diff {dc:.2e}, fuel {fuel:.6} vs {:.6}, {:.1} ms",
            s.tf,
            s.fuel.unwrap(),
            1e3 * out.solve_time
        );
        assert!(dc < 1e-3, "coefficients differ by {dc}");
        assert!((fuel - s.fuel.unwrap()).abs() < 1e-4);
        assert!((out.fuel_bound - s.fuel_bound.unwrap()).abs() < 1e-4);
        assert!(
            fuel <= out.fuel_bound + 1e-9,
            "objective bounds the true fuel"
        );
        let lim = PlannerConfig::paper().limits;
        let rep = check_limits(&traj, &veh, &lim, &init, &TGT, 2001);
        let c = rep.checks;
        for (name, ok) in [
            ("throttle_plan", c.throttle_plan),
            ("gimbal_plan", c.gimbal_plan),
            ("tilt", c.tilt),
            ("state", c.state),
            ("boundary", c.boundary),
            ("terminal", c.terminal),
            ("gimbal_rate", c.gimbal_rate),
            ("thrust_rate", c.thrust_rate),
        ] {
            assert!(ok, "{name} failed: {rep:?}");
            assert_eq!(
                ok,
                s.checks.as_ref().unwrap()[name],
                "{name} disagrees with Python"
            );
        }
        let p = s.peaks.as_ref().unwrap();
        assert!((rep.t_min - p.t_min).abs() < 1e-2 && (rep.t_max - p.t_max).abs() < 1e-2);
        assert!((rep.gimbal_cone_max_deg - p.gimbal_cone_max_deg).abs() < 1e-3);
        assert!((rep.tilt_max_deg - p.tilt_max_deg).abs() < 1e-3);
        assert!((rep.gimbal_rate_max_dps - p.gimbal_rate_max_dps).abs() < 1e-1);
        assert!((rep.thrust_rate_max - p.thrust_rate_max).abs() < 1.0);
        if s.t_lat0 != [0.0, 0.0] {
            // test_initial_gimbal_deflection_is_matched: the plan starts with the current lateral thrust
            let e = traj.eval(0.0, true).mass.unwrap();
            let want = init.rot * Vector3::new(s.t_lat0[0], s.t_lat0[1], 0.0);
            assert!((e.lateral_world - want).amax() < 1e-6);
        }
    }
}

fn x0() -> VehicleState {
    VehicleState {
        position: Vector3::new(10.0, 20.0, 50.0),
        velocity: Vector3::new(0.0, 0.0, -3.0),
        attitude: [1.0, 0.0, 0.0, 0.0],
        body_rate: Vector3::zeros(),
        mass: 79.0,
    }
}

fn config_for(name: &str) -> PlannerConfig {
    match name {
        "paper" => PlannerConfig::paper(),
        "vehicle" => PlannerConfig::default(),
        "vehicle_isp180" => {
            let mut c = PlannerConfig::default();
            c.vehicle.isp_s = 180.0;
            c
        }
        _ => unreachable!(),
    }
}

/// scripts/example_landing.py: time of flight, plan fuel and the plan itself, for the paper's
/// parameters and for the vehicle-crate parameters (both run through the Python reference too).
#[test]
fn example_landing_matches_python() {
    let d = data();
    for case in &d.landing {
        let mut g = LandingGuidance::new(TGT, config_for(&case.name));
        let st = g.update(0.0, &x0(), None).expect("plan");
        assert!(matches!(st, PlanStatus::NewPlan(_)));
        let p = g.plan().unwrap();
        assert!(
            (p.traj.eps - case.eps_plan).abs() < 2e-3,
            "{}: eps {} vs {}",
            case.name,
            p.traj.eps,
            case.eps_plan
        );
        assert!(
            (p.traj.tf - case.tof).abs() < 1e-9,
            "{}: tof {} vs {}",
            case.name,
            p.traj.tf,
            case.tof
        );
        assert_eq!(g.n_tf_solves, case.n_tf_solves, "{}", case.name);
        assert_eq!(p.n_solves, 1, "one SOCP");
        let mut dr: f64 = 0.0;
        let mut dv: f64 = 0.0;
        let mut db: f64 = 0.0;
        let mut dt: f64 = 0.0;
        let mut dg: f64 = 0.0;
        let mut dm: f64 = 0.0;
        let s = &case.samples;
        for k in 0..s.t.len() {
            let r = g.reference(s.t[k]).unwrap();
            dr = dr.max((r.position - v3(s.r[k])).norm());
            dv = dv.max((r.velocity - v3(s.v[k])).norm());
            db = db.max((r.body_axis - v3(s.b[k])).norm());
            dt = dt.max((r.throttle_n - s.thrust[k]).abs());
            dg = dg.max((r.gimbal_angle - s.gim_tan[k].atan()).abs());
            dm = dm.max((r.mass - s.m[k]).abs());
        }
        println!(
            "{:15} tof {:.4} (py {:.4})  fuel {:.5} (py {:.5})  bound {:.5} (py {:.5})  |dr| {dr:.1e} m  |dv| {dv:.1e}  |db| {db:.1e}  |dT| {dt:.1e} N  |dgim| {:.1e} deg  |dm| {dm:.1e}",
            case.name, p.traj.tf, case.tof, p.fuel, case.fuel, p.fuel_bound, case.fuel_bound, dg.to_degrees()
        );
        assert!((p.fuel - case.fuel).abs() < 1e-4, "{}: fuel", case.name);
        assert!(
            dr < 1e-4 && dv < 1e-4 && db < 1e-5 && dt < 0.1 && dm < 1e-4,
            "{}: plan differs",
            case.name
        );
        // the reference ends at the pad, at rest, upright, hovering, gimbal centred
        let z = g.reference(g.tf_abs().unwrap()).unwrap();
        assert!((z.position - TGT).norm() < 1e-6 && z.velocity.norm() < 1e-6);
        assert!((z.body_axis - Vector3::z()).norm() < 1e-6 && z.gimbal_angle.abs() < 1e-6);
        assert!((z.throttle_n - z.mass * planner_f::config::G0).abs() < 1e-4);
        let a = g.reference(0.0).unwrap();
        assert!(
            (a.position - x0().position).norm() < 1e-6
                && (a.body_axis - Vector3::z()).norm() < 1e-6
        );
    }
}
