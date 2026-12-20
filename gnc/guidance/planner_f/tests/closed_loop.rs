//! Minimal closed-loop check: a port of the Python 6DOF simulator (`sim6dof.simulate`, no wind,
//! noise or latency) and its CoP-LQR tracker, flying LandingGuidance with 10 Hz replans.
//! This is a test harness only; the vehicle sim is rust_rocket_sim.

use nalgebra::{Matrix3, UnitQuaternion, Vector3};
use planner_f::config::{VehicleModel, G0};
use planner_f::{
    gimbal_dir, Actuators, LandingGuidance, PlanStatus, PlannerConfig, Reference, VehicleState,
};

type State = [f64; 14];

fn rot(q: &[f64]) -> Matrix3<f64> {
    UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(q[0], q[1], q[2], q[3]))
        .to_rotation_matrix()
        .into_inner()
}

/// `dynamics.deriv` with the drag of `sim6dof` (CdA 0.2 m^2, no wind).
fn deriv(x: &State, tb: Vector3<f64>, tau_z: f64, jt: f64, jz: f64, l: f64, alpha: f64) -> State {
    let v = Vector3::new(x[3], x[4], x[5]);
    let q = [x[6], x[7], x[8], x[9]];
    let w = Vector3::new(x[10], x[11], x[12]);
    let m = x[13];
    let r = rot(&q);
    let drag = -0.5 * 1.225 * 0.2 * v.norm() * v;
    let a = (r * tb + drag) / m - G0 * Vector3::z();
    let tau = Vector3::new(l * tb.y, -l * tb.x, tau_z);
    let jv = Vector3::new(jt, jt, jz);
    let wdot = (tau - w.cross(&jv.component_mul(&w))).component_div(&jv);
    let qv = Vector3::new(q[1], q[2], q[3]);
    let qw = q[0];
    let qd_v = 0.5 * (qw * w + qv.cross(&w));
    let qd_w = -0.5 * qv.dot(&w);
    [
        v.x,
        v.y,
        v.z,
        a.x,
        a.y,
        a.z,
        qd_w,
        qd_v.x,
        qd_v.y,
        qd_v.z,
        wdot.x,
        wdot.y,
        wdot.z,
        -alpha * tb.norm(),
    ]
}

fn axpy(x: &State, h: f64, k: &State) -> State {
    let mut o = *x;
    for i in 0..14 {
        o[i] += h * k[i];
    }
    o
}

/// The tracker's view of the reference (sim6dof `Reference.at`, after-plan sink included).
struct Ref {
    r: Vector3<f64>,
    v: Vector3<f64>,
    a: Vector3<f64>,
    b: Vector3<f64>,
    bd: Vector3<f64>,
    bdd: Vector3<f64>,
}

fn ref_at(g: &LandingGuidance, t: f64) -> Ref {
    let p = g.plan().expect("plan");
    let tau = t - p.t0;
    if tau >= p.traj.tf {
        let end: Reference = g.reference(p.t0 + p.traj.tf).expect("plan");
        let dt = tau - p.traj.tf;
        return Ref {
            r: end.position - Vector3::new(0.0, 0.0, 0.3 * dt),
            v: Vector3::new(0.0, 0.0, -0.3),
            a: Vector3::zeros(),
            b: Vector3::z(),
            bd: Vector3::zeros(),
            bdd: Vector3::zeros(),
        };
    }
    let e = g.reference(t).expect("plan");
    Ref {
        r: e.position,
        v: e.velocity,
        a: e.acceleration,
        b: e.body_axis,
        bd: e.body_axis_rate,
        bdd: e.body_axis_accel,
    }
}

/// `sim6dof.CoPLQR` (gains from the Python CARE solution for its default weights).
fn cop_lqr(x: &State, rf: &Ref, jt: f64, l: f64) -> (f64, f64, f64, f64) {
    const K: [f64; 4] = [
        0.6999999999999941,
        1.4298369505658197,
        12.979994066835886,
        5.283936802581169,
    ];
    let (kp_z, kd_z) = (1.2, 1.6);
    let r = Vector3::new(x[0], x[1], x[2]);
    let v = Vector3::new(x[3], x[4], x[5]);
    let rm = rot(&x[6..10]);
    let m = x[13];
    let b: Vector3<f64> = rm.column(2).into();
    let ww = rm * Vector3::new(x[10], x[11], 0.0);
    let bd = ww.cross(&b);
    let eps = jt / (m * l);
    let (y, yd) = (r + eps * b, v + eps * bd);
    let (yr, ydr) = (rf.r + eps * rf.b, rf.v + eps * rf.bd);
    let ydd_r = rf.a + eps * rf.bdd;
    let mut bdd_cmd = rf.bdd;
    for i in 0..2 {
        let e = [
            y[i] - yr[i],
            yd[i] - ydr[i],
            b[i] - rf.b[i],
            bd[i] - rf.bd[i],
        ];
        bdd_cmd[i] = rf.bdd[i] - (0..4).map(|k| K[k] * e[k]).sum::<f64>();
    }
    let yzdd = ydd_r.z - kp_z * (y.z - yr.z) - kd_z * (yd.z - ydr.z);
    let f_cmd = (yzdd + G0) / b.z.max(0.5);
    let ta = m * (f_cmd + eps * ww.dot(&ww));
    let qv = bdd_cmd - ww.cross(&ww.cross(&b));
    let al = rm.transpose() * b.cross(&qv);
    let k = jt / l;
    let tb = Vector3::new(-k * al.y, k * al.x, ta);
    let (th, ph) = if ta > 1.0 {
        let tn = tb.norm();
        (tb.x.atan2(tb.z), (tb.y / tn).clamp(-1.0, 1.0).asin())
    } else {
        (0.0, 0.0)
    };
    let tz = if x[12].abs() < 0.02 {
        0.0
    } else {
        -x[12].signum() * 3.0
    };
    (th, ph, tb.norm(), tz)
}

struct Outcome {
    pos_err: f64,
    speed: f64,
    tilt_deg: f64,
    fuel: f64,
    replans: usize,
    rejected: usize,
    max_solve_ms: f64,
    mean_solve_ms: f64,
}

fn simulate(x0: State, target: Vector3<f64>, cfg: PlannerConfig) -> Outcome {
    let veh: VehicleModel = cfg.vehicle.clone();
    let (dt, n_ctrl, replan_dt, t_lock, t_extra) = (0.002, 10usize, 0.1, 0.6, 4.0);
    let mut g = LandingGuidance::new(target, cfg);
    let state = |x: &State| VehicleState {
        position: Vector3::new(x[0], x[1], x[2]),
        velocity: Vector3::new(x[3], x[4], x[5]),
        attitude: [x[6], x[7], x[8], x[9]],
        body_rate: Vector3::new(x[10], x[11], x[12]),
        mass: x[13],
    };
    let mut x = x0;
    let (mut th_a, mut ph_a, mut t_a) = (0.0, 0.0, x0[13] * G0);
    let act = |th, ph, t| {
        Some(Actuators {
            gimbal_theta: th,
            gimbal_phi: ph,
            thrust_n: t,
        })
    };
    g.update(0.0, &state(&x), act(th_a, ph_a, t_a))
        .expect("first plan");
    let (mut replans, mut rejected) = (1usize, 0usize);
    let mut solve_ms = vec![g.plan().unwrap().solve_time_s * 1e3];
    let mut next_replan = replan_dt;
    let mut t = 0.0;
    let mut step = 0usize;
    let mut cmd = (0.0, 0.0, t_a, 0.0);
    loop {
        let tf_abs = g.tf_abs().unwrap();
        if t >= tf_abs + t_extra {
            break;
        }
        if t >= next_replan - 1e-9 && tf_abs - t > t_lock {
            match g.update(t, &state(&x), act(th_a, ph_a, t_a)) {
                Ok(PlanStatus::NewPlan(i)) => solve_ms.push(i.solve_time_s * 1e3),
                Ok(_) => rejected += 1,
                Err(e) => panic!("replan error {e}"),
            }
            replans += 1;
            next_replan = (next_replan + replan_dt).max(t + 1e-9);
        }
        let (jt, l) = veh.inertia_lever(x[13]);
        if step.is_multiple_of(n_ctrl) {
            cmd = cop_lqr(&x, &ref_at(&g, t), jt, l);
        }
        let gm = veh.gimbal_max_rad;
        let (th_c, ph_c) = (cmd.0.clamp(-gm, gm), cmd.1.clamp(-gm, gm));
        let t_c = cmd.2.clamp(veh.t_min_n, veh.t_max_n);
        let dg = veh.gimbal_rate_max_rad_s * dt;
        th_a += (th_c - th_a).clamp(-dg, dg);
        ph_a += (ph_c - ph_a).clamp(-dg, dg);
        t_a += (t_c - t_a).clamp(-veh.thrust_rate_max_n_s * dt, veh.thrust_rate_max_n_s * dt);
        let tb = t_a * gimbal_dir(th_a, ph_a);
        let f = |xx: &State| deriv(xx, tb, cmd.3, jt, 3.74, l, veh.alpha());
        let k1 = f(&x);
        let k2 = f(&axpy(&x, 0.5 * dt, &k1));
        let k3 = f(&axpy(&x, 0.5 * dt, &k2));
        let k4 = f(&axpy(&x, dt, &k3));
        for i in 0..14 {
            x[i] += dt / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
        }
        let qn = (x[6] * x[6] + x[7] * x[7] + x[8] * x[8] + x[9] * x[9]).sqrt();
        for v in &mut x[6..10] {
            *v /= qn;
        }
        t += dt;
        step += 1;
        if x[2] <= target.z + 0.01 && t > 0.5 {
            break;
        }
        if x[13] <= veh.m_dry {
            break;
        }
    }
    let rm = rot(&x[6..10]);
    Outcome {
        pos_err: ((x[0] - target.x).powi(2) + (x[1] - target.y).powi(2)).sqrt(),
        speed: (x[3] * x[3] + x[4] * x[4] + x[5] * x[5]).sqrt(),
        tilt_deg: rm[(2, 2)].clamp(-1.0, 1.0).acos().to_degrees(),
        fuel: x0[13] - x[13],
        replans,
        rejected,
        max_solve_ms: solve_ms.iter().cloned().fold(0.0, f64::max),
        mean_solve_ms: solve_ms.iter().sum::<f64>() / solve_ms.len() as f64,
    }
}

const X0: State = [
    10.0, 20.0, 50.0, 0.0, 0.0, -3.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 79.0,
];

/// Python, same options (scripts/make_fixtures.py is not needed; numbers from sim6dof.simulate with
/// SimOptions(replan_dt=0.1, t_lock=0.6, latency=False)): touchdown 0.03 cm from the target at
/// 0.21 m/s, tilt 0.001 deg, fuel 3.632 kg, 76 plans, all accepted.
#[test]
#[cfg_attr(
    debug_assertions,
    ignore = "about 15 s per case unoptimised; run with --release"
)]
fn closed_loop_lands_paper_params() {
    let o = simulate(X0, Vector3::new(0.0, 0.0, 1.5), PlannerConfig::paper());
    println!(
        "paper:   touchdown {:.2} cm, {:.3} m/s, tilt {:.3} deg, fuel {:.3} kg, {} plans ({} kept previous), solve mean {:.1} ms max {:.1} ms",
        100.0 * o.pos_err, o.speed, o.tilt_deg, o.fuel, o.replans, o.rejected, o.mean_solve_ms, o.max_solve_ms
    );
    assert!(o.pos_err < 0.05 && o.speed < 0.5 && o.tilt_deg < 1.0);
    assert!((o.fuel - 3.632).abs() < 0.05);
}

#[test]
#[cfg_attr(
    debug_assertions,
    ignore = "about 15 s per case unoptimised; run with --release"
)]
fn closed_loop_lands_vehicle_crate_params() {
    let o = simulate(X0, Vector3::new(0.0, 0.0, 1.5), PlannerConfig::default());
    println!(
        "vehicle: touchdown {:.2} cm, {:.3} m/s, tilt {:.3} deg, fuel {:.3} kg, {} plans ({} kept previous), solve mean {:.1} ms max {:.1} ms",
        100.0 * o.pos_err, o.speed, o.tilt_deg, o.fuel, o.replans, o.rejected, o.mean_solve_ms, o.max_solve_ms
    );
    assert!(o.pos_err < 0.05 && o.speed < 0.5 && o.tilt_deg < 1.0);
}
