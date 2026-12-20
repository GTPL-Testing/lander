//! Rust counterpart of gnc/guidance/python/scripts/example_landing.py (open-loop part) plus timing.
//!
//!     cargo run -p planner_f --release --example example_landing [-- paper]
//!
//! Without an argument it uses the vehicle crate's full-scale parameters; `paper` uses the Python
//! reference's params.py values.

use std::time::Instant;

use nalgebra::Vector3;
use planner_f::limits::check_limits;
use planner_f::socp::InitialState;
use planner_f::{LandingGuidance, PlannerConfig, VehicleState};

fn main() {
    let paper = std::env::args().any(|a| a == "paper");
    let cfg = if paper {
        PlannerConfig::paper()
    } else {
        PlannerConfig::default()
    };
    let target = Vector3::new(0.0, 0.0, 1.5);
    let x0 = VehicleState {
        position: Vector3::new(10.0, 20.0, 50.0),
        velocity: Vector3::new(0.0, 0.0, -3.0),
        attitude: [1.0, 0.0, 0.0, 0.0],
        body_rate: Vector3::zeros(),
        mass: 79.0,
    };
    println!(
        "parameters: {}  (eps {:.3} m, Isp {} s)",
        if paper { "params.py" } else { "vehicle crate" },
        cfg.eps_at(79.0),
        cfg.vehicle.isp_s
    );
    let mut guide = LandingGuidance::new(target, cfg.clone());
    let t0 = Instant::now();
    guide.update(0.0, &x0, None).expect("a landing exists");
    let wall = t0.elapsed().as_secs_f64();
    let p = guide.plan().expect("plan accepted");
    println!(
        "time of flight {:.2} s, planned fuel {:.3} kg, {} convex program, {:.1} ms in the solver; time-of-flight search {} programs, {:.1} ms; first update {:.1} ms wall\n",
        p.traj.tf,
        p.fuel,
        p.n_solves,
        1e3 * p.solve_time_s,
        guide.n_tf_solves,
        1e3 * guide.tf_search_time_s,
        1e3 * wall
    );
    if let Some(l) = p.info.limits {
        println!(
            "limit check: throttle {:.1} to {:.1} N, gimbal cone max {:.2} deg, gimbal rate max {:.1} deg/s, throttle rate max {:.0} N/s, tilt max {:.2} deg, passed {}\n",
            l.t_min, l.t_max, l.gimbal_cone_max_deg, l.gimbal_rate_max_dps, l.thrust_rate_max, l.tilt_max_deg, l.checks.passed()
        );
    }
    println!("  t [s]   CG position [m]            tilt [deg]  throttle [N]  gimbal [deg]");
    for k in 0..9 {
        let t = p.traj.tf * k as f64 / 8.0;
        let r = guide.reference(t).expect("plan");
        println!(
            "  {:5.2}   ({:6.2}, {:6.2}, {:6.2})   {:6.2}      {:6.1}       {:5.2}",
            t,
            r.position.x,
            r.position.y,
            r.position.z,
            r.body_axis.z.clamp(-1.0, 1.0).acos().to_degrees(),
            r.throttle_n,
            r.gimbal_angle.to_degrees()
        );
    }

    // timing of the pieces, repeated
    let n = 50;
    let init = InitialState {
        r: x0.position,
        v: x0.velocity,
        m: x0.mass,
        rot: nalgebra::Matrix3::identity(),
        w: Vector3::zeros(),
    };
    let prog = planner_f::Fcg {
        basis: p.traj.basis.clone(),
        vehicle: cfg.vehicle.clone(),
        limits: cfg.limits.clone(),
        samples_per_span: cfg.samples_per_span,
        reg: cfg.reg,
        phi0: cfg.phi0,
        slew: cfg.slew,
        hover_td: true,
    };
    let (mut solve, mut wall_s, mut iters) = (Vec::new(), Vec::new(), 0);
    for _ in 0..n {
        let o = prog.solve(&init, &target, p.traj.tf, [0.0, 0.0], p.traj.eps, None);
        solve.push(o.solve_time * 1e3);
        wall_s.push(o.wall_time * 1e3);
        iters = o.iterations;
    }
    let stats = |v: &mut Vec<f64>| {
        v.sort_by(|a, b| a.partial_cmp(b).unwrap());
        (v[v.len() / 2], v[v.len() - 1])
    };
    let (sm, sx) = stats(&mut solve);
    let (wm, wx) = stats(&mut wall_s);
    let t1 = Instant::now();
    for _ in 0..n {
        let _ = check_limits(
            &p.traj,
            &cfg.vehicle,
            &cfg.replan_limits(),
            &init,
            &target,
            cfg.check_points,
        );
    }
    let check_ms = 1e3 * t1.elapsed().as_secs_f64() / n as f64;
    let t2 = Instant::now();
    let m = 1000;
    for k in 0..m {
        let _ = guide.reference(p.traj.tf * k as f64 / m as f64);
    }
    let ref_us = 1e6 * t2.elapsed().as_secs_f64() / m as f64;
    println!(
        "\none SOCP ({n} runs): Clarabel median {sm:.1} ms, max {sx:.1} ms, {iters} iterations; with assembly median {wm:.1} ms, max {wx:.1} ms"
    );
    println!(
        "limit check ({} points): {check_ms:.2} ms; reference(t): {ref_us:.1} us",
        cfg.check_points
    );
}
