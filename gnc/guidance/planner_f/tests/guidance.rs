//! LandingGuidance behaviour: fallback order, keeping the previous plan, the limit check gate,
//! lock-out near touchdown, initial gimbal deflection and input validation.

use nalgebra::Vector3;
use planner_f::{
    bisect_min_tf, fallback_sequence, gimbal_dir, Actuators, GuidanceError, LandingGuidance,
    PlanStatus, PlannerConfig, VehicleState,
};

const TGT: Vector3<f64> = Vector3::new(0.0, 0.0, 1.5);

fn x0() -> VehicleState {
    VehicleState {
        position: Vector3::new(10.0, 20.0, 50.0),
        velocity: Vector3::new(0.0, 0.0, -3.0),
        attitude: [1.0, 0.0, 0.0, 0.0],
        body_rate: Vector3::zeros(),
        mass: 79.0,
    }
}

#[test]
fn fallback_order_is_hover_then_no_hover_then_longer() {
    let seq = fallback_sequence(5.0, &[0.25, 0.5, 1.0], 20.0, true);
    assert_eq!(
        seq,
        vec![
            (0.0, true),
            (0.0, false),
            (0.25, true),
            (0.25, false),
            (0.5, true),
            (0.5, false),
            (1.0, true),
            (1.0, false)
        ]
    );
    assert_eq!(
        fallback_sequence(5.0, &[0.25, 0.5, 1.0], 20.0, false),
        vec![(0.0, false), (0.25, false), (0.5, false), (1.0, false)]
    );
    // never past the cap
    assert_eq!(
        fallback_sequence(19.6, &[0.25, 0.5, 1.0], 20.0, true),
        vec![(0.0, true), (0.0, false), (0.25, true), (0.25, false)]
    );
}

#[test]
fn bisection_finds_the_smallest_feasible_time() {
    let mut n = 0;
    let tf = bisect_min_tf(
        |tf| {
            n += 1;
            tf >= 7.93
        },
        1.0,
        3.0,
        0.05,
        40.0,
    )
    .unwrap();
    assert!(tf >= 7.93 && tf - 7.93 < 0.05, "{tf}");
    assert!(n <= 16);
    assert_eq!(bisect_min_tf(|_| false, 1.0, 3.0, 0.05, 40.0), None);
}

#[test]
fn first_plan_is_one_socp_and_replans_shrink_the_horizon() {
    let mut g = LandingGuidance::new(TGT, PlannerConfig::paper());
    let PlanStatus::NewPlan(i0) = g.update(0.0, &x0(), None).unwrap() else {
        panic!("new plan expected")
    };
    assert_eq!(i0.n_solves, 1);
    assert!(i0.arrive_in_hover && i0.tf_extension == 0.0 && i0.spans == 16);
    assert!(i0.limits.unwrap().checks.passed());
    let tf_abs = g.tf_abs().unwrap();
    let fuel0 = i0.fuel_plan.unwrap();
    // fly the plan's own state at t = 2 s: the replan keeps the touchdown time
    let r = g.reference(2.0).unwrap();
    let b = r.body_axis;
    // body-to-world quaternion taking e3 to b with zero roll (shortest arc)
    let q = nalgebra::UnitQuaternion::rotation_between(&Vector3::z(), &b).unwrap();
    let w_world = b.cross(&r.body_axis_rate);
    let w_body = q.inverse() * w_world;
    let st = VehicleState {
        position: r.position,
        velocity: r.velocity,
        attitude: [q.w, q.i, q.j, q.k],
        body_rate: w_body,
        mass: r.mass,
    };
    let PlanStatus::NewPlan(i1) = g.update(2.0, &st, None).unwrap() else {
        panic!("replan expected")
    };
    assert!((g.tf_abs().unwrap() - tf_abs).abs() < 1e-12);
    assert!(i1.spans < 16 && i1.spans >= 6, "spans {}", i1.spans);
    // on its own path, the rest of the plan costs less than the whole
    assert!(i1.fuel_plan.unwrap() < fuel0);
}

#[test]
fn infeasible_replan_extends_the_final_time() {
    let mut g = LandingGuidance::new(TGT, PlannerConfig::paper());
    g.update(0.0, &x0(), None).unwrap();
    let tf_abs = g.tf_abs().unwrap();
    // the vehicle has not moved for a second: the remaining time is too short for this state
    let st = VehicleState {
        position: Vector3::new(10.0, 20.0, 50.0),
        ..x0()
    };
    match g.update(1.0, &st, None).unwrap() {
        PlanStatus::NewPlan(i) => {
            assert!(i.n_solves > 1, "fallback used");
            assert!(i.tf_extension > 0.0 || !i.arrive_in_hover);
            assert!((g.tf_abs().unwrap() - (tf_abs + i.tf_extension)).abs() < 1e-9);
            assert!((g.plan().unwrap().t0 - 1.0).abs() < 1e-12);
        }
        other => panic!("expected an extended plan, got {other:?}"),
    }
}

#[test]
fn impossible_replan_keeps_the_previous_plan() {
    let mut g = LandingGuidance::new(TGT, PlannerConfig::paper());
    g.update(0.0, &x0(), None).unwrap();
    let before = g.reference(1.0).unwrap();
    let st = VehicleState {
        position: Vector3::new(300.0, 0.0, 20.0),
        ..x0()
    };
    match g.update(1.0, &st, None).unwrap() {
        PlanStatus::KeptPrevious(i) => assert_eq!(i.n_solves, 8, "the whole chain was tried"),
        other => panic!("expected KeptPrevious, got {other:?}"),
    }
    assert_eq!(g.plan().unwrap().t0, 0.0);
    assert_eq!(g.reference(1.0).unwrap(), before);
}

#[test]
fn no_replans_in_the_last_moments() {
    let mut g = LandingGuidance::new(TGT, PlannerConfig::paper());
    g.update(0.0, &x0(), None).unwrap();
    let t = g.tf_abs().unwrap() - 0.5;
    assert_eq!(g.update(t, &x0(), None).unwrap(), PlanStatus::Locked);
}

#[test]
fn a_plan_that_fails_the_limit_check_is_never_flown() {
    // physical throttle ceiling below the planning ceiling: the plan's braking arc exceeds it
    let mut cfg = PlannerConfig::paper();
    cfg.vehicle.t_max_n = 900.0;
    let mut g = LandingGuidance::new(TGT, cfg);
    match g.update(0.0, &x0(), None) {
        Err(GuidanceError::NoPlan(i)) => {
            let rep = i.limits.expect("checked");
            assert!(!rep.checks.throttle && rep.t_max > 900.0);
        }
        other => panic!("expected NoPlan, got {other:?}"),
    }
    assert!(g.plan().is_none() && g.reference(0.0).is_none());
}

#[test]
fn plan_starts_from_the_current_gimbal_deflection() {
    let mut g = LandingGuidance::new(TGT, PlannerConfig::paper());
    let act = Actuators {
        gimbal_theta: 0.02,
        gimbal_phi: -0.015,
        thrust_n: 79.0 * 9.80665,
    };
    g.update(0.0, &x0(), Some(act)).unwrap();
    let r = g.reference(0.0).unwrap();
    let tb = act.thrust_n * gimbal_dir(act.gimbal_theta, act.gimbal_phi);
    // upright: body and world frames coincide
    assert!(
        (r.thrust_world.x - tb.x).abs() < 1e-5 && (r.thrust_world.y - tb.y).abs() < 1e-5,
        "{:?} vs {tb:?}",
        r.thrust_world
    );
}

#[test]
fn eps_override_is_used() {
    let cfg = PlannerConfig {
        eps_override: Some(0.7),
        ..Default::default()
    };
    let mut g = LandingGuidance::new(TGT, cfg);
    g.update(0.0, &x0(), None).unwrap();
    assert_eq!(g.plan().unwrap().traj.eps, 0.7);
}

#[test]
fn bad_inputs_are_errors_not_panics() {
    let mut g = LandingGuidance::new(TGT, PlannerConfig::default());
    let mut st = x0();
    st.velocity.x = f64::NAN;
    assert!(matches!(
        g.update(0.0, &st, None),
        Err(GuidanceError::InvalidState(_))
    ));
    let st = VehicleState {
        attitude: [0.0; 4],
        ..x0()
    };
    assert!(matches!(
        g.update(0.0, &st, None),
        Err(GuidanceError::InvalidState(_))
    ));
    // no landing from 2 km up at 150 m/s down (stopping takes about 6 km)
    let st = VehicleState {
        position: Vector3::new(0.0, 0.0, 2000.0),
        velocity: Vector3::new(0.0, 0.0, -150.0),
        ..x0()
    };
    assert!(matches!(
        g.update(0.0, &st, None),
        Err(GuidanceError::NoTimeOfFlight)
    ));
}

/// A fall from 150 m passes 20 m/s without a limit; with one, the plan keeps to it and still lands.
#[test]
fn speed_limit_is_respected() {
    let x = VehicleState {
        position: Vector3::new(5.0, -5.0, 150.0),
        velocity: Vector3::zeros(),
        attitude: [1.0, 0.0, 0.0, 0.0],
        body_rate: Vector3::zeros(),
        mass: 72.0,
    };
    let top_speed = |max_speed| {
        let mut config = PlannerConfig::default();
        config.limits.max_speed = max_speed;
        let mut guide = LandingGuidance::new(Vector3::new(0.0, 0.0, 1.5), config);
        guide.update(0.0, &x, None).expect("a landing exists");
        let tf = guide.tf_abs().unwrap();
        (0..=400)
            .map(|i| guide.reference(tf * i as f64 / 400.0).unwrap().velocity.norm())
            .fold(0.0, f64::max)
    };
    assert!(top_speed(None) > 20.0);
    let limited = top_speed(Some(15.0));
    assert!(limited > 13.0 && limited <= 15.0, "{limited}");
}

/// Searching first gives the same touchdown time of flight as doing both at once, counted from the
/// later plan, whose path starts at the later state.
#[test]
fn time_of_flight_can_be_searched_before_the_first_plan() {
    let mut both = LandingGuidance::new(TGT, PlannerConfig::paper());
    both.update(0.0, &x0(), None).unwrap();
    let mut split = LandingGuidance::new(TGT, PlannerConfig::paper());
    split.search_time_of_flight(0.0, &x0(), None).unwrap();
    assert!(split.plan().is_none() && split.tf_abs().is_none());
    let later = VehicleState {
        position: x0().position + 0.8 * x0().velocity,
        ..x0()
    };
    split.update(0.8, &later, None).unwrap();
    let (a, b) = (both.tf_abs().unwrap(), split.tf_abs().unwrap());
    assert!((b - 0.8 - a).abs() < 1e-12, "{a} vs {b}");
    assert!((split.reference(0.8).unwrap().position - later.position).norm() < 1e-6);
    // With a plan in hand it changes nothing.
    split.search_time_of_flight(1.0, &x0(), None).unwrap();
    assert_eq!(split.tf_abs(), Some(b));
}

/// Leaning past the first plan's tilt limit must not end replanning.
#[test]
fn replans_may_start_beyond_the_first_plans_tilt() {
    let (s, c) = (0.5 * 14f64.to_radians()).sin_cos();
    let leaning = VehicleState {
        position: x0().position + Vector3::new(0.0, 0.0, -3.0),
        attitude: [c, 0.0, s, 0.0],
        ..x0()
    };
    let replan = |margin_deg: f64| {
        let mut config = PlannerConfig::paper();
        config.limits.tilt_max = 10f64.to_radians();
        config.replan_tilt_margin = margin_deg.to_radians();
        config.tof_margin_s = 0.75;
        let mut g = LandingGuidance::new(TGT, config);
        g.update(0.0, &x0(), None).unwrap();
        g.update(1.0, &leaning, None).unwrap()
    };
    assert!(matches!(replan(0.0), PlanStatus::KeptPrevious(_)));
    assert!(matches!(replan(10.0), PlanStatus::NewPlan(_)));
}
