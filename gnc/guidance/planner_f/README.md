# planner_f

Rust port of **planner F**, the GTPL landing guidance
([`../python/LANDING-ALGORITHM.md`](../python/LANDING-ALGORITHM.md)). The Python package in
[`../python`](../python) is the reference implementation; this crate reproduces it to solver
tolerance.

Planner F plans the path of the centre of percussion y = r + eps b (b the body axis,
eps = J_t / (m L)). In y the pure-TVC vehicle moves like a point whose thrust is along its body
axis, so the dynamics are linear. A quintic spline for y (16 spans, 63 coefficients) is chosen by
**one second-order cone program per replan** (Clarabel; no initial guess, no iteration). Attitude,
body rate, gimbal angle and throttle follow in closed form (the flat map). Every plan that solves
and passes the dense limit check is flyable within the planning limits at every instant
(Theorem F, upstream `math/10-landing-proof.md`). It is sound, not complete: it sometimes refuses a
landing that exists.

## Use

```rust
use nalgebra::Vector3;
use planner_f::{Actuators, LandingGuidance, PlannerConfig, VehicleState};

let mut guide = LandingGuidance::new(Vector3::new(0.0, 0.0, 1.5), PlannerConfig::default());
// up to 10 Hz:
let status = guide.update(t, &VehicleState { position, velocity, attitude, body_rate, mass },
                          Some(Actuators { gimbal_theta, gimbal_phi, thrust_n }))?;
// every control tick:
let r = guide.reference(t_now).unwrap();   // position, velocity, acceleration, body_axis (+ rate,
                                           // accel), body_rate_world, throttle_n, axial_thrust_n,
                                           // gimbal_angle, thrust_world, mass, time_to_go
```

- `attitude` is the body-to-world quaternion, scalar first; world +z up, body +z along thrust.
- `update` returns `NewPlan`, `KeptPrevious` (replan infeasible, timed out or failed the check;
  the previous plan stays) or `Locked` (less than `lock_time_s` = 0.6 s to go). It returns an error
  only when there is no plan to fly (bad input, no feasible time of flight, or a first plan that
  failed). It never panics on solver failure.
- `search_time_of_flight` does the bisection below ahead of the first `update`, which is then one SOCP
  from a fresh state. Use it when the vehicle keeps flying during the search.
- First call: bisection on the time of flight (about 11 SOCPs), plus 0.25 s. The absolute touchdown
  time is then fixed and each replan solves over the remaining time.
- Fallbacks per replan: arrive-in-hover, then without it; then the final time extended by 0.25,
  0.5, 1.0 s (each with, then without, hover); then keep the previous plan.
  `fallback_budget_s` caps the chain's wall time (off by default, as in Python).
- Only Clarabel `Solved` is accepted (`AlmostSolved`, cvxpy's `optimal_inaccurate`, is refused),
  **and** every plan passes `check_limits` (401 points, physical limits) before it is used. The
  Python reference flies a first plan that fails the check; this port refuses it.
- The centred-gimbal touchdown rows and the hard landing position are always imposed (Python
  `centre_gimbal_at_td=True`, `soft_terminal=False`); they are not configurable.

## Parameters

`PlannerConfig::default()` takes the physical values from `vehicle::full_scale()`: wet/dry mass,
Isp, thrust 400 to 1000 N, gimbal 15 deg, and wet/dry transverse inertia and lever arm (linearly
interpolated in mass for eps). Gimbal and throttle slew limits (100 deg/s, 2000 N/s, used by the
check) are not in the vehicle files yet. Planning limits (`PlanningLimits`) default to
`params.PlannerConfig`: thrust 440 to 920 N (replans may use 420 to 960 N), gimbal 10 deg, tilt
20 deg, glide slope 10 deg. Keep these margins. `limits.max_speed` (off by default) limits the speed,
and `replan_tilt_margin` (0 by default) lets replans tilt further than the first plan.

`eps_override` fixes eps (for a measured value). `PlannerConfig::paper()` is the Python
`params.py` vehicle (J_t 63.6 kg m^2, L 0.589 m, eps 1.35 m, Isp 180 s, 80 kg) and exists to
reproduce the Python results. The corrected plant (`vehicles/monarch/vehicle.toml`, 25.10 kg m^2,
0.580 m) gives eps = 0.54 m.

## Validation

`cargo test -p planner_f` (unit tests, Python comparison, guidance behaviour); the closed-loop
tests are skipped in debug builds, run `cargo test -p planner_f --release` for them.

| Check | Python | Rust |
|---|---|---|
| Spline control polygons, design rows (S = 16) | scipy | equal to 1e-9 |
| 4 single SOCPs (`tests/test_flat.py` problems) | fuel 3.90296, 3.74796, 3.53398, 3.95308 kg | same to 1e-6 kg; coefficients within 1.1e-4 |
| Infeasible request (tf = 6 s) | refused | refused |
| `example_landing.py`, params.py | TOF 8.1875 s, fuel 3.70579 kg, bound 3.75802 kg, 11 TOF probes | identical; plan within 4.8e-6 m, 4.8e-6 m/s, 1.9e-4 N over 41 samples |
| same, vehicle crate | TOF 8.1562 s, fuel 3.07733 kg | identical; within 4.1e-6 m |
| Closed loop, no disturbances, 10 Hz replans (`sim6dof` port) | 0.03 cm, 0.212 m/s, 3.632 kg, 76 plans | 0.02 cm, 0.213 m/s, 3.632 kg, 76 plans |

`tests/data/python_reference.json` is written by `scripts/make_fixtures.py` from
`../python` (run it with that package's venv after changing either side).

`cargo run -p planner_f --release --example example_landing [-- paper]` prints the plan and timing.
One SOCP takes about 23 to 31 ms of Clarabel time in release on the development Mac (under load);
the Python wrapper of the same solver takes about 25 ms on the same problem.
