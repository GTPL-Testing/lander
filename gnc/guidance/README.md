# guidance

Vehicle-agnostic guidance and trajectory optimization for GT Propulsive Landers.

## What is live

**Planner F** (the landing algorithm, [`python/LANDING-ALGORITHM.md`](python/LANDING-ALGORITHM.md))
(CoP-SOCP in the paper), ported to Rust in [`planner_f`](planner_f), flies Monarch's descents. Lossless
convexification cannot be exact for this pure-TVC vehicle (the set of flyable landings is not
convex), but planner F only plans landings, so `rust_lossless` still flies the ascent and is the
backup when planner F finds no landing.

| Path | Status |
|------|--------|
| [`LosslessConvexification/rust_lossless`](LosslessConvexification/rust_lossless) | **Flies the ascent; backup for descents.** 3DOF lossless-convexification powered-descent solver (Clarabel SOCP). `vehicles/monarch/flight-software` (`algorithms/guidance.rs`) and `sim/RocketSimulation/rust_rocket_sim` call `rust_lossless::LosslessSolver`. |
| [`planner_f`](planner_f) | **Planner F in Rust** (`LandingGuidance`): one Clarabel SOCP per replan, closed-form reference, per-plan limit check. Reproduces the Python reference to solver tolerance. **Flies Monarch's descents** (`algorithms/landing.rs`). |
| [`python/gtpl_guidance`](python) | **Python reference implementations**, copied from `aiaa-research/lossless-navigation` (formerly the `lossless-navigation-paper` repo): planner F (`landing.py`, the oracle for `planner_f`), planner B, the 6DOF SCvx baseline, certificates and a 6DOF simulator. |
| [`LosslessConvexification/lossless_compare`](LosslessConvexification/lossless_compare) | Research. ZOH vs Chebyshev pseudospectral (CGL) comparison study, with its plotting scripts and truth fixtures. Not used by flight code. |
| [`LosslessConvexification/python_imp`](LosslessConvexification/python_imp) | Original cvxpy prototype of the lossless solver. Kept for reference. |

Vehicle numbers (masses, thrust limits, Isp, gimbal range) come from the [`vehicle`](../../vehicle)
crate. `LosslessSolver::from_vehicle(&vehicle::VehicleParams::full_scale())` fills them in.

## Tests

From the repository root:

```sh
cargo test -p rust_lossless -p lossless_compare
cargo test -p planner_f --release      # release also runs the closed-loop tests
```

Python reference planners (needs numpy, scipy, cvxpy, clarabel, casadi, pytest; setup with uv in
[python/README.md](python/README.md)):

```sh
cd gnc/guidance/python && OMP_NUM_THREADS=1 python3 -m pytest -q
```

## Status

- `rust_lossless` uses exact zero-order-hold dynamics, the Acikmese second-order lower-thrust bound
  with the log-mass box, a linear pointing constraint and optional glide-slope cones (elevation
  angle, off by default). `solve()` reports an explicit `SolveStatus` and honours `timeout`.
- Its 3DOF plans still assume the thrust can point anywhere inside the gimbal cone instantly, which
  the vehicle cannot do; planner F models the coupled attitude and gimbal dynamics exactly.

## Planner F in Lander

`vehicles/monarch/flight-software/src/algorithms/landing.rs` runs planner F for `Descent`, with these
choices on top of the paper's (each is a constant there, with its reason):

- The first call only searches for the time of flight; the next call plans from the state at that
  moment. A plan made from the state the search started at would begin about 0.8 s in the past.
- The first plan may tilt 10 deg, replans 20 deg, and the time of flight gets 0.75 s of margin. If the
  hover leans too far for that, the first plan gets the full 20 deg.
- It replans at 2 Hz and stops 0.8 s before touchdown or 1 m above the target height.
- Plans start from a centred gimbal, and keep to the FSM's speed limit.

The MPC tracks the planned position, velocity, attitude and body rate. It does not use the planned
thrust and gimbal as feed-forward yet.

Before planner F flies on the real vehicle (from the upstream `HANDOFF.md`):

1. Measure eps = J_t / (m L) at full, half and empty propellant. The vehicle file's corrected
   inertia gives about 0.54 m; the research used 1.35 m (pre-fix inertia). The planner assumes eps
   constant over a plan.
2. Check the real gimbal slew rate. The limit check assumes 100 deg/s; the sim plant's actuator
   gives about 86 deg/s (1.5 rad/s). If the real gimbal is slower than the plans need, turn on
   `slew` and re-run the Monte Carlo. Add gimbal and throttle slew limits to the vehicle files.
3. Give the tracker the planned gimbal and thrust as feed-forward, and fix the optional
   `monarch()` profile's vehicle model: its frame-only inertia 6.65 kg m^2 and lever arm 0.286 m overstate
   angular authority (L / J_t) about 1.9 times against the vehicle file (25.1 kg m^2, 0.58 m),
   4.6 times against the research's pre-fix 63.6 kg m^2.
4. Decide the guidance Isp: the vehicle file has 209.5 s (what the plant realises), the research
   used 180 s.
5. Time the solves on the Jetson. The Monte Carlo in `rust_rocket_sim` flies the real MPC with assumed
   solve times (0.8 s for the search, 0.2 s per plan).

## Sibling libraries

[`navigation`](../navigation) · [`control`](../control)
