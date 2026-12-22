# guidance

Vehicle-agnostic guidance and trajectory optimization for GT Propulsive Landers.

## What is live

**Planner F** (the landing algorithm, [`python/LANDING-ALGORITHM.md`](python/LANDING-ALGORITHM.md))
is the intended flight guidance algorithm, ported to Rust in [`planner_f`](planner_f). Lossless
convexification cannot be exact for this pure-TVC vehicle (the set of flyable landings is not
convex), so `rust_lossless` is **interim** flight guidance until `vehicles/monarch/flight-software` and the sim switch
to `planner_f` (see [Integrating planner F](#integrating-planner-f-into-lander)).

| Path | Status |
|------|--------|
| [`LosslessConvexification/rust_lossless`](LosslessConvexification/rust_lossless) | **Interim flight guidance, in use.** 3DOF lossless-convexification powered-descent solver (Clarabel SOCP). `vehicles/monarch/flight-software` (`algorithms/guidance.rs`) and `sim/RocketSimulation/rust_rocket_sim` call `rust_lossless::LosslessSolver`. The canonical Rust guidance crate today. |
| [`planner_f`](planner_f) | **Planner F in Rust** (`LandingGuidance`): one Clarabel SOCP per replan, closed-form reference, per-plan limit check. Reproduces the Python reference to solver tolerance. Not wired into flight or sim yet. |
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
- Planner F is ported ([`planner_f`](planner_f)); switching `vehicles/monarch/flight-software` and the sim to it is
  follow-up work, below.

## Integrating planner F into Lander

Not done in the port's PR (Lander is changing on another branch). What the integration needs:

- **Inputs, every replan.** `LandingGuidance::update(t, &state, Some(actuators))` with the
  navigation state (position, velocity, body-to-world quaternion scalar first, body rate, mass; SI,
  world +z up) and the current gimbal angles and thrust, so each plan starts from where the gimbal
  is. Use the same absolute clock for `update` and `reference`.
- **Rate.** Replan at up to 10 Hz (one SOCP, about 25 ms of Clarabel time on a desktop, worst
  case 8 SOCPs when every fallback runs), in its own thread, and hand the new plan to the tracker
  when it is ready. Set `fallback_budget_s` to the replan period. The first call also chooses the
  time of flight (about 11 SOCPs): do it during the hover before descent. `update` stops replanning
  by itself in the last 0.6 s.
- **Outputs, every control tick.** `reference(t)` is closed form (about 1 us), so the controller
  can ask for its own instants instead of interpolating a table. Feed the tracker the **full
  reference**: position and velocity, body axis and its rate and acceleration (attitude and body
  rate feed-forward; the plan has zero roll), axial thrust and gimbal angle feed-forward, and mass.
  The current MPC tracks thrust magnitude only and uses an attitude reference of identity; that
  must change.
- **Errors.** `KeptPrevious` means keep flying the current plan. `Err` means there is no plan to
  fly (abort or hold).
- **Parameters.** `PlannerConfig::default()` reads `vehicles/monarch/vehicle.toml`. Set
  `eps_override` once eps is measured.

Before planner F flies (from the upstream `HANDOFF.md`):

1. Measure eps = J_t / (m L) at full, half and empty propellant. The vehicle file's corrected
   inertia gives about 0.54 m; the research used 1.35 m (pre-fix inertia). The planner assumes eps
   constant over a plan.
2. Check the real gimbal slew rate. The limit check assumes 100 deg/s; the sim plant's actuator
   gives about 86 deg/s (1.5 rad/s). If the real gimbal is slower than the plans need, turn on
   `slew` and re-run the Monte Carlo. Add gimbal and throttle slew limits to the vehicle files.
3. Make the tracker follow the full reference (attitude, rate and gimbal feed-forward), and fix the
   flight MPC's vehicle model: its frame-only inertia 6.65 kg m^2 and lever arm 0.286 m overstate
   angular authority (L / J_t) about 1.9 times against the vehicle file (25.1 kg m^2, 0.58 m),
   4.6 times against the research's pre-fix 63.6 kg m^2.
4. Decide the guidance Isp: the vehicle file has 209.5 s (what the plant realises), the research
   used 180 s.
5. Run the Monte Carlo (upstream `scripts/run_mc_flat.py`) in `rust_rocket_sim` with the real MPC,
   and choose the planning margins (440/920 N, 10 deg, +0.25 s) against measured tracking.

## Sibling libraries

[`navigation`](../navigation) · [`control`](../control)
