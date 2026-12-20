# Porting planner F to Rust

**Done: [`planner_f`](planner_f).** Switching `vehicles/monarch/flight-software` and the sim to it is the remaining
follow-up ([README](README.md#integrating-planner-f-into-lander)). The notes below are the plan the
port followed.

## Where guidance stands

- **Intended flight guidance: planner F**, the landing algorithm in
  [`python/LANDING-ALGORITHM.md`](python/LANDING-ALGORITHM.md) (Python reference:
  `python/gtpl_guidance/landing.py`, `fcg.py`, `flat.py`). It plans the path of the vehicle's centre
  of percussion with one second-order cone program per plan, and every plan it accepts is flyable
  by the pure-TVC vehicle.
- **Interim flight guidance: `LosslessConvexification/rust_lossless`** (3DOF lossless
  convexification), used today by `vehicles/monarch/flight-software` and `sim/`. The research behind planner F
  concludes that lossless convexification cannot be exact for this vehicle: the set of flyable
  landings is not convex (upstream `AUDIT-2026-11.md`, summarised in section 5 of
  `LANDING-ALGORITHM.md`), and the 3DOF plans can ask for thrust below the minimum and direction
  changes the gimbal cannot make (upstream `solver/README.md`). The fixes on this branch (exact ZOH
  dynamics, second-order thrust bounds, linear pointing constraint, explicit solve status) make it a
  sounder interim solver, not a replacement for planner F.

Nothing here wires planner F into flight software or the sim yet.

## Plan

The detailed port plan is the upstream one, copied to [`python/PORTING.md`](python/PORTING.md).
Its section on planner F covers the module layout, problem sizes and timing. Notes for doing it in
this repository:

- Put the port next to `rust_lossless` (or in a new crate under `gnc/guidance/`) and keep
  `rust_lossless` building until the flight code switches over; `vehicles/monarch/flight-software` reaches guidance
  through the `GuidancePlanner` trait in `vehicles/monarch/flight-software/src/algorithms/mod.rs`.
- The program uses only zero, nonnegative and second-order cones, so Clarabel (already a dependency)
  is enough. Assemble the triplets the way `rust_lossless::LosslessSolver` does.
- Take vehicle numbers (mass, inertia, lever arm, thrust limits, Isp, gimbal range) from the
  `vehicle` crate (`vehicle/*.toml`), not from `python/gtpl_guidance/params.py`.
- The upstream plan describes the old `rust_lossless` ("baseline A": forward Euler, first-order
  thrust bounds, ball pointing cone). That description no longer matches the crate after this
  branch's fixes; `python/gtpl_guidance/lcvx3dof.py` still implements the old version as a baseline.
- Port the Python tests with each module and keep the Python suite as the oracle until the Rust port
  matches it.
