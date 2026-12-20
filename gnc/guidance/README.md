# guidance

Vehicle-agnostic guidance and trajectory optimization for GT Propulsive Landers.

## What is live

**Planner F** (the landing algorithm, [`python/LANDING-ALGORITHM.md`](python/LANDING-ALGORITHM.md))
is the intended flight guidance algorithm. Lossless convexification cannot be exact for this
pure-TVC vehicle (the set of flyable landings is not convex), so `rust_lossless` is **interim**
flight guidance until planner F is ported to Rust, which is a separate follow-up
([PORTING.md](PORTING.md)).

| Path | Status |
|------|--------|
| [`LosslessConvexification/rust_lossless`](LosslessConvexification/rust_lossless) | **Interim flight guidance, in use.** 3DOF lossless-convexification powered-descent solver (Clarabel SOCP). `flight/lander` (`algorithms/guidance.rs`) and `sim/RocketSimulation/rust_rocket_sim` call `rust_lossless::LosslessSolver`. The canonical Rust guidance crate today. |
| [`python/gtpl_guidance`](python) | **Python reference implementations**, copied from `GTPL-Testing/lossless-navigation-paper`: planner F (`landing.py`, intended flight algorithm), planner B, the 6DOF SCvx baseline, certificates and a 6DOF simulator. Not yet ported to Rust. |
| [`LosslessConvexification/lossless_compare`](LosslessConvexification/lossless_compare) | Research. ZOH vs Chebyshev pseudospectral (CGL) comparison study, with its plotting scripts and truth fixtures. Not used by flight code. |
| [`LosslessConvexification/python_imp`](LosslessConvexification/python_imp) | Original cvxpy prototype of the lossless solver. Kept for reference. |

Vehicle numbers (masses, thrust limits, Isp, gimbal range) come from the [`vehicle`](../../vehicle)
crate. `LosslessSolver::from_vehicle(&vehicle::VehicleParams::full_scale())` fills them in.

## Tests

From the repository root:

```sh
cargo test -p rust_lossless -p lossless_compare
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
- Porting planner F to Rust and switching `flight/lander` to it is follow-up work:
  [PORTING.md](PORTING.md).

## Sibling libraries

[`navigation`](../navigation) · [`control`](../control)
