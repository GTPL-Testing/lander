# guidance

Vehicle-agnostic guidance and trajectory optimization for GT Propulsive Landers.

## What is live

| Path | Status |
|------|--------|
| [`LosslessConvexification/rust_lossless`](LosslessConvexification/rust_lossless) | **Canonical, in use.** 3DOF lossless-convexification powered-descent solver (Clarabel SOCP). `flight/lander` (`algorithms/guidance.rs`) and `sim/RocketSimulation/rust_rocket_sim` call `rust_lossless::LosslessSolver`. |
| [`LosslessConvexification/lossless_compare`](LosslessConvexification/lossless_compare) | Research. ZOH vs Chebyshev pseudospectral (CGL) comparison study, with its plotting scripts and truth fixtures. Not used by flight code. |
| [`LosslessConvexification/python_imp`](LosslessConvexification/python_imp) | Original cvxpy prototype of the lossless solver. Kept for reference. |
| [`python/gtpl_guidance`](python) | Python reference implementations of the newer planners (planner F landing algorithm, planner B attitude-aware guidance, 6DOF SCvx baseline, certificates), copied from `GTPL-Testing/lossless-navigation-paper`. Not yet ported to Rust; see [PORTING.md](PORTING.md). |

Vehicle numbers (masses, thrust limits, Isp, gimbal range) come from the [`vehicle`](../../vehicle)
crate. `LosslessSolver::from_vehicle(&vehicle::VehicleParams::full_scale())` fills them in.

## Tests

From the repository root:

```sh
cargo test -p rust_lossless -p lossless_compare
```

Python reference planners (needs numpy, scipy, cvxpy, clarabel, casadi, pytest):

```sh
cd gnc/guidance/python && OMP_NUM_THREADS=1 python3 -m pytest -q
```

## Status

- `rust_lossless` uses exact zero-order-hold dynamics, the Acikmese second-order lower-thrust bound
  with the log-mass box, a linear pointing constraint and optional glide-slope cones (elevation
  angle, off by default). `solve()` reports an explicit `SolveStatus` and honours `timeout`.
- The 3DOF plans still assume the thrust can point anywhere inside the gimbal cone instantly; the
  Python planners in `python/` model the attitude dynamics and are the intended successor.
- Porting planner F (or B) to Rust is follow-up work: [PORTING.md](PORTING.md).

## Sibling libraries

[`navigation`](../navigation) · [`control`](../control)
