# Porting the Python planners to Rust (follow-up)

The canonical guidance crate is `LosslessConvexification/rust_lossless` (3DOF lossless
convexification, used by `flight/lander` and `sim/`). The newer planners in
[`python/gtpl_guidance`](python/README.md) (planner F in `landing.py`/`fcg.py`, planner B in
`aacg.py`, baseline S in `scvx6dof.py`, and the certificates in `certify.py`/`flatcert.py`) exist
only as Python reference implementations.

Porting them to Rust is **not done** and is tracked as follow-up work. Starting points:

- The detailed plan written with the planners: `solver/PORTING.md` in
  `GTPL-Testing/lossless-navigation-paper` (module layout, problem sizes, cone types). It predates
  the `rust_lossless` fixes on this branch: `rust_lossless` now uses exact ZOH dynamics, the
  second-order lower-thrust bound and a linear pointing constraint, so the "baseline A" it
  describes (forward Euler, first-order bounds, ball pointing cone) no longer matches the crate.
- Every SOCP in the planners uses only zero, nonnegative and second-order cones, so Clarabel (already
  a dependency) is enough. Assemble the triplets the way `rust_lossless::LosslessSolver` does.
- Vehicle numbers should come from the `vehicle` crate (`vehicle/*.toml`), not from
  `python/gtpl_guidance/params.py`.
- Port the Python tests alongside each module and keep the Python suite as the oracle until the
  Rust port matches it.
