# gnc/control

Control algorithms for GT Propulsive Landers.

## What is live

| Path | Status |
|------|--------|
| `MPC/` (crate `MPC`) | **Canonical.** Nonlinear MPC for the TVC lander. Used by `vehicles/monarch/flight-software` (`mpc_main`, SQP with a projected-Newton QP) and by `sim` (`OpEnSolve`, one SQP step solved with OpEn PANOC). |
| `LQR/` | MATLAB LQR design scripts (symbolic Jacobians, `dlqr`). Reference only; MATLAB is needed to run them and they are not in CI. `calculateLQRNum_test.m` is stale (see its header). |

RCS: the canonical RCS controller is `vehicles/monarch/flight-software/src/algorithms/rcs.rs`. The old stand-alone
`rcs` crate, the Python/C++/MATLAB prototypes and the MATLAB Coder output moved to the private
[`archive`](https://github.com/GTPL-Testing/archive) repo (`control/`). The Python NMPC prototype used by the training exercises is in
[`training/controls/MPC-python/`](../../training/controls/MPC-python).

## MPC crate

State `x` (13): `[x, y, z, qx, qy, qz, qw, vx, vy, vz, wx, wy, wz]`, world z up, scalar-last
quaternion. Control `u` (3): `[gimbal_theta, gimbal_phi, thrust]`.

- **Cost.** `J = sum e_k' Q e_k (k = 1..N-1) + e_N' QN e_N + sum (u_k - u_ref,k)' R (u_k - u_ref,k)`.
  `u_ref` is hover (zero gimbal, thrust `m_k g`) along the predicted mass profile. The QP is
  the Gauss-Newton model of `J / 2`, and the line search uses the same `J`, so a QP descent
  step is a descent direction of the nonlinear cost.
- **Quaternion error** is sign invariant: inputs are canonicalised to `qw >= 0`, the error is
  `s q - q_ref` with `s = sign(q . q_ref)`.
- **Plant model.** `PlantModel` holds mass, dry mass, inertia, lever arm, `mdot = T / (Isp g0)`
  and gravity. `PlantModel::from_vehicle(&VehicleParams, mass)` interpolates lever arm and
  inertia between the dry and wet values in `vehicle/*.toml`. Mass depletion is part of the
  prediction model (internal 14th state). The legacy entry points (`mpc_main`, `OpEnSolve`,
  `OpEnSolveWithPrev`, `dynamics`) use `PlantModel::full_scale(mass, moi)`: the full-scale
  vehicle file for lever arm, dry mass and Isp, with the caller's mass and inertia.
- **Status.** `MPCDebugInfo.status: MpcStatus` is one of `Converged`, `MaxIterations`,
  `LineSearchFailed`, `SolverFailed`, `InvalidInput`. `status.is_optimized()` is true for the
  first two. On the others the returned sequence is the bound-projected warm start (zeros for an
  empty horizon). Nothing in the solve path prints or panics on bad numerics.
- **Entry points with diagnostics:** `mpc_step(.., &PlantModel, dt)` (SQP) and
  `OpEnSolveWithPlant(.., &PlantModel, ..)` (PANOC).
- **Horizon.** With the full-scale inertia a 1 s horizon is too short to stabilise the lateral
  (tilt, then translate) mode; 2 s works (see the closed-loop test). `vehicles/monarch/flight-software` uses
  N = 10 at 0.2 s.

Tests (`cargo test -p MPC`): `Su` against an independent recurrence and nonlinear finite
differences (with depletion on), QP gradient against finite differences of the nonlinear cost,
terminal weighting, quaternion sign invariance, SQP descent, N = 0 and bad input, plant
parameters from the vehicle file, and closed loop on the model for both solvers.

Demo: `cargo run --release -p MPC` flies the full-scale vehicle against a noisy Euler "truth"
plant and writes `mpc_*.png` to the current directory.

## Running

```sh
cargo test -p MPC
cargo run --release -p MPC
```

## Open items

- Tune Q/R for the new hover-referenced input cost in `vehicles/monarch/flight-software` (`control.rs`) and `sim`.
- `vehicles/monoprop/ground-control/src/mpc_crate.rs` is an old fork of this crate with the
  pre-fix cost and build_Su; it should depend on this crate instead.
- Inertia and lever arm are held constant over the horizon (updated each solve).
- The flight loop's exponential filter on `u_apply` (sim) is outside the model.
