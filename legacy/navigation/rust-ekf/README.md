# rust-ekf (retired)

> Retired. The Lander navigator now uses the `Estimation` crate in `gnc/navigation/estimation`,
> and this crate is no longer a workspace member, so the `cargo` commands below no longer run as
> written. Kept for reference only.

Rust error-state Kalman filters (ES-EKF) for GT Propulsive Landers navigation.

- **`es_ekf` + `models::full_state_esekf`** (live): a heap-based (`ndarray`) quaternion ES-EKF,
  `ErrorStateKalmanFilter<RocketState>` (alias `RocketESEKF`), used by the Lander navigator
  (`flight/lander/src/algorithms/navigator.rs`). 16-number nominal state, 15-number error state,
  IMU-driven predict, position / magnetometer / barometer updates. See [ES_EKF.md](ES_EKF.md).
- **`bare_es_ekf`**: a no-heap, `core`-only version on fixed-size nalgebra matrices. See
  [below](#bare-es-ekf-template-bare_es_ekf).
- **`constants`**: the one copy of the world magnetic field and the VN-200 noise constants.

The old Euler-angle EKF (`ekf` module, altitude/attitude/xy-position models and the
`attitude_test` binary) was removed: nothing used it, and the ES-EKF replaces it.

## Project structure

```
src/
├── lib.rs                   # Library root and public API
├── constants.rs             # Mag reference field, VN-200 noise constants
├── es_ekf/                  # Error-state EKF (see ES_EKF.md)
│   ├── filter.rs            # ErrorStateKalmanFilter: predict, gated Joseph update, reset
│   ├── model.rs             # ESEKFModel trait
│   └── tests.rs             # Covariance, singular-S, reset, convergence and replay tests
├── models/
│   └── full_state_esekf.rs  # RocketState: 15-state INS model for the ES-EKF
├── bare_es_ekf/             # No-heap ES-EKF template (no std)
│   ├── math.rs              # Linear algebra and rotation helpers
│   ├── model.rs             # BareESEKFModel trait
│   ├── filter.rs            # BareESEKF: predict, gated update, injection, reset
│   ├── full_state.rs        # FullState: 15-state INS model, TRIAD alignment, VN-200 noise
│   └── system_test.rs       # System test: simulated flights with faults
└── testing/
    ├── flight_data.csv      # Recorded IMU + magnetometer + reference attitude (replay fixture)
    ├── esekf_test.rs        # Replay driver (binary: esekf_test) -> esekf_output.csv
    ├── esekf_fault_test.rs  # Fault-injection replay (binary: esekf_fault_test)
    └── *.py                 # Plotting scripts; write PNG/GIF to testing/outputs/ (gitignored)
```

## Tests

From the repository root:

```bash
cargo test -p rust-ekf                       # all unit tests (the bare_es_ekf system test takes ~1-2 min in debug)
cargo test -p rust-ekf --lib es_ekf          # just the es_ekf / RocketState tests
cargo run -p rust-ekf --bin esekf_test       # replay flight_data.csv, writes src/testing/esekf_output.csv
cargo run -p rust-ekf --bin esekf_fault_test # fault scenarios, writes src/testing/esekf_fault_output.csv
```

The crate links OpenBLAS (ndarray's `blas` feature is on across the workspace); see the root README.

## Error-State EKF (ES-EKF)

The filter tracks attitude as a unit quaternion in a 16D **nominal state** and runs the Kalman filter
on a minimal 15D **error state** (`[dp, dv, dtheta, da_b, dw_b]`), avoiding gimbal lock and the
unit-norm problems of a direct quaternion EKF.

- Fast loop: `predict(&imu, dt) -> bool` integrates accel + gyro (refuses NaN input or bad dt).
- Slow loop: `update(&z, &r)`, `update_with(&z, &pred, &h, &r)` or
  `update_gated(..., gate)` return an `UpdateOutcome` (`Fused { nis }`, `RejectedNonFinite`,
  `RejectedGate { nis }`, `RejectedSingular`).
- Covariance: Joseph form, symmetrized, rotated by the model's `reset_jacobian` after injection; a
  non-positive-definite innovation covariance skips the update and leaves P unchanged.

See **[ES_EKF.md](ES_EKF.md)** for the math, its code mapping, usage and open items.

## Bare ES-EKF template (`bare_es_ekf`)

`src/bare_es_ekf/` is an error-state EKF written for bare-metal targets: every matrix is a fixed-size
nalgebra type (no heap, no `ndarray`), and it only uses `core` and nalgebra, so the same files build for a
PC and for a microcontroller It mirrors the structure of `es_ekf/`:

- `model.rs`: the `BareESEKFModel<E>` trait (E = error-state size): nominal propagation, the transition
  Jacobian F, the process noise Q, error injection and the covariance reset.
- `filter.rs`: the generic `BareESEKF<Model, E>`: `predict(&input, dt)` and
  `update(&innovation, &H, &R, gate) -> UpdateOutcome`, with non-finite rejection, chi-squared gating,
  a Cholesky solve, the Joseph form, injection and the reset `P <- G P Gᵀ`.
- `full_state.rs`: `FullState`, the reference model: 15-state INS (position, velocity, attitude, accelerometer
  and gyro biases) driven by the IMU, with position (GPS/UWB), magnetometer and height (barometer/lidar)
  updates, TRIAD alignment and the VN-200 noise model. ENU navigation frame.
- `math.rs`: the matrix and rotation helpers it needs.

```rust
use rust_ekf::bare_es_ekf::*;

let model = FullState::new(ImuSpec::vn200(200.0));          // IMU noise model at 200 Hz
let Some(mut filter) = FullStateESEKF::align(model, &accel0, &mag0, &pos0, 0.5) else { return };

filter.predict(&ImuSample { accel, gyro }, dt);              // every IMU sample
filter.update_position(&position, 0.5);                      // when a position fix arrives
filter.update_mag(&mag, 0.02);                               // magnetometer (only its direction is used)
filter.update_height(height, 0.1);                           // barometer / lidar

let x = filter.get_state();                                  // x.p, x.v, x.q, x.ab, x.wb
```

**A new estimator:** copy `full_state.rs`, define your nominal state, input and dynamics, implement
`BareESEKFModel<E>` for your model, add each sensor as a method in an `impl BareESEKF<YourModel, E>` block
that calls `self.update(...)`, and add your scenario to `system_test.rs`.

**Test:** `cargo test -p rust-ekf --lib bare_es_ekf -- --nocapture` runs one system test: simulated flights with VN-200
noise and random biases (checked for accuracy and NEES consistency), a 30 m position glitch, a 10 s position
dropout, and NaN / degenerate input. About a minute in a debug build.

**Relation to the `Estimation` crate.** `bare_es_ekf` duplicates the team's canonical no_std
estimator, the `Estimation` crate (being brought into `gnc/navigation/estimation`): same 15-state error state
and ENU frame, same VN-200 noise model and magnetic reference, same Joseph update, reset Jacobian,
Cholesky solve, chi-square gates and TRIAD alignment. `Estimation`'s README records that a later
monoprop-flight-software commit replaced Estimation with a copy of this module. Differences:
`bare_es_ekf` is generic over a `BareESEKFModel<E>` trait, while `Estimation` is a concrete 15-state
filter with more sensors (GPS lever arm, lidar), f32 telemetry helpers and a per-file unit-test suite.
New flight work should use `Estimation`; `bare_es_ekf` is kept for now as a template.

## References

- [Joan Sola, "Quaternion kinematics for the error-state Kalman filter"](https://arxiv.org/abs/1711.02508) (basis for both ES-EKFs; see [ES_EKF.md](ES_EKF.md))
