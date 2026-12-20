# navigation

Navigation and state estimation for GT Propulsive Landers (the "N" in GN&C): the filters that
estimate position, velocity, attitude and IMU biases from the IMU, position fixes (GPS/UWB),
magnetometer and height sensors.

## What's here

| Path | What it is |
|------|------------|
| [`AttitudeEstimation/rust-ekf`](AttitudeEstimation/rust-ekf) | Rust crate `rust-ekf` (workspace member). The live filter is `es_ekf::ErrorStateKalmanFilter<models::full_state_esekf::RocketState>`, a quaternion error-state EKF used by the Lander navigator (`flight/lander/src/algorithms/navigator.rs`). Also contains `bare_es_ekf`, a no-heap template, and `constants` (mag reference field, VN-200 noise). |

The older C++/Python/Java prototypes (complementary, Madgwick, Mahony, Fourati, Euler EKFs, sensor
simulation scripts) were moved to [`legacy/navigation`](../../legacy/navigation), together with a
list of the bugs found in them. Do not use them for new work.

## Relation to the `Estimation` crate

The team's long-term canonical estimator is the `no_std` `Estimation` crate (fixed-size nalgebra,
runs on the Teensy 4.1 and the host), which is being brought into `crates/estimation` and wired
into the Lander by a parallel change. Once that lands:

- The Lander navigator moves from `rust-ekf`'s `es_ekf` to `Estimation`.
- `rust-ekf`'s `bare_es_ekf` module is a near-duplicate of `Estimation` (same 15-state ES-EKF,
  Joseph update, reset Jacobian, Cholesky solve, gates, TRIAD alignment) and can be retired.
- `es_ekf` / `RocketState` stay useful as a heap-based reference and for the replay tools until
  nothing depends on them.

## Running the tests

From the repository root (needs OpenBLAS; see the root README):

```bash
cargo test -p rust-ekf                       # all rust-ekf tests
cargo test -p rust-ekf --lib es_ekf          # just the live filter's tests
cargo run  -p rust-ekf --bin esekf_test      # replay src/testing/flight_data.csv
cargo run  -p rust-ekf --bin esekf_fault_test
cargo test -p Lander                         # the navigator that uses it
```

## Status

The live ES-EKF has: VN-200 datasheet process noise, bounded initial covariance, magnetometer
and barometer updates, NaN/Inf rejection, optional chi-square gating, Joseph-form covariance update
with symmetrization, the error-state reset Jacobian, and a Cholesky solve that skips the update
(leaving P unchanged) when the innovation covariance is not positive definite. Unit tests cover
the Jacobians against finite differences, covariance symmetry/PSD, singular S, the reset,
static-attitude convergence and a replay of the recorded flight fixture.

## Open items

- **GPS lever arm**: `RocketState` assumes the antenna is at the IMU (`TODO(lever-arm)` in
  `full_state_esekf.rs`). `Estimation` has `update_gps_offset`.
- **Magnetic reference field**: `constants::MAG_FIELD_WORLD` is the simulator's field, not the
  test site's. Set it from the World Magnetic Model before flying on real data.
- **IMU noise**: datasheet values; replace with an Allan-deviation characterization of the flight IMU.
- **Lander navigator tuning** (in `flight/lander`, not changed here): it builds an ad-hoc diagonal
  Q (0.001 to 0.005 per step) instead of `RocketState::process_noise(dt)`, and its magnetometer R
  uses the noise density (14 nT) as a per-sample sigma, where the replay tools use about 2.4e-7 T.
  Moot once the navigator moves to `Estimation`, otherwise worth fixing there.
- **Attitude transition**: first-order `I - skew(w) dt`; use the exact exponential at high rates.
- **No static alignment** in `es_ekf` (starts at identity attitude); `Estimation`/`bare_es_ekf` have TRIAD.
- **No position truth** in `flight_data.csv`, so position accuracy is not evaluated.
- Retire `bare_es_ekf` (and eventually `es_ekf`) once the Lander runs on `Estimation`.
