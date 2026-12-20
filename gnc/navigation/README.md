# navigation

Navigation and state estimation for GT Propulsive Landers (the "N" in GN&C): the filters that
estimate position, velocity, attitude and IMU biases from the IMU, position fixes (GPS/UWB),
magnetometer and height sensors.

## What's here

| Path | What it is |
|------|------------|
| [`estimation`](estimation) | The `Estimation` crate: the canonical 15-state error-state EKF, `no_std`, fixed-size nalgebra. Runs on the Teensy 4.1 (`vehicles/monoprop/firmware/flight-core`) and on the host (the full-scale Lander navigator, `vehicles/monarch/flight-software/src/algorithms/navigator.rs`). Has TRIAD start-up alignment, GPS lever arm, chi-square gates and a full host test suite. See its README. |

The heap-based `rust-ekf` crate (the Lander's old filter) and the older C++/Python/Java prototypes
(complementary, Madgwick, Mahony, Fourati, Euler EKFs, sensor simulation scripts) were moved to
[`legacy/navigation`](../../legacy/navigation), together with a list of the bugs found in them.
Nothing builds against them any more. Do not use them for new work.

## Running the tests

From the repository root (needs OpenBLAS; see the root README):

```bash
cargo test -p Estimation      # the filter's unit, scenario and NEES tests
cargo test -p Lander          # the navigator that uses it
```

From `vehicles/monoprop/firmware/`, `cargo build-teensy` checks that it still builds for the Teensy.

## Open items

- **Magnetic reference field**: `env.rs` holds a placeholder field. Set it from the World Magnetic
  Model for the test site before flying on real data.
- **IMU noise**: datasheet values; replace with an Allan-deviation characterization of the flight IMU.
- **Attitude transition**: first-order; use the exact exponential at high rates if needed.
