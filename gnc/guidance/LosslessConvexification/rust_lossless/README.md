# `rust_lossless`

The canonical 3DOF lossless-convexification guidance solver. `vehicles/monarch/flight-software` and
`sim/RocketSimulation/rust_rocket_sim` use it as `rust_lossless::LosslessSolver`. The formulation
and usage are documented in [../README.md](../README.md).

## Files

- `src/lossless.rs`: `LosslessSolver`, `TrajectoryResult`, `SolveStatus`, `SolveRunResult`,
  `SolveMetrics` and the unit tests.
- `src/lib.rs`: re-exports `lossless::*`.
- `src/main.rs`: runs one solve on the full-scale vehicle (`vehicles/monarch/vehicle.toml`) and writes
  `generated/trajectory.csv` (git-ignored).

## Commands

```sh
cargo test -p rust_lossless
cargo run -p rust_lossless
python3 ../lossless_compare/scripts/inspect_rust_lossless.py generated/trajectory.csv
python3 ../lossless_compare/scripts/inspect_rust_lossless_3d.py generated/trajectory.csv
python3 ../lossless_compare/scripts/inspect_rust_lossless_control.py generated/trajectory.csv
```

The plotting scripts write PNGs next to the CSV.

## Logging

The library does not print. It logs attempt failures and pass results through `tracing` at debug
level; install a subscriber (for example `tracing_subscriber::fmt::init()`) in the binary to see
them.
