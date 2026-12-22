# vehicles

Everything specific to one vehicle lives in that vehicle's folder. Code every vehicle shares stays
outside: navigation, control and guidance (`gnc/`), the simulator (`sim/`), the ground station and
test stand (`ground/`), and the parameter and IMU crates (`crates/`). Each vehicle reads its numbers
from its own `vehicle.toml` through the `vehicle` crate, so nothing else should hard-code them.

| Folder | Vehicle | What is in it |
|---|---|---|
| [`monoprop/`](monoprop) | Test 1 electric prototype: Teensy 4.1, stacked contra-rotating props, two-axis TVC | `vehicle.toml`, `firmware/` (Teensy, flight core, ESP32 radio bridge), `ground-control/` (the laptop MPC that flies it), `electronics/` (KiCad boards) |
| [`monarch/`](monarch) | Full-scale 1000 N N2O / paraffin hybrid lander | `vehicle.toml`, `flight-software/` (the `Lander` crate for the Jetson), `propulsion/` (engine design, CEA, nozzle, relief, P&ID) |
| [`dragonfly/`](dragonfly) | Placeholder for the next vehicle | `README.md` and a commented `vehicle.toml` template |

Shared pieces each vehicle uses, and where they are:

| Piece | Monoprop | Monarch |
|---|---|---|
| Estimator | `gnc/navigation/estimation` (compiled into the Teensy firmware) | `gnc/navigation/estimation` (inside `flight-software`) |
| Controller | `monoprop/ground-control/src/mpc_crate.rs` (runs on the laptop) | `gnc/control/MPC` |
| Guidance | short hover/land profiles in `monoprop/ground-control` | `gnc/guidance` (`planner_f` for descents, LCvx for ascent) |
| Simulator plant | `sim/RocketSimulation/rust_rocket_sim/src/monoprop*.rs` | `sim/RocketSimulation/rust_rocket_sim` (default plant) |
| Ground station | `monoprop/ground-control` | `ground/` (GUI, bridge) |
| Test stand | none | `ground/stand` (config, sequences, Arduino sketch), `ground/crates/gs-stand` |
| Test data | none yet | the `Testing` repo |

## Exporting one vehicle for a test or launch

```bash
python3 tools/export_vehicle.py monoprop
python3 tools/export_vehicle.py monarch
python3 tools/export_vehicle.py monarch --no-build   # skip building
```

This writes `export/<vehicle>_<date>_<commit>/` and a `.tar.gz` of it with:

- `MANIFEST.md`: the exact commit, the build commands, toolchain versions and a SHA-256 for every file;
- `params/`: the vehicle file, the configs the firmware and ground programs read, stand config and sequences;
- `docs/`: the vehicle's READMEs and the team action items;
- `bin/`: the built firmware image (`.hex` for the Teensy) and the flight and ground programs;
- `source/`: the source code those were built from.

It refuses to run with uncommitted changes, so the commit in the manifest is exactly what was built.
What goes into each bundle is listed in `vehicles/<name>/export.toml`.

## Adding a vehicle

1. Copy `dragonfly/` to `vehicles/<name>/` and fill in `vehicle.toml`.
2. Add a constructor for it in `crates/vehicle/src/lib.rs` (like `vehicle::monoprop()`).
3. Put its firmware and flight software in its folder, depending on the shared crates in `gnc/`.
4. Write its `export.toml`.

## Build and test

From the repository root:

```bash
cargo test --workspace                                    # everything on the host
cargo test -p Lander                                      # Monarch flight software only
cargo test -p GroundControl --features firmware-tests     # monoprop ground control with the firmware in the loop
cd vehicles/monoprop/firmware && cargo test -p monoprop-flight-core -p monoprop-common && cargo build-teensy
```

`GroundControl`'s firmware-in-the-loop tests link the Teensy firmware crate, whose `no_std` panic
handler conflicts with `std` when the whole workspace is built together, so they sit behind the
`firmware-tests` feature and run in CI as a separate step.

`LICENSE` (MPL-2.0) covers the code that came from `monoprop-flight-software`.

## Should flight-core's FSM replace the Lander FSM?

Recommendation: **not now; converge on flight-core later, with Lander as the host shell around it.**

There are two flight state machines with the same job. `vehicles/monoprop/firmware/flight-core` (`FlightCore`) is
`no_std`, `f32`, generic over its navigator, guidance and controller, uses integer microsecond time,
and has typed errors (`FlightError`, `TerminationReason`), a `Ready` phase, a tethered-hover mission
mode, and external guidance and control authority (MPC sequences computed off-board). `Lander`'s
`FlightStateMachine` is `std`, `f64`, uses boxed trait objects, owns the MCAP recording, the
vehicle mass and engine model and the ground-link command handling, and is what the simulator drives.

Having one state machine is the right end state: phase logic, interlocks and termination rules
should not be written twice, and flight-core's version runs on both the Teensy and the Jetson. But
replacing Lander's FSM today would lose behaviour flight-core does not have yet and would break the
simulator, which is the only closed-loop test of the full stack:

* Lander's preflight interlocks (arming refused on stale IMU, degraded navigation, no position fix,
  no pressures or excessive tilt; an Armed vehicle disarms on a pad fault) and phase-gated
  termination added in this branch.
* The vehicle mass, engine and TVC model (`Lander::vehicle`) with mass depletion and lever arm, and
  the attitude reference from the guidance thrust direction.
* Asynchronous LCvx guidance with plan-time stamping, MCAP diagnostics, and the `gs-protocol`
  command set.

Suggested path: (1) port those behaviours into flight-core with tests, (2) give flight-core an `f64`
(or generic scalar) build or an adapter so the Lander algorithms plug in, (3) make Lander's FSM a thin
wrapper that owns I/O, recording and telemetry and delegates phase logic to `FlightCore`, (4) switch
the simulator over and delete the duplicate logic. Do it as its own change, with the simulator
results compared before and after.
