# flight

Vehicle-side flight software that runs on a host computer (the Jetson) and the ground station that
talks to it. Everything here is a member of the root Cargo workspace.

| Path | What it is | Status |
|------|------------|--------|
| [`lander/`](lander/README.md) | `Lander` crate: the full-scale lander's flight software (flight state machine, ES-EKF navigator, LCvx guidance, MPC, RCS, actuator limits, MCAP recording, ground link) and the `Lander` binary | live |
| [`ground-control/`](ground-control/README.md) | `GroundControl` crate: prototype ground station for the monoprop stand (ESP32/Teensy link, checkout, Lossless/MPC integration) | live (prototype) |
| `docs/` | The original MonopropUAV README (team Drive links) | reference |

Related code elsewhere in the repo:

| Path | What it is |
|------|------------|
| `gnc/navigation/estimation` | `Estimation`: the canonical ES-EKF (15-state error, 16-state nominal). `Lander` navigates with it and the Teensy firmware uses it (no_std) |
| `crates/imu` | IMU driver traits, the VN-300 driver and its emulator |
| `vehicle` | Vehicle parameters (masses, inertia, thrust range, Isp, gimbal limit, lever arm). `Lander` takes its defaults from `vehicle::full_scale()` |
| `firmware/` | Teensy 4.1 firmware, `flight-core` (no_std flight core), shared packet definitions (`firmware/common`) |
| `gnc/` | Guidance (`rust_lossless`), control (`MPC`) and navigation research crates |
| `sim/` | Rocket simulation, which drives `Lander` in the loop |
| `legacy/` | Code kept for reference only: the C++ `ControlLoop`, the old `Monoprop` workspace, `monoprop-firmware` |

The old `ControlLoop/` and `Monoprop/` directories that used to live here moved to `legacy/`
(`ControlLoopMPC/`, design notes only, was removed earlier); `Monoprop/Estimation` became
`gnc/navigation/estimation` and `Monoprop/GroundControl` became `flight/ground-control`.

## Build and test

From the repository root:

```bash
cargo build --workspace --all-targets
cargo test --workspace
cargo test -p Lander                                      # flight software only
cargo test -p GroundControl --features firmware-tests     # ground station + firmware-in-the-loop tests
cargo run -p Lander --release                             # flight binary (see lander/README.md)
```

`GroundControl`'s firmware-in-the-loop tests link the Teensy firmware crate, whose `no_std` panic
handler conflicts with `std` when the whole workspace is built together, so they sit behind the
`firmware-tests` feature and run in CI as a separate step.

## Should flight-core's FSM replace the Lander FSM?

Recommendation: **not now; converge on flight-core later, with Lander as the host shell around it.**

There are two flight state machines with the same job. `firmware/flight-core` (`FlightCore`) is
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
