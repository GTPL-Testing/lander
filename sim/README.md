# sim: closed-loop lander simulation

This directory holds the physics models ("plants") we fly the flight software against before it
flies for real. There is one live crate:

| Path | What it is | Status |
|---|---|---|
| `RocketSimulation/rust_rocket_sim/` | Rust 6-DOF sim. Flies the full-scale hybrid lander with `vehicles/monarch/flight-software`'s flight state machine in the loop, or the Monoprop electric test vehicle with the ground-side MPC loop. Live 3D view in Rerun, CSV and MCAP logs, a ground-station mode. | Live |
| `../legacy/sim/DynamicsModel/` | Older Python / MATLAB models (1D fuel sim, the "FHL" 6-DOF + MPC model) | Archived, not built |
| `../legacy/sim/SampleData/` | Old monocopter CSV runs from the MATLAB model | Archived |

The crate is a member of the repo's Cargo workspace, so it builds with everything else from the
repo root (see the root `README.md` for OpenBLAS setup).

## Running it

Build once from the repo root (`cargo build --release -p rust_rocket_sim`), then run from the crate
directory, because the sim writes its CSV logs into the working directory:

```sh
cd sim/RocketSimulation/rust_rocket_sim
cargo run --release -- --help
```

Everything after the lone `--` goes to the sim, not to cargo.

### Choosing a plant

```sh
cargo run --release                        # hybrid lander (default)
cargo run --release -- --plant hybrid      # same thing, spelled out
cargo run --release -- --plant monoprop    # Monoprop electric test vehicle
```

`--vehicle monoprop` is accepted as a synonym for `--plant monoprop`.

### Hybrid lander options

| Flag | Effect |
|---|---|
| `--headless` | No Rerun viewer and no per-tick debug dump. Ends with one `Outcome:` line. Use this in scripts and CI. |
| `--hover` | Start in Hover at 49 m instead of Ascent from the pad (see the status notes below). |
| `--duration <s>` | Stop after this much sim time (default 60). |
| `--no-sensor-noise` | Zero every sensor noise sigma. |
| `--mcap <file>` | Name of the MCAP recording (default `flight_log.mcap`). |
| `--ground-station [--port N] [--loop] [--rerun]` | Real time, on the pad in Standby, commanded from the ground-station GUI over UDP (default port 8888). `--loop` goes back to Standby after each flight. `--rerun` also draws to a running viewer. |
| `--tune` | Run the MPC descent-weight genetic algorithm (`mpc_tuning.rs`) instead of a flight. Slow. |

For the live 3D view, start the Rerun viewer first (it must be 0.28 to match the crate), then run
without `--headless`:

```sh
pip install "rerun-sdk==0.28.*"   # once, in any Python environment
rerun                             # terminal 1
cargo run --release               # terminal 2, from the crate directory
```

A headless run looks like this:

```sh
cargo run --release -- --headless --duration 120 2>&1 | grep -E "^Time:|^Outcome:"
```

Every simulated second prints a status line with the true position and velocity next to the flight
computer's estimate (`Est pos`, `vel`), so a bad flight shows whether estimation or control went
wrong. The last line is the outcome: landed, terminated by the FSM (with its reason), or a soft or
hard touchdown (soft is under 2 m/s down, under 1 m/s sideways and under 10 deg of tilt).

Files written into the working directory (all git-ignored):

- `flight_log.mcap`: sensor data, controller output, the FSM's vehicle state and flight phase each tick
- `flight_data.csv`: simulated IMU readings with the true attitude, for testing estimators
- `controller.csv`: controller output and the mass it assumed

### Monoprop options

| Flag | Effect |
|---|---|
| `--headless` | No viewer, no real-time pacing. |
| `--batch <starts.csv>` | Many headless flights in parallel, graded into `batch_results.csv`. |

A start file has a header row and one start per row, as `x,y,z` or `x,y,z,vx,vy,vz` (meters,
m/s). A `z` of 0 means on the pad. Heights are what the flight computer reports: about 0.07 m
standing on the pad.

```csv
x,y,z
0,0,0
0.5,0,1
```

A single flight climbs to a 1 m hover, gets the land command at t = 10 s, and lands. Each flight
is graded on touchdown distance and speed, max tilt, hover RMS error, flight time and peak thrust.

## The plants

### Hybrid lander (`rocket_dynamics.rs` and friends)

`Rocket::step` advances one tick (10 ms):

1. Actuators. The gimbal slews toward its command at the actuator limit (about 1.5 rad/s per
   axis) and stops at `tvc_range` (15 deg). The main throttle valve slews toward the angle the
   commanded thrust needs (about 34 deg/s) and the engine gets the thrust the valve passes at its
   actual angle.
2. Propellant (`fluid_dynamics.rs`). The flow solver burns oxidizer and regresses the fuel grain
   port. N2 from the storage tanks keeps the run-tank ullage at the regulator set point. The flow
   stops when the N2O runs out.
3. Mass properties (`mass_properties.rs`). Frame, tanks, N2, liquid N2O, ullage N2, and the engine
   plus grain at the actual gimbal angle, combined with the parallel-axis theorem about the
   combined CoM.
4. Sensors (`device_sim.rs`). IMU at 300 Hz (accel and gyro noise as densities, magnetometer noise
   per sample), GPS and UWB at 5 Hz with the noise the navigator's R assumes (sigma 0.45 m and
   0.1 m per axis), UWB only within 8 m of its origin, pressure transducers.
5. Forces and torques. Thrust along the actual engine axis, the reaction torque from swinging the
   engine, gravity, aerodynamic drag and moment from `aero_table.csv` (compiled in; set
   `AERO_TABLE=<path>` to try another table), wind, RCS roll, and N2O slosh (`sloshing_sim.rs`,
   driven in the body frame).
6. Integration, then ground contact. On the ground the vehicle is at rest: the accelerometer reads
   1 g up and the gyro reads zero.

`vehicles/monarch/vehicle.toml` records the mass properties this plant produces. The plant is the truth;
when its numbers change, update that file.

### Monoprop (`monoprop.rs`, `monoprop_controller.rs`, `monoprop_sim.rs`)

A 1 kg electric vehicle with a first-order thrust lag and a rate-limited gimbal. The controller is
`monoprop_controller.rs`, a library copy of the hover/land loop in `vehicles/monoprop/ground-control/src/main.rs`
(same MPC weights, integral action and land ramp). It reads mass, thrust range and gimbal limit
from `vehicles/monoprop/vehicle.toml`, as the flight software does. The controller gets the true state, so a
failed flight here is a GNC problem, not an avionics one.

### What comes from where

The flight software's own parameters (masses, thrust limits, the MPC's lever arm) live in
`vehicles/monarch/flight-software` and `gnc/`. The sim only supplies what the flight computer would see: sensor data.
Where the sim itself stands in for the flight side (the held command before the first FSM output,
the Monoprop controller's model), it reads `vehicle/*.toml`.

## Status (2026-12-20)

- The hybrid sim does not land yet. From the pad it climbs to about 50 m, but in Hover the MPC
  commands minimum thrust and the vehicle drops about 40 m before recovering, then the FSM
  terminates in Descent on "tilt angle > 30 deg" at about t = 19 s. This happened before the
  physics fixes too (t = 24 s, same reason). The navigator tracks truth to within a meter or two,
  so the trouble is on the control side.
- `--hover` fails within 6 s: the navigator starts at the origin while the vehicle is at 49 m. The
  sim cannot seed it, because `Navigator::inject_state` is a no-op through `dyn Navigator` (the EKF
  navigator in `vehicles/monarch/flight-software` does not forward its own `inject_state`). The same no-op affects the
  warm start in `--tune`.
- Monoprop hovers within 2 cm, but lands at about 2 m/s, which the grader calls a hard touchdown.
  The land command steps the target from 1 m to 0.07 m, and the MPC descends fast. The real
  ground-control loop does the same thing.
- Contact is a rigid, high-friction pad. There are no legs, bounce or tip-over.

## Code map

| File | Contents |
|---|---|
| `main.rs` | CLI, plant selection, the hybrid and Monoprop flight loops |
| `simulation.rs` | Hybrid sim: sensors into `Lander::fsm::FlightStateMachine`, its command into `Rocket::step`, logging |
| `rocket_dynamics.rs` | The hybrid plant |
| `mass_properties.rs` | Rigid-body assembly: mass, CoM and inertia from components |
| `device_sim.rs` | IMU, GPS, UWB, pressure transducers, valves, throttle valve, gimbal, RCS |
| `fluid_dynamics.rs` | Feed system and engine: flow, regression, tank masses and pressures |
| `sloshing_sim.rs` | Equivalent-pendulum N2O slosh |
| `aero_tables.rs`, `wind_sim.rs` | Aerodynamics and wind |
| `noise.rs` | Seeded, time-keyed sensor noise |
| `contact.rs` | Ground-contact events and why a run stopped |
| `ground_station.rs` | `--ground-station` mode |
| `mpc_tuning.rs` | `--tune` genetic algorithm |
| `monoprop*.rs`, `batch.rs` | Monoprop plant, controller, viewer and batch grading |
| `*_tests.rs` | Contact, noise and closed-loop evidence tests (`cargo test -p rust_rocket_sim`) |

## History

This crate came from the `simulations` repo. These branches of that repo were merged in with
their history:

- `Adam-Branch`: component mass properties with the parallel-axis theorem
- `mpc/november-validation`: contact events, seeded sensor noise, UWB acquisition timing, evidence tests
- `fs1-sim-mcap-logging`: MCAP flight recording
- `vehicle-parameters-test`: `--hover`, `--duration`, `--no-sensor-noise`, `controller.csv`
- `monoprop-sim`: the Monoprop plant and batch runner (squashed to leave out a committed `.venv`)
