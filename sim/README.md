# sim: closed-loop lander simulation

This directory holds the physics models ("plants") we fly the flight software against before it
flies for real. There is one live crate and a viewer:

| Path | What it is | Status |
|---|---|---|
| `RocketSimulation/rust_rocket_sim/` | Rust 6-DOF sim. Flies the full-scale hybrid lander with `vehicles/monarch/flight-software`'s flight state machine in the loop, or the Monoprop electric test vehicle with its own firmware state machine and ground-control MPC. Live 3D view in Rerun, CSV and MCAP logs, a ground-station mode. | Live |
| `viewer/` | 3D replays in the browser, with a model of each vehicle. See [`viewer/README.md`](viewer/README.md). | Live |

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

### Options for both plants

| Flag | Effect |
|---|---|
| `--wind` | Steady wind (1 m/s at the ground, 5 m/s at 60 m) plus gusts. |
| `--seed <n>` | Repeatable gusts, and sensor noise on the hybrid. Without it the hybrid's noise differs every run. |
| `--export <file.json>` | Write the flight for the 3D viewer. |

### Hybrid lander options

| Flag | Effect |
|---|---|
| `--headless` | No Rerun viewer and no per-tick debug dump. Ends with one `Outcome:` line. Use this in scripts and CI. |
| `--hover` | Start in Hover at 49 m instead of Ascent from the pad. |
| `--duration <s>` | Stop after this much sim time (default 60). |
| `--no-sensor-noise` | Zero every sensor noise sigma. |
| `--no-linkage` | Slew the gimbal at the same rate at every angle instead of through the linkage in `vehicle.toml`, to see what the linkage changes. Works with `--monte-carlo` too. |
| `--mcap <file>` | Name of the MCAP recording (default `flight_log.mcap`). |
| `--ground-station [--port N] [--loop] [--rerun]` | Real time, on the pad in Standby, commanded from the ground-station GUI over UDP (default port 8888). `--loop` goes back to Standby after each flight. `--rerun` also draws to a running viewer. |
| `--monte-carlo <n>` | Fly n headless flights from the pad with sensor-noise seeds 0 to n-1, in parallel. Writes `monte_carlo.csv` and prints a summary. Add `--wind` for gusts, `--pad` to start standing still and let the flight software align, arm and launch itself. |
| `--tune [population] [generations] [flights]` | Search for MPC descent weights with a genetic algorithm (`mpc_tuning.rs`) instead of flying. Each candidate flies one straight descent from 50 m with the true state and a fixed reference, so its score depends on the weights alone. Then flies whole flights (default 40 calm, 40 in wind) with the current weights and the best ones found, and prints both. Writes `tuning_history.csv` and `tuning_flights.csv`. Defaults 22 and 5. It changes no flight code. Send stdout to `/dev/null`; results go to stderr. |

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
m/s). A `z` of 0 means on the pad. Heights are what the flight computer reports: 0.05 m
standing on the pad.

```csv
x,y,z
0,0,0
0.5,0,1
```

A single flight launches at t = 1 s, climbs to a 1 m hover, gets the land command at t = 10 s, and lands. Each flight
is graded on touchdown distance and speed, max tilt, hover RMS error, flight time and peak thrust.

### What the tuner found

`--tune 40 10 100` found weights that score better on the vertical descent (9.9 against 12.3, lower is
better) and land worse in whole flights, so the flight code keeps its weights:

| 100 flights each | Soft landings | Touchdown speed, median / largest | Propellant for the descent |
|---|---|---|---|
| Current, calm | 100 | 0.34 / 1.07 m/s | 3.68 kg |
| Tuned, calm | 80 | 0.45 / 5.16 m/s | 4.51 kg |
| Current, wind | 99 | 0.33 / 1.08 m/s | 3.71 kg |
| Tuned, wind | 77 | 0.50 / 5.12 m/s | 4.42 kg |

So a good score on this descent does not mean good landings. The scoring has to change before a search
is worth repeating, and the control team has not agreed on one yet.

## The plants

### Hybrid lander (`rocket_dynamics.rs` and friends)

`Rocket::step` advances one tick (10 ms):

1. Actuators. The gimbal's actuators move at their own top speed, through the linkage in
   `vehicle.toml` (`crates/actuation`): about 1.5 rad/s per axis with the gimbal centred, a little
   more further out. Both numbers are guesses, not measured on Monarch. In 100 flights calm and 100 in
   wind this changes little against `--no-linkage`: 99 and 100 soft landings against 99 and 99, with
   the same median touchdown speed to 0.02 m/s. The gimbal stops at `tvc_range` (15 deg). The main
   throttle valve slews toward the angle the commanded thrust needs (about 34 deg/s) and the engine
   gets the thrust the valve passes at its actual angle.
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

A 1 kg electric vehicle with a first-order thrust lag and a rate-limited gimbal, flown by its own
code: the Teensy's flight state machine and actuator limits (`vehicles/monoprop/firmware/flight-core`)
and the laptop's MPC and targets (`vehicles/monoprop/ground-control`), with 30 ms from a telemetry
sample to its command arriving. Two things are not real: navigation is the true state, so a failed
flight here is a GNC problem and not an avionics one; and the sim says the height sensor is trusted,
because without one the firmware refuses the hover-and-land mission.

### What comes from where

The flight software's own parameters (masses, thrust limits, the MPC's lever arm) live in
`vehicles/monarch/flight-software` and `gnc/`. The sim only supplies what the flight computer would see: sensor data.
Where the sim itself stands in for the flight side (the held command before the first FSM output),
it reads `vehicles/*/vehicle.toml`.

## Status (2026-12-22)

- The hybrid lander flies from the pad to a 50 m hover and lands. With seeds 0 to 99, 100 of 100 flights
  end in a soft landing without wind and 99 with `--wind`. The middle flight touches down at 0.3 m/s, the
  fastest at 1.1 m/s. The one failure slides sideways at 1.04 m/s. Reproduce with `--monte-carlo 100`.
- With `--pad` the flight computer gets nothing for free: the vehicle stands at a random heading, up to
  1 deg off vertical, with IMU biases, and the flight software aligns, arms and launches itself. 100 of 100
  land softly, with and without wind.
- The engine is cut 0.4 to 0.7 s after contact in the middle flight, 2.0 s at most. If the estimated height is
  1 m too high the vehicle hits at 2.5 m/s, and at 5 m too high at 5.5 m/s; the engine is still cut.
- Guidance takes simulated time (`guidance_delay.rs`): 0.8 s for the landing planner's search and 0.2 s
  for each plan. Those are guesses for the Jetson.
- Fuel use depends on `combustion_efficiency`, 0.85 until a hotfire measures it (see `ACTION_ITEMS.md`).
- Monoprop launches, hovers 2 cm below its 1 m target and lands at 0.4 m/s. If it is 0.7 m to 1 m or
  more to the side of its target, the MPC tilts it past 30 deg and the firmware cuts the motors.
- Contact is a rigid, high-friction pad. There are no legs, bounce or tip-over.

## Code map

| File | Contents |
|---|---|
| `main.rs` | CLI, plant selection, the hybrid and Monoprop flight loops |
| `simulation.rs` | Hybrid sim: sensors into `Lander::fsm::FlightStateMachine`, its command into `Rocket::step`, logging |
| `guidance_delay.rs` | Simulated solve time for guidance |
| `rocket_dynamics.rs` | The hybrid plant |
| `mass_properties.rs` | Rigid-body assembly: mass, CoM and inertia from components |
| `device_sim.rs` | IMU, GPS, UWB, pressure transducers, valves, throttle valve, gimbal, RCS |
| `fluid_dynamics.rs` | Feed system and engine: flow, regression, tank masses and pressures |
| `sloshing_sim.rs` | Equivalent-pendulum N2O slosh |
| `aero_tables.rs`, `wind_sim.rs` | Aerodynamics and wind |
| `monarch_viz.rs`, `monoprop_viz.rs` | The vehicles in the live Rerun view |
| `replay.rs` | `--export` |
| `noise.rs` | Seeded, time-keyed sensor noise |
| `contact.rs` | Ground-contact events and why a run stopped |
| `ground_station.rs` | `--ground-station` mode |
| `monte_carlo.rs` | `--monte-carlo` seeded flights and the landing regression test |
| `mpc_tuning.rs` | `--tune`: genetic algorithm, the vertical descent it scores and the scoring |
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
