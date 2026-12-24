# Lander Flight Software

This directory contains the flight control loop, navigation estimation, and guidance tracking algorithms for the Lander. The software is written in Rust and is designed to run in real-time on the onboard flight computer.

---

## Software Architecture

The flight software is structured into four distinct, modular components designed to run within a high-frequency real-time loop:

```
+-------------------------------------------------------------------------+
|                                                                         |
|                             Flight Computer                             |
|                                                                         |
|     +------------------+                   +------------------+         |
|     |                  |                   |                  |         |
|     |   Sensors (IMU)  |                   |   Operator (CLI) |         |
|     |                  |                   |                  |         |
|     +--------+---------+                   +--------+---------+         |
|              |                                      |                   |
|              | 500 Hz Telemetry                     | CLI Commands      |
|              v                                      v                   |
|     +--------+--------------------------------------+---------+         |
|     |                                                         |         |
|     |                 Flight State Machine                    |         |
|     |           (Path determination & transitions)            |         |
|     |                                                         |         |
|     +---+----------------------+--------------------------+---+         |
|         |                      |                          |             |
|         | Rates                | Fused State / Traj       | Step        |
|         v                      v                          v             |
|     +---+------+       +-------+--------+         +-------+-------+     |
|     |          |       |                |         |               |     |
|     |          |       |   Autopilot    |         |   Actuator    |     |
|     |          |       |  - Navigator   |         |  Controller   |     |
|     |Scheduler |       |  - Guidance    |         | - RCS Control |     |
|     |          |       |  - MPC         |         | - Slew/Clamp  |     |
|     |          |       |                |         |               |     |
|     +----------+       +-------+--------+         +-------+-------+     |
|                                |                          |             |
|                                | Path Reference           | TVC / RCS   |
|                                v                          v             |
|                        +-------+--------------------------+-------+     |
|                        |                MCAP Logger               |     |
|                        +------------------------------------------+     |
+-------------------------------------------------------------------------+
```

### 1. Flight State Manager (FSM Coordinator)
*   **Orchestration**: Directs the main loop execution, handles checking safety boundaries, and manages state transitions.
*   **Decoupled State Transitions**: Implements a pure path determination function (`next_phase`) to return the target phase, and a unified state modification hook (`on_transition`) to execute transitions safely.

### 2. Scheduler
*   **Rate Management**: Tracks monotonic mission time and decides when tasks are due to run:
    *   **Navigation Updates (500 Hz)**: Triggers sensor estimation updates.
    *   **Guidance Planner (1 Hz, 2 Hz in Descent)**: Triggers trajectory re-generation. While a solve is running, its result is checked for at the MPC rate.
    *   **MPC Tracking Control (50 Hz)**: Triggers optimization controller updates.

### 3. Autopilot
*   **Navigator (ES-EKF)**: `gnc/navigation/estimation`'s error-state Kalman filter (15-state error, 16-state nominal: position, velocity, attitude quaternion, accelerometer and gyro biases). It predicts only when a new IMU sample arrives (process noise scaled by the sample interval), fuses GPS and UWB only when a reading arrives (once per fix, by acquisition time), re-opens its position uncertainty if five fixes in a row fail the innovation gate, and uses the magnetometer for heading only (it cannot tilt the attitude). The world magnetic field, magnetometer noise and IMU noise densities are in `NavigatorConfig`. With no IMU sample for more than 50 ms the navigator reports itself degraded; the FSM flags it in the state and refuses to arm.
*   **Guidance**: `FlightGuidance` picks the planner by phase. Descents fly CoP-SOCP (`planner_f`, in `algorithms/landing.rs`), which plans the attitude, body rate and gimbal of a vehicle that steers only with its gimbal. The ascent flies lossless convexification (`rust_lossless`), which also takes over a descent if CoP-SOCP finds no plan, with a warning in the diagnostics. Both use the vehicle's mass, thrust range, Isp and gimbal limit. The flight binary runs guidance on its own thread (`AsyncGuidance`), so a slow solve cannot stall the control loop; a trajectory starts at the time of the state it was planned from. The MPC attitude reference is CoP-SOCP's planned attitude, or the thrust direction of an LCvx plan. When a CoP-SOCP plan ends above the pad, the reference sinks at 0.3 m/s until touchdown.
*   **MPC Controller**: Tracks the reference trajectory with a nonlinear MPC (`mpc_step` from the `MPC` crate). Its prediction model (`PlantModel`) gets the current mass, dry mass, inertia and gimbal lever arm (interpolated by remaining propellant) and mass flow from the vehicle parameters. A solve that reports `InvalidInput` or `SolverFailed` is not flown: the last command is held.

### 4. Actuator Controller
*   **Roll Control**: Runs the reaction control system (RCS) roll controller in Ascent, Hover and Descent only. On the pad and after landing the RCS valves stay closed.
*   **Slew limiting**: The TVC model limits how fast the gimbal and thrust commands change (2 deg and 40 N per 20 ms step for the full-scale vehicle).
*   **Absolute limits**: After slew limiting, gimbal angles are clamped to the vehicle's gimbal limit and, in flight, thrust to the engine's range (400 to 1000 N for the full-scale vehicle). Outside flight the thrust command is zero.

---

## Flight Phases & Transitions

The Lander transitions through the following discrete flight phases:
1.  **`Standby`**: Resting on the launch pad. Thrust is locked to zero. Awaiting the operator's arm command, which is refused while any preflight check fails: no IMU sample yet or a stale one, navigation degraded, no position fix (GPS/UWB) in the last second, no chamber and tank pressures in the last second, tilt over the limit, Jog mode, no alignment (below), an estimated position that is not the pad's (over 0.5 m off in height or 3 m sideways), or an output that is not configured or has failed. The current faults are in `ControlLoopState::preflight_faults` and reported as diagnostics when they change.
2.  **`Armed`**: Awaiting the operator's launch command, which re-runs the preflight checks. If a preflight check fails while Armed, the vehicle disarms back to Standby.
3.  **`Ascent`**: Thrust is active. The vehicle climbs to the target altitude (50m) tracking the lossless convex trajectory.
4.  **`Hover`**: Holds target hover position for the hover duration (10 s by default, set from the ground station).
5.  **`Descent`**: Flies the CoP-SOCP landing trajectory back to the pad.
6.  **`Landed`**: Touchdown detected (below). Thrust is disabled, controls zeroed, and logging is finalized.

### Alignment on the pad

In Standby, `algorithms/alignment.rs` averages the last 5 seconds of a vehicle standing still: up from the accelerometer, gyro bias from the gyro, north from the magnetometer or a surveyed heading. It repeats every second until arming. Movement, or readings that make no sense at rest (not 1 g, a steady rotation, a field that is not the site's), withdraw the alignment and block arming until a whole window is good again. The flight keeps the heading the vehicle had at launch, so it can stand on the pad any way round.

### Engine cutoff

`fsm/touchdown.rs` cuts the engine once the pad carries the vehicle: on average the accelerometer reads 1 g while the commanded thrust is below the weight, with no rotation, for 0.15 s. Bad samples delay this, they do not start it over. If the estimated height is more than 2 m and up to 10 m above the pad (GPS can be that far off), it takes a larger gap for 1 s at a low estimated speed. Above 10 m nothing is contact and the operator has to abort. If a landing plan ends above the real pad the vehicle keeps sinking at 0.3 m/s until it touches. The thresholds were tuned in the simulator and need hotfire and tether data.

---

## Actuator Safety & Fallbacks

*   **NaN / Infinity Check**: Detects optimization failures or numerical errors in the MPC output and holds the last valid control commands.
*   **Rate limits**: gimbal angles change at most 2 deg per 20 ms step (100 deg/s) and thrust at most 40 N per step (2000 N/s).
*   **Absolute limits**: gimbal within the vehicle's gimbal limit (15 deg full-scale); thrust within the engine's range in flight and zero outside it. These are applied after the TVC model, so a custom TVC model cannot exceed them.
*   **Thrust Cost Penalty**: The MPC cost formulation penalizes high-frequency thrust changes to prevent actuator oscillations.
*   **Actuator output**: step output goes to an `ActuatorSink` (`src/actuators.rs`). `HardwareOutputs` (`src/hardware`) drives the servos (Linux PWM) and valves (Linux GPIO) that [`hardware.toml`](../hardware.toml) describes, and starts and ends in the safe state given there. With nothing described, commands are printed. Abort, landing, Ctrl-C, `kill` and a panic all make the outputs safe; A lost or stalled terminal does not matter: printing goes through `src/console.rs` and is dropped if nobody takes it. SIGKILL and power loss do not make them safe, so the last PWM command stands unless a hardware watchdog cuts it.

---

## Real-Time Execution & Safety Contingencies

*   **Real-Time Priority**: Thread scheduling on Linux targets is configured to `SCHED_FIFO` with a priority of `80` to minimize loop execution jitter.
*   **Flight termination** runs only in Ascent, Hover and Descent: no IMU sample for 1 s, no GPS/UWB fix for 15 s, no pressures for 0.5 s, tilt from vertical (any axis) over the limit, or trajectory deviation over the limit. On the pad the same conditions block arming instead (see Flight Phases).
*   **GPS/UWB Denial Emergency Landing**: If absolute position data (GPS/UWB) is lost for more than 5 seconds during active flight, the FSM transitions directly to `Descent` to attempt an emergency soft landing using EKF dead reckoning.
*   **Loop timing**: the binary's 500 Hz loop sleeps to absolute 2 ms deadlines on the monotonic clock (`src/timing.rs`), counts ticks that overrun, skips ahead after a stall instead of replaying late ticks, and reports overruns every 10 s.

---

## Interactive Command Console

The flight computer binary runs a non-blocking console interface. Operators can type commands directly into the terminal to transition the flight phase:
*   `arm`: Arms the vehicle (Standby $\rightarrow$ Armed).
*   `disarm`: Disarms the vehicle back to Standby (Armed $\rightarrow$ Standby).
*   `launch`: Triggers liftoff (Armed $\rightarrow$ Ascent).
*   `abort`: Terminates the flight in any phase (controls zeroed, loop stops). In flight this cuts thrust.

---

## Ground Station Link

The flight binary also talks to the GTPL ground station (`ground-station` repo) over UDP using the shared `gs-protocol` crate. The code lives in `src/telemetry.rs` (`GroundLink`) and is reused unchanged by the simulator's `--ground-station` mode, so the GUI exercises the same code against the sim and the vehicle.

*   **Ports**: the vehicle binds UDP `8888` (override with the first CLI argument or the `GS_PORT` environment variable); the ground bridge binds `9999`. Telemetry is sent to whoever last sent a valid packet (the bridge heartbeats at 2 Hz), so nothing is configured on the vehicle. If the port cannot be bound, a warning is printed and the vehicle runs without telemetry.
*   **Downlink**: `Flight` at 50 Hz (state estimate, actuation, tilt / trajectory-deviation margins, sensor health, link age), `Stand` at 20 Hz (chamber pressure as E-PT, tank pressure as O-PT, valve states), `Trajectory` whenever guidance replans, `Event` for every FSM diagnostic, `Ack` / `Params` on demand.
*   **Commands** (all acked `Accepted` / `Rejected(reason)` except `Heartbeat` and `Jog`; the vehicle is the authority on interlocks):

    | Command | Accepted when |
    |---|---|
    | `Arm` | Standby, control mode Auto, preflight checks pass |
    | `Disarm` | Armed |
    | `Launch` | Armed, preflight checks pass |
    | `Abort` | always (flight terminated, reason "Operator abort") |
    | `SetPhase(Hover \| Descent)` | Ascent, Hover or Descent. `Hover` re-enters Hover for one hover duration |
    | `SetFlightParams` | always; range-checked (hover altitude 1-200 m, hover duration 0-120 s, max tilt 5-60 deg, max trajectory deviation 1-50 m) |
    | `SetMpcWeights` | always; diagonals of Q/R/QN, finite and non-negative. `None` restores the built-in per-phase weights |
    | `SetControlMode(Jog)` | Standby only; any phase change forces Auto |
    | `Jog` | control mode Jog; clamped to the gimbal limit (+/-15 deg) and thrust 0 to the engine maximum (1000 N), from the vehicle parameters; expires after 0.5 s without refresh |
    | `SetValve` | Standby only. Drives the valve if `hardware.toml` has it, otherwise refused. Holds until changed; RCS1 and RCS2 go back to the roll controller at arming |

*   **Running with the GUI**: start the bridge from the `ground-system` repo (`cargo run --release --bin gs-bridge`, UI on http://localhost:8080, see its README), then `cargo run` here (or `cargo run -- 8890` for another port). The GUI connects as soon as the bridge's first heartbeat arrives.

---

## Telemetry Logging (MCAP)

During flight, the computer writes real-time telemetry into `flight_log_*.mcap` files using the standard MCAP robotics container format.
*   **Asynchronous Logging**: Disk writes and JSON serialization run on a dedicated worker thread decoupled from the 500 Hz control loop via a lock-free channel.
*   **Visualizing**: Log files can be directly dragged and dropped into visualization platforms like **Foxglove Studio**.
*   **Logged Channels**:
    *   `telemetry/sensor_data` (500 Hz): Raw IMU, GPS, UWB, and pressure readings.
    *   `telemetry/vehicle_state` (500 Hz): Fused position, velocity, attitude (Euler & quaternion), angular velocity, and mass.
    *   `telemetry/navigation` (50 Hz): The filter's accelerometer and gyro biases, and one standard deviation of every state.
    *   `telemetry/navigation_updates` (per measurement): Whether each GPS, UWB and magnetometer measurement was fused, and its NIS (how surprising it was given the filter's own uncertainty). Position fixes are refused above 16.27, headings above 10.83.
    *   `telemetry/mpc` (50 Hz): For every solve, the state and reference the MPC was given, the controls it planned, the states it predicts, the weights and the solve time, next to the command the actuators really got. `held_last_command` marks solves that gave nothing usable.
    *   `telemetry/control_output` (50 Hz / Event-driven): TVC gimbal angles, thrust, and RCS command inputs.
    *   `telemetry/flight_phase` (On-transition): Recorded only on flight phase transition updates to save disk space.
    *   `telemetry/diagnostics` (Event-driven): Phase transitions, solver alerts, fallbacks, and flight termination causes.

---

## How to Build and Run

1.  **Compile the code**:
    ```bash
    cargo build
    ```
2.  **Run the FSM console wrapper**:
    ```bash
    cargo run
    ```
3.  **Commanding**: Type `arm` followed by `launch` in the terminal to take off. Arming is refused (with the reasons printed) until the preflight checks pass. The pressure transducers have no driver, because how they reach the flight computer is not recorded, and `hardware.toml` has no outputs in it yet, so arming stays blocked on hardware; use the simulator for closed-loop runs. After an abort or a landing the program holds the outputs safe until `quit` or Ctrl-C. Valve commands need Standby, so restart it to vent.
4.  **VN-300 (IMU and GPS)**: the flight software reads a VectorNav VN-300 over a serial port and sends it its binary output configuration at start-up. Point it at the right device with environment variables:

    | Variable | Default | Meaning |
    |---|---|---|
    | `VN300_PORT` | `/dev/ttyUSB0` | Serial device (`COM3` style on Windows) |
    | `VN300_BAUD` | `115200` | Baud rate the sensor is set to (factory default 115200) |
    | `VN300_RATE_DIVISOR` | `4` | Binary output rate = the sensor's IMU rate / this |
    | `VN300_GNSS_RATE_DIVISOR` | `80` | GNSS fix output rate = the sensor's IMU rate / this. `0` turns it off |
    | `VN300_CONFIGURE` | `1` | `0` skips the start-up configuration (sensor already configured and saved) |

    ```bash
    VN300_PORT=/dev/ttyTHS1 cargo run          # bash
    $env:VN300_PORT="COM5"; cargo run          # PowerShell
    ```
    The IMU is flight critical: if the port cannot be opened, or no valid sample arrives for 1 s, the flight terminates. Without a sensor attached, use the simulator (`simulations` repo) instead.
    Its GPS fixes become positions relative to where the vehicle stood (`src/gps.rs`): the fixes on the pad are averaged after the alignment, and the average is frozen at arming. Antenna offset, sensor mounting and the site's magnetic field go in `hardware.toml`.
    A VN-300 link-health line (packets, CRC errors, unsupported packets) is printed and logged every 10 s.
5.  **IMU degrees of freedom**: 9-DOF (accelerometer, gyroscope, magnetometer) by default. Set `IMU_DOF=6` to drop the VN-300's magnetometer readings; the navigator then skips its magnetometer update.
    ```bash
    IMU_DOF=6 cargo run           # bash
    $env:IMU_DOF=6; cargo run     # PowerShell (stays set for the session; Remove-Item Env:IMU_DOF to clear)
    ```
