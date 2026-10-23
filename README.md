# monoprop-prototype-software

Prototype embedded Rust workspace for the Monoprop flight computer.

## What is here

- `common/`: shared transport packet types used by onboard firmware and future ground tooling.
- `flight-core/`: embedded control-loop core with `Lander`-style state, scheduler, navigator, and controller contracts.
- `teensy41-firmware/`: Teensy 4.1 runtime with BMI323/VL53L1 readout, dual ESC/TVC outputs, UART telemetry/commands, and flight-state interlocks.

## Current goal

This workspace runs the integrated Monoprop prototype loop:

1. acquire fresh IMU/LiDAR samples on a monotonic microsecond clock,
2. align and run the onboard ES-EKF,
3. exchange navigation and MPC commands through the ESP32 bridge,
4. gate and apply actuator outputs through the flight state machine.

## Build notes

This repo targets the Teensy 4.1. `cargo build-teensy` uses release optimization;
the full debug flight binary exceeds the board's instruction-memory budget.

```bash
cd monoprop-prototype-software
cargo check-common
cargo test -p monoprop-flight-core -p monoprop-common
cargo test -p monoprop-teensy41-firmware --lib
cargo build-teensy
cargo build-imu-test
cargo build-lidar-test
cargo build-esc-test
cargo build-tvc-test
```

If the embedded target is not installed yet:

```bash
rustup target add thumbv7em-none-eabihf
```

Flashing is intentionally left outside Cargo because teams usually differ on loader setup. Once a `.elf` or `.hex` flow is chosen, we can add a project-local `flash` alias.

### IMU bring-up

`cargo build-imu-test` builds a dedicated Teensy binary that probes the Monoprop IMU over SPI.

- `p0` = chip select
- `p26` = MOSI
- `p1` = MISO
- `p27` = SCK
- `p16` = INT1 (reserved for later)
- `p17` = INT2 (reserved for later)
- `p24` = lidar I2C SCL
- `p25` = lidar I2C SDA
- `p14` = ESP32 UART TX
- `p15` = ESP32 UART RX

The current test now streams IMU samples over the Teensy's USB serial connection so you can read them directly in a terminal on your computer. The interrupt pins are left unused for this first smoke test.

The test is now written against the Bosch `BMI323`. It will:

- verify the `BMI323` chip ID over SPI,
- configure accelerometer and gyroscope streaming at a conservative default rate,
- print raw and scaled temperature, accelerometer, and gyroscope samples over USB serial.

### Lidar bring-up

`cargo build-lidar-test` builds a dedicated Teensy binary that probes the `VL53L1CBV0FY-1` over I2C.

- `p24` = SCL
- `p25` = SDA

These pins are muxed onto `LPI2C4`, not the board crate's default `LPI2C1` bus. The firmware now binds that peripheral explicitly so the test matches the actual monoprop wiring.
Because `teensy4-bsp` does not pre-enable `LPI2C4` in its default board resource set, the firmware also turns on that clock gate explicitly before constructing the bus.

The current lidar test will:

- scan the `LPI2C4` bus for any acknowledging devices at a conservative `100kHz`,
- verify boot state and model ID,
- attempt a minimal ranging start,
- print raw range and converted meters over USB serial when data is ready.

### Dual-ESC bring-up

`cargo build-esc-test` builds a dedicated Teensy binary that drives the two PWM ESC inputs for the contra-rotating CRM2413 test stand.

- `p2` = left / first ESC PWM signal
- `p3` = right / second ESC PWM signal

These pins are currently chosen as provisional test wiring because they share `FLEXPWM4` submodule 2 and do not conflict with the IMU SPI bus, the lidar bus, or the ESP32 UART. The main firmware now uses the same dual-ESC driver as the smoke test, so the runtime actuator path stays aligned with the future control loop integration.

The current ESC test will:

- hold both ESCs at a `1000us` idle pulse for `5s` so they can arm,
- step through a conservative low-throttle sequence,
- print the commanded normalized throttle and exact pulse widths over USB serial.

Treat this as a restrained electrical and spin-direction test first. Because the CRM2413 plus the GWS 9050 contra-rotating pair can pull substantial current on 3S-4S, secure the rig and remove props if you only need to validate PWM signaling.

### Flashing the Teensy 4.1

Build the IMU test:

```bash
cd monoprop-prototype-software
cargo build-imu-test
```

Build the ESC smoke test instead if you want to validate the two Skywalker ESC PWM channels:

```bash
cargo build-esc-test
```

If `llvm-objcopy` is missing, install the required host-side tooling once:

```bash
rustup component add llvm-tools-preview
```

Convert the ELF to HEX:

```bash
~/.rustup/toolchains/stable-x86_64-unknown-linux-gnu/lib/rustlib/x86_64-unknown-linux-gnu/bin/llvm-objcopy \
  -O ihex target/thumbv7em-none-eabihf/debug/imu-smoke imu-smoke.hex
```

For the ESC smoke test, use:

```bash
~/.rustup/toolchains/stable-x86_64-unknown-linux-gnu/lib/rustlib/x86_64-unknown-linux-gnu/bin/llvm-objcopy \
  -O ihex target/thumbv7em-none-eabihf/debug/esc-smoke esc-smoke.hex
```

Flash it with `teensy_loader_cli`:

```bash
teensy_loader_cli --mcu=TEENSY41 -w -v imu-smoke.hex
```

For the ESC test, flash the matching HEX:

```bash
teensy_loader_cli --mcu=TEENSY41 -w -v esc-smoke.hex
```

If the board does not auto-enter programming mode, press the Teensy program button once and rerun the loader command.

### Watching the IMU stream on your computer

Plug the Teensy into your computer over USB. On Linux, the serial device is usually something like `/dev/ttyACM0`.

Find the device:

```bash
ls /dev/ttyACM*
ls /dev/serial/by-id/*
```

Then monitor it:

```bash
cat /dev/ttyACM0
```

If you prefer an interactive serial terminal:

```bash
screen /dev/ttyACM0 115200
```

The USB CDC link does not actually depend on baud rate, but terminal tools usually ask for one anyway. `115200` is fine.

## Remaining thrust calibration TODO

- GroundControl now sends normalized throttle using its configurable thrust
  curve; the initial lightweight-UAV model and linear curve are assumed.
  Replace that curve with measured dual-prop thrust versus ESC command and verify
  mass, inertia, thrust limits and motor trim before free flight.
  The onboard magnitude heuristic remains only for compatibility with older senders.

## IMU freshness and altitude

- Only new BMI323 samples with both accelerometer and gyroscope ready are sent to
  the EKF. Failed reads, invalid words, and polls without new data produce no IMU
  measurement; cached samples are never fused again with a new timestamp.
- Active flight terminates with `MissingImu` after 50 ms without a fresh valid
  sample (or immediately if none has ever arrived). Short polling gaps are allowed.
- Position and velocity come from the EKF, including its launch origin and LiDAR
  compensation. Raw LiDAR range does not overwrite estimated altitude.

## Architecture direction

- Strictly `#![no_std]` across all workspace crates (`common`, `flight-core`, `teensy41-firmware`).
- Teensy 4.1 owns the hard real-time loop, sensor readout (`BMI323` IMU on `LPSPI3`, `VL53L1` LiDAR on `LPI2C4` with `XSHUT` on `p22`), onboard `Navigator` seam, actuator safety/clamping, and link/flight failsafes.
- The ESP32 link (`LPUART2` on `p14`/`p15` at `115200` baud) bridges telemetry (`TelemetryFrame` / `LegacyDroneTelemetry`) to the ground computer running MPC and streams 10-step MPC trajectories (`LegacyGroundCommand`), single-step commands (`ControlCommand`), and text commands (`go`, `land`, `kill`, `arm`, `disarm`, `launch`, `abort`) back to the Teensy.
- `flight-core/` aligns with `monoprop-flight-software/Lander` and `Monoprop`:
  - Full flight phase state machine (`Standby`, `Armed`, `Ascent`, `Hover`, `Descent`, `Landed`) with automatic altitude/touchdown transitions, operator overrides, and safety termination interlocks (`MissingImu`, `PositionTimeout`, `ExcessiveTilt`, `OperatorAbort`).
  - `ActuatorController` enforcing phase gating, `Standby` `Jog` mode with a 0.5s deadman timeout, `+/- 15 deg` TVC gimbal clamping, `[0.0, 1.0]` normalized thrust clamping, slew-rate limiting, `NaN`/`Inf` sanitization, and smooth touchdown ramp-down.
  - 10-step `MpcCommandSequence` horizon buffering that steps through subsequent horizon setpoints as time advances if wireless packets are delayed until link timeout.
  - `MonopropNavigator` adapts the current `Monoprop/Drone` navigator and uses the `#![no_std]` `Estimation` 15-state ES-EKF at the same upstream revision, `7a956b612d71d02ea7ea9811ab0a9aafbddfb239`.
- `teensy41-firmware/src/actuators.rs` provides `MonopropActuators`, combining the contra-rotating dual ESC PWM outputs (`FLEXPWM4` submodule 2 on `p2`/`p3` with configurable trim/differential mixing) and the 2-axis TVC gimbal servo PWM outputs (`FLEXPWM1` submodule 3 on `p8`/`p7` clamped to `+/- 15 deg`).

TVC linkage dimensions live in `teensy41-firmware/src/config.rs`: the top servo is X (`p8`),
and the bottom servo is Y (`p7`). Each axis uses its own horn radius and pushrod length;
the gimbal arm length is shared. `tvc-smoke` logs the selected dimensions at startup.
The planar linkage model assumes parallel horn/gimbal arms and a perpendicular pushrod
at neutral. The different lengths give each servo its own inferred mounting position,
but do not describe arbitrary pivot offsets or two-axis coupling.

## Navigator integration

The navigator, IMU pairing, timestamped input types and compile-time TOML loader
are adapted from `Monoprop/Drone` at
[`7a956b6`](https://github.com/Propulsive-Landers-GT/monoprop-flight-software/commit/7a956b612d71d02ea7ea9811ab0a9aafbddfb239).
`Estimation` is pinned to that same revision. Adapted source files retain MPL-2.0
notices; the license is in `licenses/MPL-2.0.txt`.

`flight-core/config/monoprop.toml` is the source for navigation parameters, vehicle
mass, loop/control/telemetry rates and the IMU timeout. It is compiled into
`CONFIG`; there is no runtime file loading. Invalid configuration fails the build.
The loader enforces the board driver's 100 Hz BMI323 configuration.

| Interface | Prototype convention |
| --- | --- |
| IMU | One real BMI323 on input A, 100 Hz; input B is absent |
| Time | Hardware `u64` microseconds through acquisition, navigator and legacy telemetry |
| Body frame | x forward, y left, z up; IMU mounting rotation is configured in TOML |
| Navigation frame | Launch-relative x/y and z up, origin at the IMU during alignment |
| Quaternion | `[w,x,y,z]` internally; `[x,y,z,w]` in legacy ground telemetry |
| Units | m, m/s, m/s², rad/s; LiDAR is range along the beam |
| Transport | Postcard + COBS + `0x00`, 115200 baud; legacy navigation packet shape preserved |

The upstream two-IMU averaging, mounting/centripetal correction, clock-offset and
relative-bias handling are retained. The current driver only supplies A; it does
not manufacture a second sample. Duplicate/invalid inputs do not train the pair.

Startup needs 200 fresh stationary IMU samples (about 2 seconds) plus five valid
pad LiDAR readings. Movement or a 50 ms IMU gap restarts the window. The navigator
estimates tilt from averaged acceleration, initial gyro bias from averaged rates,
and ground height from averaged range plus mounting geometry. A measured positive
`pad.imu_height_above_pad` can supply the ground reference if pad ranging is
unavailable; its default zero requires valid ranges. Position remains at the
launch origin, and initial velocity uncertainty follows upstream's pad setting.

With `mag.enabled=false`, `align.launch_yaw_rad` explicitly defines local heading;
no synthetic magnetometer readings are used. Absolute compass heading is not
observed. Ground guidance and any future GPS inputs must use this same frame.
With a real magnetometer enabled, startup uses upstream TRIAD alignment and
requires valid magnetic measurements in the body frame.

The navigator returns no estimate and sends no navigation telemetry before
alignment. Both text and binary commands must follow valid phase transitions;
launch also requires aligned navigation and a fresh IMU. Jog mode cannot collect
startup alignment. As upstream, there are no continuous zero-velocity/zero-rate
pad updates and `kill` does not realign; reboot to establish a new launch origin.

The legacy ESP32/ground packet layout and COBS framing remain supported. The default
modern `TelemetryFrame` now carries `SensorData.timestamp_us` instead of the old
floating-point seconds field; modern consumers must rebuild against `common`.
Telemetry timestamps remain at the last actual IMU sample when no new sample
arrives. The existing command-loss descent behavior and thrust-calibration TODO
remain in place.

## Ground station integration

The adjacent flight-software repository now provides the ground application:
[GroundControl runbook](../monoprop-flight-software/Monoprop/GroundControl/README.md).
It imports this workspace's shared packet types and runs Lossless and MPC on the
computer. It sends the existing ten-step normalized-throttle/radian horizon;
navigation and actuator gating remain onboard.

Modern telemetry is selected in `teensy41-firmware/src/config.rs` so the ground
station can confirm phase transitions and inspect real sensor data. UART writes
are incremental: a modern frame does not block a full sensor/navigation tick.
Rebuild and flash the flight binary (`cargo build-teensy`) to use this format.
The ESP32 remains a transparent COBS bridge and needs no new packet decoder.
The prototype UART pins are TX 14 / RX 15, even though the older ESP32 wiring
comment mentions pins 1 / 0.
