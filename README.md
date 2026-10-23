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
cargo build-mag-test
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

The lidar test uses the shared board setup and driver, including the incoming
pad-drive fixes and 88-byte configuration. It will:

- probe `0x29`, then scan `0x08..0x77` for the matching model ID if needed,
- pulse test-only XSHUT on p22 and retry failed initialization,
- advance calibration one poll per task iteration, keeping USB/command scheduling available,
- print calibration state, readiness, raw range status and distance,
- expose meters only for a fresh, valid range; errors and not-ready polls carry no range.

LPI2C4 timing, pad drive and the approximately 10 ms pin-low timeout are configured
in `sensors/board.rs` for both the main firmware and smoke test. Timeout registers
are written after the HAL reset and restored during bus recovery. Recovery borrows
the existing bus owner instead of creating another peripheral singleton.

`Vl53l1Config.calibration_max_polls` defaults to 50. This limits calibration
attempts, not milliseconds: the calling task controls the poll interval.
Initialization still performs blocking I2C configuration writes, and the HAL
pin-low timeout is not a deadline for every possible bus failure.

The driver's raw range status `9` corresponds to ST's valid API status `0`.
Invalid samples retain raw values for diagnostics but are excluded from
`SensorData.lidar_range_m`; cached ranges are not re-emitted as fresh observations.
See [ST's range-status mapping](https://github.com/stm32duino/VL53L1X/blob/main/src/vl53l1x_class.cpp)
and [ST's data-ready/read/clear sequence](https://www.st.com/resource/en/user_manual/um2510-a-guide-to-using-the-vl53l1x-ultra-lite-driver-stmicroelectronics.pdf).

### AK09918C magnetometer bring-up

`cargo build-mag-test` builds `mag-smoke`, a standalone USB-serial test. It does
not start the flight runtime or drive either ESC.

| Signal | Teensy 4.1 connection |
| --- | --- |
| SCL | p19, LPI2C1 clock |
| SDA | p18, LPI2C1 data |
| GND | Common ground |
| Power | Follow the module's supply specification (see below) |

The **bare AK09918C is a 1.8 V device** (1.65-1.95 V operating supply, 2.5 V
absolute maximum at its signal pins). A bare chip needs a suitable supply and
bidirectional I2C level translation to the Teensy's 3.3 V side. A breakout can
provide these features, but verify its schematic. Do not connect bare-chip
SDA/SCL pull-ups to 3.3 V. This firmware disables internal pull-ups; external
pull-ups are required on the appropriate side of the level translator.
See the [AKM datasheet, sections 6-8 and 12](https://www.mouser.com/datasheet/2/1431/ak09918c_en_datasheet-3010173.pdf).

The test probes only address `0x0C` at 100 kHz, checks both identity bytes
(`WIA1=0x48`, `WIA2=0x0C`), performs a software reset, and verifies continuous
10 Hz mode. It polls data-ready every 20 ms and prints only fresh samples.
Each measurement includes the trailing `ST2` register to release the data latch.
Magnetic overflow is rejected; `overrun=true` means an earlier conversion was
skipped, not that the current conversion overflowed.

USB interrupts have higher priority than sampling. A roughly 10 ms hardware
pin-low timeout is enabled, transport errors preserve the controller flags and
register address, and failed transactions trigger controller recovery and a
one-second retry delay. This is not a general software deadline around every
HAL call. Bus recovery cannot repair an electrical fault.

The `bus recovery v3` smoke test calls `clear_ak09918_i2c_bus` before each
initialization attempt. With LPI2C1 disabled, it temporarily selects GPIO on
p19/p18 with open-drain enabled and internal pull-ups disabled. Released lines
use input direction; active outputs only pull low. If both lines are already
high it sends no recovery clocks. If SDA is low and SCL can rise, it sends nine
clocks with SDA released, then attempts STOP, allowing a target to release ACK
on the ninth clock's falling edge. SCL is sampled
after every release, with a bounded 1 ms wait; a stuck clock aborts recovery.
The STOP setup has a separate SCL edge not included in the reported clock count.
See [NXP UM10204, section 3.1.16](https://www.nxp.com/docs/en/user-guide/UM10204.pdf).

Every outcome releases both GPIOs and restores the I2C mux, timing and pin-low
timeout. Probing is skipped unless recovery succeeds (or the bus was already
idle), both lines read high, and the controller is ready after reset. Failed
attempts retry once per second. Outcomes are `AlreadyIdle`, `Cleared`,
`SclHeldLow`, and `SdaHeldLow`. If a line remains low, fully power-cycle both
sensor and Teensy and verify the electrical interface rather than repeatedly
reflashing. Rebooting only the Teensy does not reset the external sensor.

This helper is single-controller, bounded blocking startup/recovery code, not
part of the steady-state sampling loop. Its explicit delays total at most about
11.6 ms including board settling; interrupt preemption and execution overhead
add wall time. The flight runtime does not invoke it automatically. The passive
`diagnose_ak09918_i2c` helper remains available without recovery pulses.

Example recovery output (success and clock count do not prove sensor identity):

```text
[INFO mag_smoke::app]: Before recovery: SCL(p19)=HIGH SDA(p18)=LOW
[INFO mag_smoke::app]: Bus clear: Cleared; clocks=9 stop_sent=true
[INFO mag_smoke::app]: After recovery: SCL(p19)=HIGH SDA(p18)=HIGH
[INFO mag_smoke::app]: LPI2C1 status: before=BUS_BUSY | TRANSMIT_DATA after_reset=TRANSMIT_DATA
```

`BUS_BUSY | TRANSMIT_DATA` without `CONTROLLER_BUSY` causes the HAL to reject a
transaction before sending its address. `TRANSMIT_DATA` means FIFO space is
available, not that the sensor acknowledged. Absence of `PIN_LOW_TIMEOUT` does
not prove the wiring is fixed. These GPIO readings are digital snapshots on the
Teensy side, not voltage measurements: a low or unstable reading can also result
from missing pull-ups or inadequate logic levels. Confirm the module's voltage
interface, then measure idle SCL/SDA and sensor supply relative to common ground.
Do not add 3.3 V pull-ups directly to the bare sensor. Both lines high does not
prove the sensor is connected; successful identity reads are still required.

Build and create the HEX in WSL (the `&&` prevents converting a stale build):

```bash
cd /home/brotherhobo/PropulsiveLanders/monoprop-prototype-software
cargo build-mag-test && \
  ~/.rustup/toolchains/stable-x86_64-unknown-linux-gnu/lib/rustlib/x86_64-unknown-linux-gnu/bin/llvm-objcopy \
  -O ihex target/thumbv7em-none-eabihf/debug/mag-smoke mag-smoke.hex
```

The generated HEX must contain data records, not just `:00000001FF`.
For Windows flashing, run `explorer.exe .` from that WSL directory, open
`mag-smoke.hex` in the Teensy Loader GUI, and press the Teensy's Program button
to program it. Let the application reboot before opening its newly enumerated
COM port in PuTTY or another serial terminal at 115200 baud, 8N1, no flow
control. The baud selection does not determine the USB CDC transfer rate.
Pressing Program again enters the bootloader and removes the serial port.

Example output (field values depend on orientation and nearby magnetic material):

```text
[INFO mag_smoke::app]: mag-smoke start: AK09918C (bus recovery v3)
[INFO mag_smoke::app]: SCL=p19 SDA=p18 on LPI2C1 at 100kHz; pin-low timeout about 10ms
[INFO mag_smoke::app]: Bus clear: AlreadyIdle; clocks=0 stop_sent=false
[INFO mag_smoke::app]: After recovery: SCL(p19)=HIGH SDA(p18)=HIGH
[INFO mag_smoke::app]: AK09918C init ok: WIA1=0x48 WIA2=0x0C
[INFO mag_smoke::app]: sample=1 raw=[100, -200, 300] mag_uT=[15.00, -30.00, 45.00] overrun=false
```

Rotate the sensor slowly and check that the axes change. These are uncalibrated
magnetic-field readings, not a compass heading. Test away from motor magnets and
high-current wiring. A terminal opened late may miss the startup banner but
will still receive samples or repeated error messages.

The reusable driver is `sensors::Ak09918<I2C>`; it has no RTIC or pin dependencies
and supports 10/20/50/100 Hz. Construct its bus with `monoprop_ak09918_i2c`, pass an `Ak09918Config` to
`Ak09918::new`, call `init` with a `DelayUs<u32>` provider, then call `sample`
from the sensor task.
`Ok(None)` means there is no fresh conversion; errors do not return stale data.
After calibration and rotation into the same body frame as the IMU, the result
fits the existing `monoprop_common::ImuData.mag_ut` field. There is no duplicate
flight-state type or estimator implementation. The main runtime is not wired
to the magnetometer yet, and the current prototype navigator does not fuse
`mag_ut`; that integration needs calibration, mounting alignment, validity/freshness
handling, and the existing Lander magnetic update. Lander's ESEKF magnetic model
uses tesla, so convert microtesla by `1e-6` at that estimator boundary.

Host-side mocked-I2C tests (no Teensy required):

```bash
cargo test -p monoprop-teensy41-firmware --lib
```

### Dual-ESC bring-up

`cargo build-esc-test` builds a dedicated Teensy binary that drives the two PWM ESC inputs for the contra-rotating CRM2413 test stand.

- `p2` = left / first ESC PWM signal
- `p3` = right / second ESC PWM signal

These pins are currently chosen as provisional test wiring because they share `FLEXPWM4` submodule 2 and do not conflict with the IMU SPI bus, the lidar bus, or the ESP32 UART. The main firmware now uses the same dual-ESC driver as the smoke test, so the runtime actuator path stays aligned with the future control loop integration.

The current ESC test will:

- hold both ESCs at a `1000us` idle pulse for `10s`,
- hold both outputs at `1200us` for six `5s` intervals, then repeat the cycle,
- print the normalized pulse command and exact pulse widths over USB serial.

This is the incoming remote test setting, replacing the earlier 1000-1020 us
sequence. A 1200 us command is 20% of the configured pulse span; it does not
specify RPM or measured thrust.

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

## Sensor configuration and control-loop integration

All three drivers use the same module layout and construction pattern:
device constants, a typed configuration with defaults, sample and error types,
then the bus-owning driver. Pins, peripheral registers and bus timing are kept
separate from device settings.

| Module under `teensy41-firmware/src/sensors/` | Responsibility |
| --- | --- |
| `bmi323.rs` | `Bmi323Config`, `Bmi323Sample`, `Bmi323Error`, SPI transactions |
| `vl53l1.rs` | `Vl53l1Config`, `Vl53l1Sample`, `Vl53l1Error`, I2C transactions |
| `ak09918.rs` | `Ak09918Config`, `Ak09918Sample`, `Ak09918Error`, I2C transactions |
| `board.rs` | Teensy pin ownership, bus constructors, timing and recovery |
| `suite.rs` | `SensorSuite` adapters and shared `SensorData` assembly |

`sensors.rs` exposes the public API and retains the existing root import paths.
The smoke tests and runtime use the same driver configuration types:

```rust
let imu = Bmi323::new(imu_spi, Bmi323Config::default());
let lidar = Vl53l1::new(lidar_i2c, Vl53l1Config::default());
let magnetometer = Ak09918::new(
    magnetometer_i2c,
    Ak09918Config { rate: Ak09918Rate::Hz10 },
);
```

Each driver's `config()` returns a copy of its stored settings; changes to
that copy do not program the device. `Vl53l1::set_address` selects an existing
seven-bit device address and invalidates initialization; it does not reprogram
the sensor's address. The BMI323 configuration
retains the existing raw register settings; sample scaling still assumes the
default accelerometer and gyro ranges.

The current runtime uses
`MonopropSensors::from_drivers(imu, lidar)` to assemble explicitly configured
drivers. `SensorSuite::read(now_us: u64) -> SensorData` retains the prototype's
microsecond timestamps. Both IMU readiness flags must be set and all axis words
valid before publishing an IMU sample; faults and not-ready polls produce `None`.
The BMI323 retains the prototype's 2 MHz SPI, 100 Hz high-performance mode,
8 g accelerometer range, and 2000 deg/s gyro range. Scheduling and packet timestamps
belong in the adapter, rather than in a device driver. A
future RTIC task can own each driver and pass its typed samples to the adapter
without copying sensor code into the external control loop.

Initialization and readiness contracts remain sensor-specific: BMI323 retains
its existing initialization and status-bearing samples; VL53L1 initialization
starts calibration and subsequent sample calls advance it without a spin wait;
AK09918 requires explicit timed initialization and returns `Ok(None)` when no
new conversion is available. Lidar transport failures, calibration samples,
not-ready polls and invalid ranges never become control-loop observations.
The flight runtime retains the XSHUT startup cycle and installs the board's
LiDAR controller-recovery callback. Cached ranges are available only for diagnostics,
never as fresh EKF observations. The AK09918 driver and smoke test are available;
magnetometer fusion remains disabled in the flight configuration pending integration
and calibration. The onboard ES-EKF and alignment gates remain in place.
