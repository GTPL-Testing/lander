# Monoprop flight firmware

Embedded Rust workspace for the Monoprop prototype flight computer (Teensy 4.1),
plus the ESP32 Wi-Fi bridge and a host-side telemetry monitor. This directory
was imported from the `monoprop-test1-prototype` branch with its history.

## What is here

- `common/`: shared packet types and the link framing (`common/src/wire.rs`:
  postcard + CRC-16 + COBS) used by the firmware, the telemetry monitor and
  ground tools.
- `flight-core/`: `no_std` flight logic: phase state machine, ES-EKF navigator,
  actuator safety layer, link-loss fallback. Parameters live in
  `flight-core/config/monoprop.toml` and are compiled in by `build.rs`.
- `teensy41-firmware/`: Teensy 4.1 runtime: BMI323 IMU, M10 GPS, (disabled)
  VL53L1 lidar, dual ESC and TVC servo PWM, ESP32 UART link, panic handler and
  watchdog, plus bench smoke-test binaries under `src/bin/`.
- `esp32-bridge/`: PlatformIO project for the Adafruit Feather ESP32 that
  forwards UART frames to and from the ground station over UDP, and
  `esp32-bridge/telemetry-monitor/`, a host tool that decodes telemetry.
- `docs/`, `tools/`: datasheet notes and bench scripts (TVC trim tuning).

## Quick start: test, build, flash

```bash
cd firmware
cargo test -p monoprop-flight-core -p monoprop-common
cargo test -p monoprop-teensy41-firmware --lib
cargo build-teensy          # release flight binary, thumbv7em-none-eabihf
(cd esp32-bridge/telemetry-monitor && cargo test)
```

Flash the Teensy (needs `llvm-tools-preview` and `teensy_loader_cli`):

```bash
rustup target add thumbv7em-none-eabihf
rustup component add llvm-tools-preview
rust-objcopy -O ihex target/thumbv7em-none-eabihf/release/monoprop-teensy41-firmware monoprop.hex
teensy_loader_cli --mcu=TEENSY41 -w -v monoprop.hex
```

Build and flash the ESP32 bridge (PlatformIO, platform pinned in
`platformio.ini`). Copy `esp32-bridge/include/bridge_secrets.example.h` to
`esp32-bridge/include/bridge_secrets.h` first and fill in the Wi-Fi network and
the ground station IP; that file is gitignored.

```bash
cd esp32-bridge
pio run                    # featheresp32 (UART bridge)
pio run --target upload
pio device monitor --baud 115200
```

Built `.hex` images are not committed; build them from source.

## Pin map (flight binary)

| Function | Teensy 4.1 pin | Peripheral | Notes |
| --- | --- | --- | --- |
| ESC lower | p36 | FLEXPWM2 SM3 PWM_A | 50 Hz, 1000 us idle, 1000-2000 us |
| ESC upper | p37 | FLEXPWM2 SM3 PWM_B | same pulse as lower (collective only) |
| TVC servo X | p8 | FLEXPWM1 SM3 PWM_A | neutral 1500 us + trim (`config.rs`) |
| TVC servo Y | p7 | FLEXPWM1 SM3 PWM_B | neutral 1500 us + trim (`config.rs`) |
| BMI323 IMU | p27 SCK, p26 SDO (MOSI), p1 SDI (MISO), p0 CS | LPSPI3 | 100 Hz, 8 g, 2000 deg/s |
| M10 GPS | p28 RX (from GPS TX), p29 TX (to GPS RX) | LPUART7 | 115200 baud, NAV-PVT 5 Hz |
| ESP32 link RX | p22 (from ESP32 TX, GPIO17) | FlexIO3 | 115200 8N1 |
| ESP32 link TX | p20 (to ESP32 RX, GPIO16) | FlexIO3 | 115200 8N1 |
| VL53L1 lidar | p24 SCL, p25 SDA | LPI2C4 | disabled: its XSHUT was on p22 |
| Status LED | p13 | GPIO2 | toggles every loop |

## Safety behaviour

These rules are enforced onboard regardless of what the ground sends.

**Link framing.** Every frame on the ESP32 UART, in both directions, is
`COBS(postcard(message) || CRC-16/CCITT-FALSE(postcard bytes)) || 0x00`
(`common/src/wire.rs`). Frames with a bad CRC or COBS error are dropped and
counted. The ESP32 UART accepts only these binary frames: newline-terminated
ASCII commands are accepted only on a USB console parser
(`CommandParser::with_ascii_text`), never on the radio link.

**Commands.** Phase changes come only from operator `TextCommand`s
(`Ready`, `Arm`, `Launch`, `Hover`, `Land`, `Abort`, `Kill`, `ResetTermination`,
...). `ControlCommand` and `LegacyGroundCommand` (MPC horizon) carry actuator
setpoints only:

- `sequence` / `seq_id` (one shared counter) must strictly increase. Replays
  and reordered packets are dropped. On the ground only, a sender silent for
  `link.sequence_reset_us` (2 s) may restart its numbering.
- `ControlCommand.target_phase` must match the vehicle's phase (any flying
  phase matches any flying phase); otherwise the frame is dropped. It never
  changes the phase. Descent is one-way.
- Throttle is normalized collective in `[0, 1]`. Values outside it (for
  example Newtons) are rejected, not rescaled.
- Only accepted binary control frames refresh link freshness. A single
  command is held for `link.command_timeout_us` (250 ms); an MPC horizon for
  its own length (10 x 100 ms). After that it is dropped, never stretched.

**Link loss.** If no live command is held in flight (after
`link.launch_grace_us`, 1 s after launch, if no command has arrived yet), the
vehicle latches an onboard fallback: phase Descent, TVC centered, throttle
ramped from its value at loss down to `link_loss.descent_throttle_fraction`
(0.85) of it over `link_loss.ramp_s` (1 s), then held. After
`link_loss.terminate_s` (6 s) the motors are cut with `TerminationReason::LinkTimeout`
unless the vehicle has landed. Ground packets are refused while the fallback is
active. This is not an attitude controller (there is no tuned onboard attitude
loop); with the TVC centered the vehicle relies on its passive stability.
**Tether-test it and tune the fraction before relying on it.**

**Termination latch.** Abort, kill and safety trips (`MissingImu`,
`PositionTimeout`, `ExcessiveTilt`, `LinkTimeout`, `OperatorKill`) cut all
outputs and latch. `kill` never clears a latch. Only `ResetTermination`
(ASCII `reset` on a USB console) clears it and returns to Standby; arming again
still needs `ready -> arm -> launch`.

**Navigation gates.** Launch needs an aligned EKF, a fresh IMU sample and a GPS
position fused within `gps.max_age_us`, unless `launch.allow_imu_only = true`
(default false; tethered tests only). Position denial (no GPS/lidar position)
triggers Descent after 5 s and `PositionTimeout` after 15 s in flight under both
onboard and ground control; a flight that never had a fix counts as denied
from launch. An IMU gap longer than `imu.max_gap_us` is bridged by propagating
the filter with inflated covariance and marks navigation degraded (not
launch-ready) for 1 s. Five consecutive GPS gate rejections re-inflate the
position (or velocity) covariance so a diverged filter can recover.

**Altitude.** There is no accurate height source in this build: the lidar is
compiled out because its XSHUT shared p22 with the ESP32 RX, and GPS altitude
is not good enough for touchdown. So the Standard mission (`Ascent -> Hover`
at the goal height) refuses to launch with `NoHeightSource`, and Descent never
declares Landed by itself. Fly `MissionTetheredHover`; end a descent with
`kill` after touchdown, then `reset`. Moving lidar XSHUT and enabling
`lidar.enabled` turns both back on.

**Actuator limits.** `[actuator]` in the config: gimbal slew 100 deg/s
(servo about 0.6 s per 60 deg), throttle slew 2 per second, body-rate/
differential command clamped to 2 rad/s, TVC radius 15 deg (radial clamp).
Applied as rates per elapsed time to every command source, including jog.

**Panic and watchdog.** The flight binary's panic handler masks interrupts and
writes the ESC idle pulse and the trimmed TVC neutral straight into the PWM
compare registers, then stops. WDOG1 (1 s) is fed every main-loop iteration;
a hang or a panic resets the chip, which restarts in Standby with the ESCs at idle.

## Needs a bench check

None of the following can be verified on the host; check each on hardware
before free flight.

1. Panic handler outputs: trigger a deliberate panic on the bench (props off)
   and scope p36/p37 (1000 us) and p8/p7 (1500 us + trim, 20 ms frame) after the
   panic and through the watchdog reset.
2. Watchdog: confirm a stalled loop resets in about 1 s, that a debugger halt
   does not trip it (WDBG), and that the board boots cleanly afterwards.
3. TVC axis signs: confirm +X / +Y gimbal commands move the nozzle in the
   directions the ground MPC assumes (`TVC_X_INVERTED` / `TVC_Y_INVERTED` and
   trims in `teensy41-firmware/src/config.rs`).
4. Slew limits: confirm the D625MW keeps up with 100 deg/s under load and that
   2/s throttle slew is acceptable to the ESCs.
5. Link-loss fallback on a tether: kill the ground link in hover and check
   the descent, the centered TVC and the 6 s cut.
6. BMI323 burst read: confirm accel/gyro values match the old per-register
   readout on the bench (same scaling, same axes).
7. CRC framing end to end with the updated ground station; watch
   `crc_errors` in the link diagnostics.
8. ESP32 sender allow-list: a second laptop on the network must not reach
   the Teensy (`rejectedSender` increments).

## Ground station changes required

`vehicles/monoprop/ground-control` was not changed in this revision. Before it can fly
this firmware it must:

1. Frame every uplink message as COBS(postcard || CRC-16/CCITT-FALSE) with a
   trailing `0x00`, and decode telemetry the same way (it currently sends raw
   postcard without COBS or CRC). `monoprop_common::wire::{encode_frame,
   decode_frame}` implement this, and the CRC test vector is `"123456789" ->
   0x29B1`.
2. Send normalized throttle in `[0, 1]` (it currently sends Newtons, for
   example hover thrust = m * g). Map through the measured thrust curve.
3. Use a strictly increasing `sequence` / `seq_id` across all control frames
   in a session, starting again only after 2 s of silence on the ground.
4. Change phases only with `TextCommand`s (Launch, Hover, Land, Kill, ...),
   set `ControlCommand.target_phase` to the phase reported in telemetry, and
   add a `ResetTermination` button (new last variant of `TextCommand`).
5. Point at the bridge address it actually uses, and run from the laptop IP
   configured as `BRIDGE_GROUND_IP` on the ESP32, which only forwards
   packets from that address.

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
cargo build-gps-test
cargo build-esc-test
cargo build-tvc-test
cargo build-tvc-zero-test
```

If the embedded target is not installed yet:

```bash
rustup target add thumbv7em-none-eabihf
```

Flashing is intentionally left outside Cargo because teams usually differ on loader setup. Once a `.elf` or `.hex` flow is chosen, we can add a project-local `flash` alias.

### TVC zero tuning over USB

The separate `tvc-smoke` test (`cargo build-tvc-test`) sweeps X then Y through
the configured +/-15 degree limits, then traces a 15 degree polar-radius circle
over 10 seconds and returns to calibrated zero. The full sequence repeats.
All flight angle paths and this test share the `sqrt(X²+Y²) <= 15°` limit;
diagonal commands are scaled radially before linkage conversion and trim.

For linkage equations, the D625MW gain, numerical validation and a physical
angle-check procedure, see [TVC kinematics validation](docs/tvc-kinematics.md).
Use `tools/tvc_tune.py --port /dev/ttyACM1 --no-save` for temporary angle checks
without overwriting the saved zero trims.

`tvc-zero-test` boots at the compiled calibrated zero and accepts X/Y trim changes
over USB serial. It uses the same PWM driver and trim constants as the flight
runtime: **X/bottom = p8**, **Y/top = p7**, at 50 Hz. Numbers are **absolute signed
offsets in microseconds** from `TVC_SERVO_NEUTRAL_PULSE_US` (currently 1500 us),
not degrees or increments. For example, X=20 means a 1520 us X pulse. Positive
means a longer pulse; physical left/right depends on servo mounting.

Disconnect motor/ESC power and keep the mechanism clear. Servos move to compiled
zero immediately at boot. Start with changes of 5–10 us and stop before mechanical
binding. The electrical limits (currently 900..2100 us, or trims -600..600 us) do
not establish safe linkage travel. This binary initializes only TVC and USB;
there is no ESC output, flight loop, sensor processing, or position feedback.
Power servos from their external supply with common ground.

```bash
cargo build-tvc-zero-test
rust-objcopy -O ihex target/thumbv7em-none-eabihf/debug/tvc-zero-test tvc-zero-test.hex
```

Flash **tvc-zero-test.hex**, not `tvc-smoke.hex` (which sweeps). Close PuTTY or
other monitors before running the tuning terminal; only one program can own the
serial port. In WSL, after attaching the USB device:

```bash
# This computer already has pyserial in its PlatformIO Python environment:
~/.local/share/pipx/venvs/platformio/bin/python tools/tvc_tune.py --port /dev/ttyACM0
# With another Python environment, install pyserial there and run:
# python3 -m pip install pyserial
# python3 tools/tvc_tune.py --port /dev/ttyACM0
```

On Windows, with the device detached from WSL and visible as COM7:

```powershell
py -m pip install pyserial
py tools/tvc_tune.py --port COM7
```

At `trim>` enter:

```text
x 10       # set X trim to +10 us; retain Y
y -15      # set Y trim to -15 us; retain X
20 -10     # set both X and Y offsets
status     # read applied trims/pulses without moving or saving
save       # read back and save the currently applied trims
quit       # close terminal; servos keep holding their last position
```

Enter the command only, without the explanatory `#` comment. Each successful
change automatically and atomically replaces **tvc-trim.txt** at the repository
root with the latest confirmed pair (no history). `--save PATH` selects another
file. Starting the tool does not load or overwrite a previous calibration;
`--status-only` just queries the firmware. On a timeout, the tool stops without
retrying movement or overwriting the file: the command might have applied, so
reconnect, inspect `status`, and use `save` if appropriate.

The file contains ready-to-copy constants such as:

```rust
pub const TVC_X_TRIM_US: i16 = 20;
pub const TVC_Y_TRIM_US: i16 = -10;
```

Replace those two constants in **teensy41-firmware/src/config.rs**, then rebuild
and flash the desired firmware (`cargo build-teensy` for the flight build).
They apply to every default TVC actuator instance, including flight commands,
neutral/disarm, startup, and TVC tests; no changes to the external control loop
are needed. Runtime tuning is volatile: resetting restores the compiled constants.
The text file is a host-side record, not automatic flash storage. Trim shifts the
available travel before pulse saturation; recheck usable travel after calibration.

For direct serial diagnostics, the bench-only ASCII protocol is `GET <u32-id>`
or `SET <u32-id> <x-trim-us> <y-trim-us>`, newline terminated, DTR asserted.
Replies are `TVC1 <id> OK <x> <y> <x-pulse> <y-pulse> <neutral> <min> <max>`
or `TVC1 <id> ERR <reason>`. This does not change ESP32/flight wire protocols.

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
- `p20` = UART TX through FlexIO3 -> ESP32 header RX, GPIO16 (full flight binary)
- `p22` = UART RX through FlexIO3 <- ESP32 header TX, GPIO17 (full flight binary)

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

### Holybro M10 GPS bring-up

`cargo build-gps-test` builds `gps-smoke`, a standalone USB-serial test. It
initializes only GPS UART, USB logging, the timer, and the status LED. It does not
start the flight runtime or initialize the ESC/TVC outputs. The full vehicle
firmware enables GPS fusion with `gps.enabled=true`.

| GPS signal (named from the receiver's perspective) | Connection |
| --- | --- |
| TX, data out | Teensy p28, LPUART7 RX |
| RX, data in | Teensy p29, LPUART7 TX |
| GND | Common ground with Teensy |
| VCC | Regulated 5 V supply (module specification: 4.7–5.2 V) |
| SDA / SCL | Not used by this GPS test; these belong to the onboard compass |

These connections match the working smoke test: **GPS TX -> Teensy 28; GPS RX <-
Teensy 29**. Both binaries use hardware LPUART7 at 115200 baud, 8N1. Reception is
interrupt driven, including the last byte of each packet; hardware overruns reset
the partial parser frame. Pins 9/10 and FlexIO are no longer used for GPS.

The **Holybro M10** defaults to **115200 baud, 8N1**; a receiver previously
configured by another flight controller may differ. Both the standard M10 and
Micro M10 use this baud rate. See the [standard M10 specifications](https://holybro.com/collections/gps/products/m10-gps)
and [Micro M10 specifications](https://docs.holybro.com/gps-and-rtk-system/m8n-m9n-m10-gps/micro-m10-m9n-gps/overview).
Use the connector signal names to cross TX/RX correctly. The 5 V connection is
module power, not permission to apply 5 V to Teensy UART pins.

The test polls UBX-NAV-PVT about once a second without changing or saving any
receiver settings. UART reception runs in an interrupt, independently of USB
formatting. The driver validates UBX and NMEA checksums, rejects malformed or
oversized frames, and abandons partial frames after a 250 ms interbyte gap. The
layout follows the [u-blox M10 SPG 5.10 protocol description, sections 3.5.2 and 3.15.11](https://content.u-blox.com/sites/default/files/u-blox-M10-SPG-5.10_InterfaceDescription_UBX-21035062.pdf).
M10 uses the same NAV-PVT message ID, 92-byte payload, and decoded field offsets
as the earlier M9N test, so correcting the model does not change the wire format.

The USB log includes:

- Byte/packet counts, checksum/framing/UART errors, and age of the last UART byte.
- Receive interrupt count, bytes queued for transmission, receive-active and
  transmit-empty indications, and the raw LPUART status.
- Receiver fix type, fix-valid flag, satellites **used**, pDOP, and solution age.
- Valid latitude/longitude in WGS84 degrees, horizontal accuracy in meters.
- For a valid 3D solution: ellipsoid and mean-sea-level altitudes, vertical accuracy,
  north/east/**down** velocity, ground speed, and speed accuracy in SI units.
- Receiver UTC when its date/time are valid and fully resolved, plus a raw
  checksum-validated NMEA sentence (preferably GGA) for serial-link diagnostics.

A received packet is not proof of a position fix. Type `0` means no fix, `2`
means 2D, and `3` means 3D; `fix_ok` must also be true and LLH valid. Repeated
NAV-PVT packets with the same receiver time-of-week do not refresh solution age.
After 2.5 seconds without a new epoch, the log marks the solution stale and stops
printing its coordinates as current readings. The standalone test does not run
the EKF; the full vehicle converts these measurements before fusion (below).

Build a HEX for the existing Teensy Loader app:

```powershell
cargo build-gps-test
rust-objcopy -O ihex target/thumbv7em-none-eabihf/debug/gps-smoke target/gps-smoke.hex
```

Open `target/gps-smoke.hex` in Teensy Loader, enable Automatic mode, and press the
Teensy's Program button once. Open its USB serial port at 115200 in a terminal
with DTR enabled; USB serial line speed does not set the separate GPS UART baud.
Logs repeat every second, so opening the terminal after startup is fine.

Check the module's 5 V supply and common ground as well as GPS TX to p28. Bytes with
checksum or UART errors suggest baud/wiring problems; the baud constant lives in
`teensy41-firmware/src/sensors/m10.rs`. If NMEA is valid but no NAV-PVT arrives,
check p29 to GPS RX and that the receiver accepts UBX requests. If packets are
valid but there is no fix, give the antenna an unobstructed sky view and allow
acquisition time. The compass is independent of GNSS and is not required here.

### Full vehicle EKF bench logging

Build the complete vehicle, including actuators, ESP32 transport, IMU,
GPS and EKF. LiDAR is currently disabled through `lidar.enabled=false` in
`flight-core/config/monoprop.toml` (the dedicated LiDAR smoke test still works):

```powershell
cargo build-teensy --offline
rust-objcopy -O ihex target/thumbv7em-none-eabihf/release/monoprop-teensy41-firmware target/monoprop-flight.hex
rust-objcopy -O binary target/thumbv7em-none-eabihf/release/monoprop-teensy41-firmware target/monoprop-flight.bin
```

Flash `target/monoprop-flight.hex` with Teensy Loader. Open USB serial with DTR
enabled; logs repeat once per second even if the terminal opens after startup.
Leave the vehicle stationary in Standby for the bench check. Logging starts
automatically; no arm/launch command is needed. Existing motor gating applies.

- `EKF aligning: stationary IMU samples=.../200`: collecting the stationary IMU window.
  LiDAR is disabled, so no pad ranges are required.
- After alignment, the state line contains `EKF position_m=[x,y,z]`,
  `velocity_mps=[vx,vy,vz]`, and `tilt_deg(roll,pitch)=[roll,pitch]`.
  Position is relative to the alignment origin; velocity should remain near zero
  while still. Watch drift over time rather than expecting exact zero from noisy
  measurements. The filter is not clamped to stationary.
- Tilt is the EKF's roll/pitch in degrees; a level upright vehicle should be near
  `[0,0]`. With the configured launch heading, position/velocity axes are north,
  west, up. Output is available before a GPS fix; it does not imply launch readiness.

Drift diagnostics accompany the state once per second (build banner: `drift diagnostics v3 (pad ZUPT + averaged GPS origin)`):

- `NAV`: uptime, phase, alignment, navigation readiness, GPS origin, IMU age/gaps,
  maximum loop work time over the previous report interval and cumulative 10 ms overruns.
- `PAD`: stationary-window samples, whether the pad conditions pass, accepted/rejected
  zero-velocity updates (ZUPT), and whether startup noise learning has completed.
- `GPS origin window`: distinct eligible fixes and elapsed time toward the startup
  reference. Both the fix count and duration must pass; a reset indicates loss of
  stillness, stale GPS, excessive GPS speed, or excessive position spread.
- `IMU noise`: measured per-axis stationary scatter and the frozen per-sample
  acceleration/rate sigmas used by prediction. These are not measured bias offsets.
- `GPS link`: cumulative bytes, decoded NAV-PVT/NMEA packets, eligible fixes,
  invalid/stale discarded fixes, and UART/parser errors. Eligible counts are before
  navigator epoch/origin checks; repeated polls of one GPS epoch can increment them.
- `GPS fix`: latest drained packet's receipt age, iTOW, fix validity, satellites,
  quality check, and receiver accuracy. `quality_ok` does not include freshness or
  EKF acceptance. Raw NED velocity and ellipsoid/MSL altitude are also shown;
  these absolute altitudes are not the EKF's local Z.
- `GPS hw`: actual STAT/FIFO registers, separate hardware overrun/data-error
  counters, and the last error's STAT/DATA flags. The GPS driver works around
  imxrt-hal 0.5.14's unmasked FIFO-to-Status merge: TX FIFO empty previously
  appeared as RX overrun, continuously resetting the parser. RX FIFO empty also
  aliased the noise flag. Only actual FIFO error bits are now merged into Status;
  GPS main and smoke firmware share this correction.
- `GPS fusion`: cumulative accepted and rejected position/velocity updates and
  ages of the last accepted measurements. Rejected counts mean an EKF update
  returned false (innovation gate or numerical failure), not invalid receiver fixes.
- `GPS position_m` / `velocity_mps`: latest attempted local measurement, innovation
  (measurement minus predicted antenna state before the update), configured sigma,
  acceptance and receipt age. Cached diagnostics never become new observations.
- `IMU`: latest mounted body-frame acceleration/rates and acceleration magnitude
  minus the filter's gravity. `EKF accel_nav_mps2` applies current estimated bias,
  attitude and gravity to that sample; it should be near zero while stationary.
  Its age is the reported IMU age. Accel/gyro biases and position/velocity sigmas
  help distinguish residual acceleration from measurement uncertainty.

For a drift investigation, capture 30-60 seconds while stationary. No increasing
PVT count indicates a receiver/transport issue; increasing eligible fixes with
no origin/attempts indicates a navigator prerequisite or epoch issue. Accepted
fusion counts should keep increasing and accepted ages stay low. Increasing
rejections with large innovations points to disagreement with the predicted state.
Diagnostics do not change filter tuning, alignment or motor gating.

Launch requires navigation alignment, a fresh IMU sample, the correct flight
state and a GPS position fused within `gps.max_age_us` (unless
`launch.allow_imu_only` is set). See "Safety behaviour" above.

The full vehicle polls NAV-PVT at 5 Hz without changing saved receiver settings;
the receiver's own navigation rate still limits unique fixes. Only valid 3D
fixes with hAcc <= 5 m, vAcc <= 10 m and sAcc <= 2 m/s are eligible. NMEA is
diagnostic only. Duplicate/backward iTOW epochs, invalid coordinates and stale
mailbox entries are discarded. No cached measurement is replayed at IMU rate.

After alignment, the navigator averages eligible WGS84/ECEF fixes over a continuous
15-second stationary prelaunch window, with at least 15 distinct receiver epochs.
Both receipt time and receiver time must span the window. Horizontal position span
must stay within 1 m, vertical span within 1.5 m, and GPS speed within 0.25 m/s;
motion or a stale stream restarts the unfinished window. At 5 Hz, this normally
means about 76 fixes and earliest GPS readiness about 17 seconds after startup.
It takes longer if the receiver is still settling. The frozen origin is never
rebased in flight or on reacquisition.
Ellipsoid height is used consistently. Position is shifted to the EKF's IMU
origin with the configured antenna offset. Velocity is converted from NED into
the same navigation frame, with rotational antenna velocity in the EKF model.
Both updates use the filter's innovation gate and covariance update. Receiver
accuracy estimates set observation noise, with configured floors; position
noise also includes the largest reported uncertainty in the origin window. It is
not divided by sqrt(N), because successive GPS errors are correlated. Averaging
reduces sensitivity to a single startup fix; it cannot eliminate later GPS wander.

`gps.launch_heading_deg=0` is the agreed **initial body +X points true north**
assumption. With magnetometer disabled and initial local yaw zero, navigation
axes are **north, west, up**. Gyro yaw continues to evolve; cylindrical shape
does not remove the need to rotate body-fixed TVC axes into this frame.

GPS timestamps are packet-completion times from the flight clock. There is no
PPS clock synchronization or historical EKF replay: receiver solution/transport
latency is not compensated. This limitation still needs hardware timing validation.
Telemetry retains its existing packet layout; GPS fields contain new local
measurements only, and `vehicle_state` contains the fused EKF estimate.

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

- `p36` = lower propeller ESC PWM signal (existing `left` mixer/telemetry channel)
- `p37` = upper propeller ESC PWM signal (existing `right` mixer/telemetry channel)

These pins match the installed wiring and share `FLEXPWM2` submodule 3 (outputs A/B). The main firmware uses the same dual-ESC driver and pin mapping as the smoke test. The TVC servos remain on `FLEXPWM1` submodule 3, independently of the ESCs.

The current ESC test will:

- start the sequence automatically on boot, with no `Arm` command or arming delay,
- command both outputs at 15%, 17.5%, then 20% of the PWM span
  (`1150us`, `1175us`, `1200us` with the default configuration), each for `2s`,
- return to idle for `3s` between steps, then `5s` after the final step before repeating,
- print the normalized pulse command and exact pulse widths over USB serial.

The shared `EscPwmConfig::min_running_pulse_us` is `1150us`, based on the observed
slow rotation at 15% and no rotation at 10%. Positive normalized commands below
this floor are raised to it; zero/negative/nonfinite inputs still produce
`1000us` idle. The 1000–2000us percentage scale is preserved, so 20% remains
`1200us`. Raw pulse commands remain available without the running floor for
endpoint calibration. This is a provisional running floor, not a thrust calibration.

The test caps commands at 20% and repeats until a stop command or power removal. Resetting or power
cycling starts the sequence again immediately. It reuses the main firmware's
normalized dual-ESC driver, ESP32 UART, command parser and shared Postcard types.
These percentages do not specify RPM or measured thrust; a low command may not
start a motor. Keep an accessible ESC power cutoff. Flashing this binary replaces
the main flight/navigation program; it does not run sensor fusion or TVC control.

Status is sent at 10 Hz over p20 TX -> ESP32 GPIO16, with p22 RX <- ESP32 GPIO17
at 115200 baud and a common ground. The normal ESP32 bridge forwards it to the
configured ground computer on UDP 9999. Rebuild the Windows monitor using
`monoprop-firmware/esp32Firmware/tools/build-monitor.ps1`, then run
`tools/monitor-udp.ps1 -Schema esc`. This is a dedicated `EscTestTelemetry`
schema, not flight navigation telemetry. It reports `Running`, `Rest`,
or `Stopped`, step number, remaining milliseconds,
commanded throttle, actual configured PWM widths, and UART counters. There is
no measured current, RPM, thrust or confirmation of physical motor motion.

To stop from the existing ground command console, addressed to the ESP32's current IP:

```text
send {"kind":"text","command":"Kill"}
```

`Disarm`, `Abort`, or `Kill` immediately latch idle when received (normally within
one 10 ms service tick). Other commands are ignored. A stop cannot be cleared
by a delayed `Arm`; reset the Teensy to run again. This is a repeating local schedule,
not a link-loss deadman: lost Wi-Fi does not cancel it, and remote stop delivery
is not guaranteed. Connecting a serial terminal is not required for the test to start.

The ESC test also exposes a two-way USB CDC console (115200, 8N1, no flow
control). Open its Windows COM port in PuTTY. Type `disarm`, `abort`, or `kill`
and Enter to latch idle. No start command is required; `arm` is ignored. The USB
console continuously prints the same status as the Wi-Fi telemetry, and stays
responsive even if the host is not reading status. It does not use the
output-only USB logger from the sensor smoke tests. USB disconnect does not
cancel an already running sequence. Reset automatically restarts the sequence.
Stop delivery is reported by `phase=Stopped` and idle PWM widths.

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
  curve; its `GroundControl/ground.toml` now uses a user-estimated **16 N combined
  maximum** for the stacked propellers, with an assumed linear 0–16 N curve.
  This is a ground-side runtime setting; changing it needs a ground application
  restart, not a Teensy reflash. Onboard and ground mass are both set to the
  reported approximate 1.05 kg, with dry mass equal to total mass for this electric
  vehicle. Hover requires about 10.3 N, or 64% throttle under the assumed curve.
  Replace that curve with measured dual-prop thrust versus ESC command and verify
  mass, inertia, thrust limits and motor trim before free flight.
  The firmware no longer rescales out-of-range throttle: anything outside
  `[0, 1]` is rejected.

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
- Teensy 4.1 owns the hard real-time loop, sensor readout (`BMI323` IMU on `LPSPI3`, disabled `VL53L1` LiDAR on `LPI2C4`), onboard `Navigator` seam, actuator safety/clamping, and link/flight failsafes. The full flight binary reserves `p22` for ESP32 RX; LiDAR XSHUT must move before LiDAR can be enabled.
- The ESP32 link (FlexIO3 RX on `p22`, TX on `p20`, `115200` baud) bridges telemetry (`TelemetryFrame` / `LegacyDroneTelemetry`) to the ground computer running MPC and streams 10-step MPC trajectories (`LegacyGroundCommand`), single-step commands (`ControlCommand`), and typed `TextCommand` frames back to the Teensy, all CRC-framed.
- `flight-core/` aligns with `monoprop-flight-software/Lander` and `Monoprop`:
  - Full flight phase state machine (`Standby`, `Armed`, `Ascent`, `Hover`, `Descent`, `Landed`) with automatic altitude/touchdown transitions, operator overrides, and safety termination interlocks (`MissingImu`, `PositionTimeout`, `ExcessiveTilt`, `LinkTimeout`, `OperatorAbort`, `OperatorKill`).
  - `ActuatorController` enforcing phase gating, Ready/Armed checkout with a 0.5s deadman timeout, a 15 degree polar TVC command limit, `[0.0, 1.0]` normalized thrust, rate-based (per second) gimbal and throttle slew limiting, body-rate clamping, `NaN`/`Inf` sanitization, and optional touchdown ramp-down.
  - 10-step `MpcCommandSequence` horizon buffering that steps through subsequent horizon setpoints as time advances if wireless packets are delayed; the sequence expires at the end of its horizon and the link-loss fallback takes over.
  - `MonopropNavigator` adapts the current `Monoprop/Drone` navigator and uses the `#![no_std]` `Estimation` 15-state ES-EKF at the same upstream revision, `7a956b612d71d02ea7ea9811ab0a9aafbddfb239`.
- `teensy41-firmware/src/actuators.rs` provides `MonopropActuators`, combining the contra-rotating dual ESC PWM outputs (`FLEXPWM2` submodule 3 on lower `p36` / upper `p37` with one collective pulse width for both motors; no differential mixing) and the 2-axis TVC gimbal servo PWM outputs (`FLEXPWM1` submodule 3 on `p8`/`p7`, limited to a 15 degree command-vector radius).

TVC linkage dimensions live in `vehicles/monoprop/vehicle.toml` (`[tvc] linkage`) and are built into the
firmware; the geometry is `crates/actuation`, shared with Monarch and the simulator. The top servo with the
longer 73.1 mm pushrod is Y (`p7`), and the bottom servo with the 55.8 mm pushrod is X (`p8`).
Each axis uses its own horn radius and pushrod length;
the gimbal arm length is shared. `tvc-smoke` logs the selected dimensions at startup.
The planar linkage model assumes parallel horn/gimbal arms and a perpendicular pushrod
at neutral. The different lengths give each servo its own inferred mounting position,
but do not describe arbitrary pivot offsets or two-axis coupling.

In the flight firmware, Standby and Landed hold both motors off and TVC neutral.
Ready allows TVC checkout through existing ground-control packets or the Jog API;
throttle and differential motor commands are always forced to zero. Ready packet
checkout returns to neutral after 0.5 seconds without a new actuator packet.
Armed permits explicit motor/TVC Jog commands, with the same 0.5-second deadman.
Armed in Auto holds outputs neutral until `launch`; switch back to Auto before
arming or launching from Jog. Every phase transition clears Jog, and transitions
to a non-flying phase also clear buffered control sequences. Active flight still
requires the existing `ready -> arm -> launch` sequence and navigation readiness.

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

Startup needs 200 fresh stationary IMU samples (about 2 seconds). Movement or a
50 ms IMU gap restarts the window. The navigator estimates tilt from averaged
acceleration and initial gyro bias from averaged rates. Position starts at the
launch origin, and initial velocity uncertainty follows upstream's pad setting.

LiDAR is disabled by default (`lidar.enabled=false`): the main firmware uses
p22 as the FlexIO3 ESP32 receiver, skips LiDAR initialization, polling and recovery, and the navigator
ignores all range observations. No pad ranges or measured pad height are needed
for alignment. Vertical position is estimated from IMU prediction and GPS fusion,
relative to the launch origin; it is not a measurement of clearance above ground.
Enabling LiDAR in the full binary first requires moving XSHUT off p22 and updating
its pin assignment; a compile-time check prevents the current wiring conflict.
With that change, startup additionally requires five valid pad readings to
estimate ground height from range and mounting geometry. A measured positive
`pad.imu_height_above_pad` can replace those ranges; its default zero cannot.

With `mag.enabled=false`, `align.launch_yaw_rad` explicitly defines local heading;
no synthetic magnetometer readings are used. Absolute compass heading is not
observed. Ground guidance and any future GPS inputs must use this same frame.
With a real magnetometer enabled, startup uses upstream TRIAD alignment and
requires valid magnetic measurements in the body frame.

GPS is enabled by default. The full vehicle uses LPUART7 on p28/p29 and supplies
validated local position and velocity with their receipt time and accuracy to
the navigator. Setting `gps.enabled=false` disables both GPS fusion paths and
prevents GPS from refreshing position-denial timers. See the bench section above
for frame assumptions and launch readiness.

The navigator returns no estimate and sends no navigation telemetry before
alignment. Both text and binary commands must follow valid phase transitions;
launch also requires aligned navigation, a fresh IMU, and (when enabled) a recent
accepted GPS position. Jog mode cannot collect startup alignment or pad updates.
`kill` does not realign, and it latches termination until `ResetTermination`. Send `ekf reset` from the updated GroundControl to restart
alignment without rebooting, or power-cycle the Teensy. The reset is accepted
only in Standby/Auto with no latched termination, and clears the EKF, learned
biases/noise, GPS origin, pending commands and active MPC horizon. Mission choice,
navigation configuration and the hardware clock are preserved. GroundControl
disables MPC/Lossless and clears cached work before sending. USB reports
`EKF reset accepted` or `EKF reset rejected`; UDP send alone does not acknowledge
execution. Keep stationary for fresh alignment and GPS-origin initialization;
navigation telemetry pauses until alignment completes. Reset does not relax the
stationary checks. Rebuild both Teensy and GroundControl for this command; ESP32
continues forwarding the same COBS framing and needs no update.

On a known stationary support in Auto prelaunch (Standby/Ready/Armed), the navigator
now applies a zero-velocity measurement at most 5 Hz, after 200 fresh stationary
IMU samples spanning about 2 seconds. This uses the EKF innovation gate and
covariance update, so it can correct velocity and observable bias errors without
overwriting position or altitude. Updates are deferred off GPS fusion ticks to
avoid adding another matrix update to that tick. Motion, a 50 ms IMU gap, stale
GPS after reception has begun, excessive GPS speed, Jog, or flight disables the
constraint and requires another stillness window. Before any eligible GPS fix,
the known-supported-pad assumption permits stationary updates using the IMU gate.
**Keep the vehicle supported and still during this procedure:** an IMU alone
cannot distinguish rest from constant-speed translation.

After 1,000 continuous stationary IMU samples (about 10 seconds), the largest
per-axis measured standard deviation raises each prediction white-noise sigma
above its datasheet floor if necessary. The result freezes once per boot; it does
not adapt to flight dynamics. Accel/gyro bias random-walk allowances are trial
values of 0.003 m/s^2/sqrt(s) and 0.0001 rad/s/sqrt(s), respectively, pending longer
logs. This requires no vehicle rotation, but a single resting orientation cannot
identify the full accelerometer offset/scale calibration or motor vibration noise.
No zero-rate measurement or hard position/altitude clamp is added.

The legacy ESP32/ground packet layout and COBS framing remain supported. The default
modern `TelemetryFrame` now carries `SensorData.timestamp_us` instead of the old
floating-point seconds field; modern consumers must rebuild against `common`.
Telemetry timestamps remain at the last actual IMU sample when no new sample
arrives. Command loss now engages the link-loss fallback described in
"Safety behaviour"; the thrust-calibration TODO remains.

## Ground station integration

The adjacent flight-software repository now provides the ground application:
[GroundControl runbook](../ground-control/README.md).
It imports this workspace's shared packet types and runs Lossless and MPC on the
computer. It sends the existing ten-step normalized-throttle/radian horizon;
navigation and actuator gating remain onboard.

Modern telemetry is selected in `teensy41-firmware/src/config.rs` so the ground
station can confirm phase transitions and inspect real sensor data. UART writes
are incremental: a modern frame does not block a full sensor/navigation tick.
Rebuild and flash the flight binary (`cargo build-teensy`) to use this format.
The ESP32 remains a transparent COBS bridge and needs no new packet decoder.
The prototype UART uses Teensy TX **20** -> ESP32 header **RX (GPIO16)**, and ESP32
header **TX (GPIO17)** -> Teensy RX **22**,
with a shared ground and 3.3 V logic at 115200 baud (8N1). The full flight binary
uses separate FlexIO3 shifters/timers for both directions. LPUART8 is unused;
p20 is an output and p22 is an input. Select the new `monoprop-flight-rx22-tx20.hex`
image in its timestamped `target/prepared/` directory; the previous `rx20-tx22`
image uses the opposite roles.
LiDAR must remain disabled with this harness. Flash the updated ESP32 RX16/TX17
build to use its labeled RX/TX header pads; the earlier GPIO14/15 build uses
different pins. An existing RX22/TX20 Teensy build needs no reflash for this change,
although its startup message may still name the old ESP GPIO14/15 wiring. The
packet format is unchanged. Use ESP32 `featheresp32`; `featheresp32-echo` does not forward UART.

After building and flashing the full Teensy binary, its USB `ESP link` line reports
`rx_pin=22 tx_pin=20`, `rx_bytes`, `decoded_commands`, `rx_errors`, `rx_overflows`,
`tx_bytes`, `tx_loaded`, `tx_pending`, and `tx_frames_queued` once per second.
GroundControl's delimiter heartbeat should
increase `rx_bytes` without decoding a command. Decoded counts indicate parsing,
not flight-state acceptance. `tx_bytes` counts bytes accepted into the software
queue, `tx_loaded` counts bytes written into the hardware transmitter, and
`tx_pending` is the remaining software queue depth. None acknowledges remote receipt.
The 1024-byte RX buffer keeps command parsing outside the ISR; a 512-byte TX
buffer drains through interrupts while navigation runs. On receive data loss,
the partial command is discarded through the next zero delimiter. FlexIO2 is also
reserved because it shares the FlexIO3 clock root. This driver has build and host
test coverage; its timing and wiring still need verification on the actual boards.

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

The lidar driver implements `sensors::Lidar` and the M10 stream `sensors::Gnss` (`crates/sensors`),
so another vehicle can use them. The estimator here keeps its own input types; `crates/sensors` says why.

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
The LiDAR smoke test retains its p22 XSHUT startup cycle. The full flight binary
requires a separate XSHUT pin assignment before LiDAR can be enabled alongside
ESP32 RX on p22. Cached ranges are available only for diagnostics,
never as fresh EKF observations. The AK09918 driver and smoke test are available;
magnetometer fusion remains disabled in the flight configuration pending integration
and calibration. The onboard ES-EKF and alignment gates remain in place.


### Telemetry-driven ground MPC

GroundControl uses the transmitted fused position and velocity directly. Firmware
launch readiness requires IMU alignment, a fresh IMU sample and a recently fused
GPS position (unless `launch.allow_imu_only` is set). GPS origin is never established or rebased during flight.

Local GPS fixes are retained across skipped telemetry ticks until successfully
encoded and queued, once only, and only up to 100 ms after receiver receipt.
This cache is for telemetry only: it never causes repeated EKF fusion, and EKF
reset clears it. The wire format and ESP32 relay remain unchanged. Missing GPS
corrections can allow the reported inertial position to drift.
