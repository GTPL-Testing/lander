# monoprop-prototype-software

Prototype embedded Rust workspace for the Monoprop flight computer.

## What is here

- `common/`: shared transport packet types used by onboard firmware and future ground tooling.
- `flight-core/`: embedded control-loop core with `Lander`-style state, scheduler, navigator, and controller contracts.
- `teensy41-firmware/`: first-pass Teensy 4.1 runtime scaffold with a fixed-rate loop, UART link, telemetry serialization, and estimator/control-loop boundaries.

## Current goal

This workspace is the minimum firmware layer needed to start running Rust on the Monoprop prototype:

1. boot a `no_std` Teensy 4.1 binary,
2. establish the board timing loop,
3. define the shared Rust data model the control loop will consume,
4. provide a clean seam for future IMU, GPS, actuator, and ESP32 transport drivers.

## Build notes

This repo currently targets the Teensy 4.1 first.

```bash
cd monoprop-prototype-software
cargo check-common
cargo build-teensy
cargo build-imu-test
cargo build-lidar-test
cargo build-mag-test
cargo build-esc-test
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
drivers. Its existing `SensorSuite::read(now_s) -> SensorData` interface and
`monoprop_common` data types stay unchanged. Scheduling, packet timestamps and
sample retention belong in that adapter, rather than in a device driver. A
future RTIC task can own each driver and pass its typed samples to the adapter
without copying sensor code into the external control loop.

Initialization and readiness contracts remain sensor-specific: BMI323 retains
its existing initialization and status-bearing samples; VL53L1 initialization
starts calibration and subsequent sample calls advance it without a spin wait;
AK09918 requires explicit timed initialization and returns `Ok(None)` when no
new conversion is available. Lidar transport failures, calibration samples,
not-ready polls and invalid ranges never become control-loop observations.
The existing IMU caching policy remains unchanged and magnetometer fusion is
not enabled by this merge.

### External navigation boundary

The incoming `rust-ekf` dependency now references the external navigation Git
repository on `main`, rather than relying on a sibling checkout. Dependency
resolution used navigation commit `34bac3ce` during this integration.
Fetching it requires GitHub access; the repository's own remote URL was not
changed. The existing SSH key was used for this merge because cached HTTPS
credentials were rejected.

The host `monoprop-flight-core` default features build against that external
ESEKF implementation. The Teensy package deliberately uses
`default-features = false`: `external-navigation` currently requires `std`
and allocation, so the MCU still uses the lightweight navigator fallback.
Successful Teensy compilation does not mean the real ESEKF is running onboard.
That requires a separate embedded port of the external library, not a copied
filter implementation in this firmware.

Sensor acquisition and the packet adapter remain onboard; actuator commands
still come through the ESP32 link with the existing timeout behavior. No
onboard position-hold or guidance controller was introduced.

## Architecture direction

- Teensy 4.1 owns the hard real-time loop, sensor readout, onboard state estimation, actuator outputs, and failsafes.
- The future ESP32 link handles WiFi transport and command/telemetry forwarding.
- The current firmware routes the ESP32 UART over `LPUART2` on `p14/p15` so the BMI323 can keep exclusive ownership of `p0/p1/p26/p27`.
- `flight-core/` mirrors the modular shape of `monoprop-flight-software/Lander` so we can port logic into an embeddable crate instead of duplicating state definitions in each firmware binary.
- `teensy41-firmware/src/sensors.rs` exposes reusable sensor modules; device configuration is shared by the runtime and smoke tests.
- That same sensor layer now includes a reusable `VL53L1` I2C seam and feeds `lidar_range_m` through the shared `SensorData` packet.
- `teensy41-firmware/src/actuators.rs` now provides a reusable dual-ESC seam that maps the shared `ActuatorCommand.thrust_norm` onto two synchronized PWM outputs, preserving the flight-core interface instead of forking a separate actuator command stack.
- The current estimator/controller are intentionally simple placeholders and act as a landing zone for the later Rust port of the Monoprop control loop and sensor-fusion logic.
