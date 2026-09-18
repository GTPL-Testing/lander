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

### Flashing the Teensy 4.1

Build the IMU test:

```bash
cd monoprop-prototype-software
cargo build-imu-test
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

Flash it with `teensy_loader_cli`:

```bash
teensy_loader_cli --mcu=TEENSY41 -w -v imu-smoke.hex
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

## Architecture direction

- Teensy 4.1 owns the hard real-time loop, sensor readout, onboard state estimation, actuator outputs, and failsafes.
- The future ESP32 link handles WiFi transport and command/telemetry forwarding.
- The current firmware routes the ESP32 UART over `LPUART2` on `p14/p15` so the BMI323 can keep exclusive ownership of `p0/p1/p26/p27`.
- `flight-core/` mirrors the modular shape of `monoprop-flight-software/Lander` so we can port logic into an embeddable crate instead of duplicating state definitions in each firmware binary.
- `teensy41-firmware/src/sensors.rs` now provides the first reusable BMI323 sensor seam for both the firmware runtime and the IMU smoke test.
- That same sensor layer now includes a reusable `VL53L1` I2C seam and feeds `lidar_range_m` through the shared `SensorData` packet.
- The current estimator/controller are intentionally simple placeholders and act as a landing zone for the later Rust port of the Monoprop control loop and sensor-fusion logic.
