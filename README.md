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
```

If the embedded target is not installed yet:

```bash
rustup target add thumbv7em-none-eabihf
```

Flashing is intentionally left outside Cargo because teams usually differ on loader setup. Once a `.elf` or `.hex` flow is chosen, we can add a project-local `flash` alias.

## Architecture direction

- Teensy 4.1 owns the hard real-time loop, sensor readout, onboard state estimation, actuator outputs, and failsafes.
- The future ESP32 link handles WiFi transport and command/telemetry forwarding.
- `flight-core/` mirrors the modular shape of `monoprop-flight-software/Lander` so we can port logic into an embeddable crate instead of duplicating state definitions in each firmware binary.
- The current estimator/controller are intentionally simple placeholders and act as a landing zone for the later Rust port of the Monoprop control loop and sensor-fusion logic.
