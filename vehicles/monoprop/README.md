# Monoprop (Test 1 electric prototype)

A small electric test vehicle: Teensy 4.1 flight computer, two stacked contra-rotating props on two
ESCs, two-axis TVC servos, about 1.05 kg. It flies tethered hovers to test the estimator, the flight
core and the radio link before Monarch flies.

| Path | What it is |
|---|---|
| [`vehicle.toml`](vehicle.toml) | Mass, thrust range and gimbal limit. The source for everything below. |
| [`firmware/`](firmware) | Teensy firmware (`teensy41-firmware`), the `no_std` flight core with the estimator (`flight-core`), the wire protocol (`common`), the ESP32 radio bridge and its telemetry monitor. Own Cargo workspace (embedded target). |
| [`ground-control/`](ground-control) | `GroundControl`: the laptop program that runs the MPC and sends commands over the bridge. Settings in `ground.toml`. |
| [`electronics/`](electronics) | KiCad boards (IMU, ESP32, radio, UWB, GSE signal conditioning) and schematics. |
| [`export.toml`](export.toml) | What `tools/export_vehicle.py monoprop` bundles. |

Copies of the vehicle numbers: the firmware compiles `firmware/flight-core/config/monoprop.toml`
(the Teensy cannot read files) and `ground-control/ground.toml` has its own. A test
(`ground-control/tests/vehicle_file.rs`) fails if either drifts from `vehicle.toml`.

Simulator plant: `sim/RocketSimulation/rust_rocket_sim/src/monoprop*.rs` (`cargo run --release -- --plant monoprop` in that folder).

Still to measure: inertia, gimbal-to-centre-of-mass distance, and the thrust curve (see `ACTION_ITEMS.md`).
