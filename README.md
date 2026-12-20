# lander

All vehicle code for GT Propulsive Landers in one repository: guidance, navigation and control,
the simulator, flight software, prototype firmware, the ground station and test stand, hardware
designs, propulsion analysis and training material. Each folder was imported from its old repo
with its full git history, so `git log -- <path>` and `git blame` still reach the original commits.

The other repos in the org: `aiaa-research` (all papers, one folder each), `Testing` (hotfire data in Git LFS),
`pl-website`, `wiki` and `.github`. Every other old repo was folded into this one or into `aiaa-research`.

## Where things are and what state they are in

| Area | Live code | Status | Next steps |
|---|---|---|---|
| [`vehicle/`](vehicle) | `full-scale.toml`, `monoprop.toml`, the `vehicle` crate | Live. The single source of masses, inertia, thrust range, Isp, gimbal limit and lever arm. Full-scale numbers were recomputed from the CAD mass budget (wet 79.9 kg, Ixx 25.1 kg m², Isp 216 s). | Update when the mass budget changes; nothing else should hard-code these. |
| [`gnc/navigation/`](gnc/navigation) | `estimation` (crate `Estimation`) | Live. One ES-EKF, `no_std`, used by both the Lander and the Teensy firmware, with unit, fault and NEES tests. | Set the magnetic reference field for the test site; Allan-variance the real IMU. |
| [`gnc/guidance/`](gnc/guidance) | `planner_f` (crate `planner_f`), `LosslessConvexification` (crate `rust_lossless`), `python/` (planner F reference) | Planner F is ported to Rust and matches the Python reference to solver tolerance (one SOCP about 25 ms). Lander still flies LCvx, which cannot be exact for this pure-TVC vehicle. | Measure eps at full, half and empty tanks; pick the guidance Isp (180 or 216 s); wire planner F into Lander and the sim, run Monte Carlo, then retire LCvx. |
| [`gnc/control/`](gnc/control) | `MPC` (crate `MPC`); `LQR/` (MATLAB, reference) | Live. Nonlinear MPC used by the Lander and the sim. | Tune against the new inertia on hardware-in-the-loop. |
| [`sim/`](sim) | `RocketSimulation/rust_rocket_sim` | Live. 6-DOF sim with the Lander flight state machine in the loop. Full-scale closed loop now lands softly (40 s, 1.6 m/s, 1.8 m from the pad). | Shorten the 12 s low hover before touchdown; Monte Carlo runs. |
| [`flight/`](flight) | `lander` (full-scale flight software), `ground-control` (prototype ground station) | Lander: state machine, navigator, guidance, MPC, RCS and logging are done and tested in sim; it has no hardware drivers yet. Ground control talks to the prototype firmware over its CRC-framed wire format. | Write the Jetson hardware drivers (IMU, GPS, TVC, valves). |
| [`firmware/`](firmware) | Teensy 4.1 prototype firmware, `flight-core`, `common`, `esp32-bridge` | Live, separate embedded workspace. Builds for the Teensy in CI. | Bench checks listed in `firmware/README.md` before the next flight. |
| [`ground/`](ground) | `web` (GUI), `crates/gs-bridge`, `crates/gs-protocol`, `crates/gs-stand`, `stand/arduino` | Live. One GUI for the sim, the stand and the vehicle. `gs-stand` is the canonical test stand controller (see below). | Bench-test the stand end to end after the igniter rewire. |
| [`propulsion/`](propulsion) | `gtpl_prop` (Python), `scripts/`, `mtv-sim` | Live analysis library with tests. | Rerun CEA with liquid N2O (the committed "N2O" run is LOX/paraffin). |
| [`hardware/`](hardware) | `electronics`, `avionics`, `datasheets` | Design files only (schematics, layouts, gerbers). | None from the code side. |
| [`training/`](training) | `controls/` interactive guide and exercises | Live. | Re-point GitHub Pages and the exercise links at this repo at migration. |
| [`legacy/`](legacy) | Nothing built | Archived. Old prototypes kept for reference: the old C++/Python estimators and `rust-ekf`, the original Monoprop crates, the old ControlLoop, the old MATLAB/Python sims and the first monoprop firmware. [`legacy/README.md`](legacy/README.md) says what replaced each one. | Delete pieces once nobody needs them for reference. |
| [`crates/imu`](crates/imu) | crate `imu` | Live. IMU sample type, driver trait, VN-300 driver and emulator. | |

Everything the team still has to do by hand (hardware, measurements, decisions) is in
[`ACTION_ITEMS.md`](ACTION_ITEMS.md).

### Decision to confirm: what runs the test stand

There were two stand controllers: the Rust `gs-stand` (driven from the ground GUI) and the old
Python procedures. The cleanup made `gs-stand` canonical and moved the Python version to
`ground/stand/legacy-python`. That is easy to reverse if the team prefers the Python procedures.

### Hardware actions before the next test

- Move the igniter wire from D13 to A1 and reflash **both** stand Arduinos together.
- PUISO now fails open on power loss. Confirm that is the safe state you want.
- Rotate the Wi-Fi password. It is still in old git history (history was not rewritten).
- Work through the bench-check lists in `ground/stand/arduino/README.md` and `firmware/README.md`
  before powering anything.

## Building

### Host Rust (GN&C, sim, flight, ground tools, `vehicle`)

One Cargo workspace rooted at `Cargo.toml`, with a single `Cargo.lock`:

```sh
cargo build --workspace --all-targets
cargo test --workspace
```

`ndarray-linalg` uses the system OpenBLAS, so install it first:

- macOS: `brew install openblas` (the build finds the Homebrew keg on its own)
- Ubuntu/Debian: `sudo apt install libopenblas-dev pkg-config libfontconfig1-dev libfreetype6-dev`
  (fontconfig and freetype are for `plotters`, used by MPC)

Useful entry points:

```sh
cargo run -p rust_rocket_sim --release     # closed-loop sim (see sim/README.md for modes)
cargo test -p Lander                       # flight software
cargo test -p Estimation                   # navigation filter
cargo test -p planner_f --release          # landing guidance (closed-loop tests are release-only)
cargo run -p gs-bridge                     # ground bridge for the web GUI (see ground/README.md)
```

### Firmware (Teensy 4.1)

`firmware/` is a separate embedded workspace with its own `rust-toolchain.toml` and
`.cargo/config.toml`. From `firmware/`:

```sh
cargo test -p monoprop-flight-core -p monoprop-common   # host tests
cargo build-teensy                                      # cross-compile for the Teensy
```

See `firmware/README.md` for flashing.

### Ground GUI

```sh
cd ground/web && npm ci && npm run dev
```

### Propulsion

```sh
cd propulsion && python -m pip install -r requirements.txt && python -m pytest
```

## CI

`.github/workflows/`: `rust-host` builds and tests the host workspace, `rust-embedded` tests and
builds `firmware/`, and `web` builds `ground/web`. Each runs only when its paths change.

## Working here

Work on a branch and open a pull request into `main`; CI must pass before merging.
