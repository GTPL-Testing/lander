# lander

All vehicle code for GT Propulsive Landers in one repository. Code for one vehicle lives in
`vehicles/<vehicle>/` (Monoprop, Monarch, Dragonfly); code every vehicle shares (guidance,
navigation and control, the simulator, the ground station and test stand) lives beside it. Each folder was imported from its old repo
with its full git history, so `git log -- <path>` and `git blame` still reach the original commits.

The other repos in the org: `aiaa-research` (all papers, one folder each), `Testing` (hotfire data in Git LFS),
`pl-website`, `wiki` and `.github`. Every other old repo was folded into this one or into `aiaa-research`.

## Where things are and what state they are in

| Area | Live code | Status | Next steps |
|---|---|---|---|
| [`vehicles/`](vehicles) | One folder per vehicle: [`monoprop/`](vehicles/monoprop) (electric prototype: firmware, ground control, electronics), [`monarch/`](vehicles/monarch) (full-scale hybrid: flight software, propulsion), [`dragonfly/`](vehicles/dragonfly) (placeholder). Each has a `vehicle.toml` with its masses, inertia, thrust range, Isp, gimbal limit and lever arm, read through the `crates/vehicle` crate. | Live. Monarch numbers were recomputed from the CAD mass budget (wet 79.9 kg, Ixx 25.1 kg m², Isp 209.5 s). | Update `vehicle.toml` when the mass budget changes; nothing else should hard-code these. Export a vehicle for test day with `python3 tools/export_vehicle.py <vehicle>` (see below). |
| [`gnc/navigation/`](gnc/navigation) | `estimation` (crate `Estimation`) | Live. One ES-EKF, `no_std`, used by both the Lander and the Teensy firmware, with unit, fault and NEES tests. | Set the magnetic reference field for the test site; Allan-variance the real IMU. |
| [`gnc/guidance/`](gnc/guidance) | `planner_f` (the CoP-SOCP landing planner), `LosslessConvexification` (crate `rust_lossless`), `python/` (CoP-SOCP reference) | CoP-SOCP is ported to Rust and matches the Python reference to solver tolerance (one SOCP about 25 ms). Lander still flies LCvx, which cannot be exact for this pure-TVC vehicle. | Measure eps at full, half and empty tanks; pick the guidance Isp (180 or 209.5 s); wire CoP-SOCP into Lander and the sim, run Monte Carlo, then retire LCvx. |
| [`gnc/control/`](gnc/control) | `MPC` (crate `MPC`); `LQR/` (MATLAB, reference) | Live. Nonlinear MPC used by the Lander and the sim. | Tune against the new inertia on hardware-in-the-loop. |
| [`sim/`](sim) | `RocketSimulation/rust_rocket_sim` | Live. 6-DOF sim with the Lander flight state machine in the loop. Full-scale closed loop lands softly in about 27 s, typically 0.3 m from the pad (100 of 100 seeded flights without wind, 99 of 100 in light wind); `--plant monoprop` hovers and lands with its real firmware and ground control. `viewer/` replays flights in 3D in a browser. | Find the occasional tilt termination in Hover; Monte Carlo runs. |
| [`ground/`](ground) | `web` (GUI), `crates/gs-bridge`, `crates/gs-protocol`, `crates/gs-stand`, `stand/arduino` | Live. One GUI for the sim, the stand and the vehicle. `gs-stand` is the canonical test stand controller (see below). | Bench-test the stand end to end after the igniter rewire. |
| [`hardware/`](hardware) | `avionics`, `datasheets` (Monoprop boards are in `vehicles/monoprop/electronics`) | Design files only (schematics, layouts, gerbers). | None from the code side. |
| [`training/`](training) | `controls/` interactive guide and exercises | Live. | Re-point GitHub Pages and the exercise links at this repo at migration. |
| [`legacy/`](legacy) | Nothing built | Archived. Old prototypes kept for reference: the old C++/Python estimators and `rust-ekf`, the original Monoprop crates, the old ControlLoop, the old MATLAB/Python sims and the first monoprop firmware. [`legacy/README.md`](legacy/README.md) says what replaced each one. | Delete pieces once nobody needs them for reference. |
| [`crates/`](crates) | crates `imu` and `vehicle` | Live. IMU sample type, driver trait, VN-300 driver and emulator; the vehicle-parameter loader. | |

### Vehicle at a glance

| | Monoprop | Monarch |
|---|---|---|
| Runs on | Teensy 4.1 (`vehicles/monoprop/firmware`), flown from a laptop (`vehicles/monoprop/ground-control`) | Jetson (`vehicles/monarch/flight-software`) |
| Status | Tethered hover tests; bench checks pending | Lands softly in sim; no hardware drivers yet |
| Shared code it uses | `gnc/navigation/estimation` | `gnc/navigation`, `gnc/control/MPC`, `gnc/guidance`, `sim/`, `ground/` |

Everything the team still has to do by hand (hardware, measurements, decisions), including the open
design questions from the code review, is in [`ACTION_ITEMS.md`](ACTION_ITEMS.md).

### Decision to confirm: what runs the test stand

There were two stand controllers: the Rust `gs-stand` (driven from the ground GUI) and the old
Python procedures. The cleanup made `gs-stand` canonical and moved the Python version to
`ground/stand/python`. That is easy to reverse if the team prefers the Python procedures.

### Hardware actions before the next test

- Move the igniter wire from D13 to A1 and reflash **both** stand Arduinos together.
- PUISO now fails open on power loss. Confirm that is the safe state you want.
- Rotate the Wi-Fi password. It is still in old git history (history was not rewritten).
- Work through the bench-check lists in `ground/stand/arduino/README.md` and `vehicles/monoprop/firmware/README.md`
  before powering anything.

## Exporting a vehicle for test day

```sh
python3 tools/export_vehicle.py monoprop     # or monarch; --no-build to skip compiling
```

Writes `export/<vehicle>_<date>_<commit>/` (and a `.tar.gz`) holding the built firmware and
programs, the parameter and config files, the vehicle's docs and the action items, the source they
were built from, and a `MANIFEST.md` with the exact commit and a checksum for every file. It refuses
to run with uncommitted changes. What goes in is set by `vehicles/<vehicle>/export.toml`; see
[`vehicles/README.md`](vehicles/README.md).

## Building

### Host Rust (GN&C, sim, Monarch flight software, Monoprop ground control, ground tools)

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
cargo test -p planner_f --release          # CoP-SOCP landing guidance (closed-loop tests are release-only)
cargo run -p gs-bridge                     # ground bridge for the web GUI (see ground/README.md)
```

### Firmware (Teensy 4.1)

`vehicles/monoprop/firmware/` is a separate embedded workspace with its own `rust-toolchain.toml` and
`.cargo/config.toml`. From `vehicles/monoprop/firmware/`:

```sh
cargo test -p monoprop-flight-core -p monoprop-common   # host tests
cargo build-teensy                                      # cross-compile for the Teensy
```

See `vehicles/monoprop/firmware/README.md` for flashing.

### Ground GUI

```sh
cd ground/web && npm ci && npm run dev
```

### Propulsion

```sh
cd vehicles/monarch/propulsion && python -m pip install -r requirements.txt && python -m pytest
```

## CI

`.github/workflows/`: `rust-host` builds and tests the host workspace, `rust-embedded` tests and
builds `vehicles/monoprop/firmware/`, and `web` builds `ground/web`. Each runs only when its paths change.

## Working here

Work on a branch and open a pull request into `main`; CI must pass before merging.
