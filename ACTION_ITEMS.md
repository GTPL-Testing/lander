# Action items for the team

Things the code cleanup could not do on its own: hardware work, measurements, decisions, and the
move into the real org. Tick an item off by deleting it (or move it to "Done" with a date) in a PR.

Priority: **P0** before anything is powered or fired again, **P1** before the next flight test,
**P2** when there is time.

## Test stand (before the next hotfire)

| P | Action | Why | Where |
|---|---|---|---|
| P0 | Move the igniter wire from pin D13 to pin A1 on the stand Arduino. | The bootloader blinks D13 on every reset, which can pulse the igniter. The new sketch uses A1. | `ground/stand/arduino` |
| P0 | Reflash **both** stand Arduinos with the new sketch at the same time. | The serial framing changed (newline-terminated). An old board and a new board will not talk to each other. | `ground/stand/arduino/README.md` |
| P0 | Compile the stand sketch with the Arduino IDE or `arduino-cli` before flashing. | It was edited but never compiled here (no Arduino toolchain on the cleanup machine). | `ground/stand/arduino` |
| P0 | Confirm on the stand that PUISO (pressurant isolation) **opens** when the relay board loses power, and decide if that is acceptable. | Since the 2026-11-05 rewiring its pin is LOW == open, so an unpowered, reset or crashed board opens it. If not acceptable, the wiring needs to change back. | `ground/stand/config.toml` (`[valves.fail_state]`) |
| P0 | Work through the bench-check list (valves, MTV homing, load cells, abort) with no propellant loaded. | Startup, arming and abort logic all changed. | `ground/stand/arduino/README.md`, `ground/crates/gs-stand/README.md` |
| P1 | Wire every load cell before power-up, or expect the stand to hang at startup. | The HX711 setup waits forever for a cell that is not connected. | `ground/stand/arduino` |
| P1 | Decide which controller runs the stand: `gs-stand` (Rust, from the ground GUI) or the old Python procedures. | The cleanup made `gs-stand` the default and moved the Python to `ground/stand/legacy-python`. Easy to switch back. | `ground/` |

## Monoprop prototype (firmware)

| P | Action | Why | Where |
|---|---|---|---|
| P0 | Change the Wi-Fi password the ESP32 bridge uses. | The old one is in git history, and history was not rewritten. The new one goes in the git-ignored secrets file. | `vehicles/monoprop/firmware/esp32-bridge` |
| P0 | Run the firmware bench checks before the next tethered test. | Link-loss behaviour, throttle limits, kill latch, panic handler and watchdog all changed. | `vehicles/monoprop/firmware/README.md` |
| P1 | Tune the link-loss fallback on the tether (throttle to 85% then cut after 6 s). | The numbers are first guesses. | `vehicles/monoprop/firmware/flight-core` |
| P1 | Expect only the tethered hover mission to launch while the lidar is off. | The launch gate needs a height source. | `vehicles/monoprop/firmware/flight-core` |

## Propulsion

| P | Action | Why | Where |
|---|---|---|---|
| P1 | Rerun CEA with **liquid N2O** / paraffin. | The committed "N2O" run is actually liquid oxygen / paraffin, so Isp, c* and the throat heat flux built on it are off. | `vehicles/monarch/propulsion/` |
| P1 | Decide frozen vs equilibrium properties for the Bartz heat-flux estimate, and the worst-case tank temperature. | Both change the nozzle thermal margin and the relief sizing. | `vehicles/monarch/propulsion/` |
| P2 | Run the MATLAB scripts once to confirm they still match. | They were edited but MATLAB was not run. | `vehicles/monarch/propulsion/`, `gnc/control/LQR` |

## Guidance, navigation and control

| P | Action | Why | Where |
|---|---|---|---|
| P1 | Measure eps (the centre-of-percussion offset, J_t / (m L)) at full, half and empty propellant. | The landing guidance depends on it. The new mass properties give about 0.54 m, not the 1.35 m the paper used. | `vehicles/monarch/vehicle.toml`, `gnc/guidance/planner_f` |
| P1 | Choose the guidance Isp: 180 s (paper) or 216 s (vehicle file). | It changes planned fuel by about 20% (3.65 kg vs 3.08 kg on the example landing). | `vehicles/monarch/vehicle.toml` |
| P1 | Measure the real gimbal slew rate and add slew limits to the vehicle file. | Guidance assumes 100 deg/s; the sim plant manages about 86 deg/s. | `vehicles/monarch/vehicle.toml` |
| P1 | Set the magnetic reference field for the test site (World Magnetic Model). | The estimator uses the simulator's field, not the launch site's. | `gnc/navigation/estimation/src/env.rs` |
| P2 | Fill in Monarch's per-component mass model (frame, N2, nitrous tank, engine) from CAD. | The optional `monarch()` profile still uses the old frame inertia (6.65 kg m2); the vehicle file says 25.1. The default profile reads the vehicle file, so this only matters once the component model is used. | `vehicles/monarch/flight-software/src/vehicle/profiles/monarch.rs` |
| P2 | Characterize the flight IMU's noise (Allan variance) and replace the datasheet values. | Filter tuning. | `gnc/navigation/estimation` |
| P2 | Once eps and Isp are set: wire the new landing guidance into `vehicles/monarch/flight-software` and the sim, run Monte Carlo, then retire LCvx. | LCvx cannot be exact for this vehicle. | `vehicles/monarch/flight-software`, `sim/` |

## Flight software

| P | Action | Why | Where |
|---|---|---|---|
| P1 | Write the Jetson hardware drivers (IMU, GPS, TVC servos, valves). | The Lander binary runs only against the sim today. | `vehicles/monarch/flight-software` |
| P2 | Fix the 12 s low hover (2 to 4 m) before touchdown in the full-scale sim. | Wastes propellant. | `vehicles/monarch/flight-software`, `sim/` |
| P2 | Slow the ground-control "land" command for the monoprop sim, which touches down at 2 m/s. | Hard landing. | `vehicles/monoprop/ground-control` |

## Moving into Propulsive-Landers-GT (needs Aneesh's go-ahead)

| P | Action | Why |
|---|---|---|
| P1 | Approve moving `GTPL-Testing/lander` into the real org. | All of the work so far is in the testing org only. |
| P1 | Push the 90 hotfire `.tdms` files' LFS objects to the real `Testing` repo. | They are missing on the real org's server (404). A good copy exists in `GTPL-Testing/Testing` and in the local archive. |
| P1 | Remove the old repos that were folded into this one or into `aiaa-research` (already done in the testing org; backups in `_archive/gtpl-testing-consolidation-2026-12-20`). | The org goes from 22 repos to 6. |
| P2 | Point the training site's GitHub Pages and its exercise links at the new repo. | They still point at the old `training` and `control` repos. |
