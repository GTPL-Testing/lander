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
| P1 | Decide which controller runs the stand: `gs-stand` (Rust, from the ground GUI) or the old Python procedures. | The cleanup made `gs-stand` the default and moved the Python to `ground/stand/python`. Easy to switch back. | `ground/` |

## Monoprop prototype (firmware)

| P | Action | Why | Where |
|---|---|---|---|
| P0 | Change the Wi-Fi password the ESP32 bridge uses. | The old one is in git history, and history was not rewritten. The new one goes in the git-ignored secrets file. | `vehicles/monoprop/firmware/esp32-bridge` |
| P0 | Run the firmware bench checks before the next tethered test. | Link-loss behaviour, throttle limits, kill latch, panic handler and watchdog all changed. | `vehicles/monoprop/firmware/README.md` |
| P1 | Tune the link-loss fallback on the tether (throttle to 85% then cut after 6 s). | The numbers are first guesses. | `vehicles/monoprop/firmware/flight-core` |
| P0 | Update ground control before the next tethered flight (new `ground.toml` keys `landing_speed_mps`, `max_throttle_rate_per_s`). | In the sim the old version bounced 0.3 m at hover and landed at 2.6 m/s: its MPC did not know the firmware limits how fast the throttle moves, and it was given the pad as a sudden target. | `vehicles/monoprop/ground-control` |
| P1 | Start within half a meter of the hover point, or retune the lateral MPC weights. | In the sim, being 0.7 m to 1 m off to the side makes the MPC tilt past 30 deg, and the firmware then cuts the motors. | `vehicles/monoprop/ground-control/src/mpc_crate.rs` |
| P1 | Expect only the tethered hover mission to launch while the lidar is off. | The launch gate needs a height source. | `vehicles/monoprop/firmware/flight-core` |

## Propulsion

| P | Action | Why | Where |
|---|---|---|---|
| P1 | Rerun CEA with **liquid N2O** / paraffin. | The only committed run is liquid oxygen / paraffin (its folder was misnamed "N2O" and is now `CEA OF7.1 PC40 LOXPW`), so Isp, c* and the throat heat flux built on it are off. | `vehicles/monarch/propulsion/` |
| P1 | Measure Isp and chamber pressure in a hotfire, then set the simulator's `combustion_efficiency` and `isp_s` from them. | The curves now use liquid N2O (ideal c* 1589 m/s and Isp 246 s at O/F 7), but the 0.85 efficiency is an estimate and moves the hover Isp of 209.5 s directly. `mtv-sim` assumes 0.95 on c* and 0.95 on thrust coefficient, which would give about 222 s. The curves also assume 40 bar and ideal expansion, so they are optimistic at low throttle. | `sim/RocketSimulation/rust_rocket_sim/src/fluid_dynamics.rs`, `vehicles/monarch/vehicle.toml` |
| P1 | Decide frozen vs equilibrium properties for the Bartz heat-flux estimate, and the worst-case tank temperature. | Both change the nozzle thermal margin and the relief sizing. | `vehicles/monarch/propulsion/` |
| P2 | Run the MATLAB scripts once to confirm they still match. | They were edited but MATLAB was not run. | `vehicles/monarch/propulsion/`, `gnc/control/LQR` |

## Guidance, navigation and control

| P | Action | Why | Where |
|---|---|---|---|
| P1 | Measure eps (the centre-of-percussion offset, J_t / (m L)) at full, half and empty propellant. | The landing guidance depends on it. The new mass properties give about 0.54 m, not the 1.35 m the paper used. | `vehicles/monarch/vehicle.toml`, `gnc/guidance/planner_f` |
| P1 | Choose the guidance Isp: 180 s (paper) or 209.5 s (vehicle file). | It changes planned fuel by about 16% (3.65 kg vs 3.16 kg on the example landing). | `vehicles/monarch/vehicle.toml` |
| P1 | Measure the real gimbal slew rate and add slew limits to the vehicle file. | Guidance assumes 100 deg/s; the sim plant manages about 86 deg/s. | `vehicles/monarch/vehicle.toml` |
| P1 | Set the magnetic reference field for the test site (World Magnetic Model). | The estimator uses the simulator's field, not the launch site's. | `gnc/navigation/estimation/src/env.rs` |
| P2 | Fill in Monarch's per-component mass model (frame, N2, nitrous tank, engine) from CAD. | The optional `monarch()` profile still uses the old frame inertia (6.65 kg m2); the vehicle file says 25.1. The default profile reads the vehicle file, so this only matters once the component model is used. | `vehicles/monarch/flight-software/src/vehicle/profiles/monarch.rs` |
| P2 | Characterize the flight IMU's noise (Allan variance) and replace the datasheet values. | Filter tuning. | `gnc/navigation/estimation` |
| P1 | Time CoP-SOCP on the Jetson. | The flight software waits for each plan while it flies on. The sim assumes 0.8 s for the first search and 0.2 s for each plan; slower solves need new Monte Carlo runs. | `vehicles/monarch/flight-software/src/algorithms/landing.rs`, `sim/RocketSimulation/rust_rocket_sim/src/guidance_delay.rs` |
| P2 | Decide what flies the ascent, so LCvx can be retired. | CoP-SOCP only plans landings. LCvx still flies the ascent and takes over a descent if CoP-SOCP finds no plan. | `vehicles/monarch/flight-software/src/algorithms/guidance.rs` |

## Flight software

| P | Action | Why | Where |
|---|---|---|---|
| P1 | Write the Jetson hardware drivers (IMU, GPS, TVC servos, valves). | The Lander binary runs only against the sim today. | `vehicles/monarch/flight-software` |
| P1 | Measure the height of the centre of mass above the pad with Monarch standing on its legs. | The descent target and the Landed check both use `PAD_COM_HEIGHT_M` (1.5 m, the simulator's value). | `vehicles/monarch/flight-software/src/state.rs` |
| P1 | Align the navigator on the pad before arming (level from the accelerometer, heading from the magnetometer, gyro bias from standing still). | The flight binary starts from level, facing east, at the origin. If the vehicle really faces more than about 20 degrees away from that, the filter rejects every magnetometer reading. `Estimation::align` exists but nothing calls it. | `vehicles/monarch/flight-software/src/algorithms/navigator.rs` |
| P1 | Cut Monarch's engine at contact, not at "within 0.1 m of the pad and slower than 0.2 m/s". | The vehicle falls the rest. In the sim the middle touchdown is about 0.7 m/s and the hardest 2.0 m/s, right at the soft limit of 2 m/s, with up to 8 deg of tilt. | `vehicles/monarch/flight-software/src/fsm/mod.rs` |
| P2 | Run the landing Monte Carlo with stronger wind and a bad alignment on the pad. | 99 of 100 flights land softly in light wind (1 m/s at the ground, 5 m/s at 60 m, plus gusts), but one of them leans 29.6 deg on the way, and flight is terminated at 30 deg. | `sim/` |

## Design questions from the code review (need a decision before changing)

| Question | What the code does now | Where |
|---|---|---|
| Should the stand Arduino safe itself if it stops hearing from the ground station (heartbeat)? | It holds the last valve state until told otherwise. | `ground/stand/arduino/test_stand` |
| Should the hotfire torch close after the main oxidizer valve, not 100 ms before? | The torch closes first. | `ground/stand/sequences/` |
| Should losing the stand link mid-sequence abort instead of only logging? | `sequence_on_loss = "log"`. | `ground/stand/config.toml` |
| Should a pressure-sensor dropout in flight start a landing instead of terminating? | It terminates the flight. | `vehicles/monarch/flight-software/src/fsm` |
| Should flight-parameter and MPC-weight changes be refused in flight? | They are accepted in any phase. | `vehicles/monarch/flight-software/src/fsm` |
| Should the MPC track the guidance thrust profile, not only the position and velocity reference? | It ignores the planned thrust. | `vehicles/monarch/flight-software/src/fsm/autopilot.rs` |
| Should the monoprop link-loss fallback hold attitude, and should ground control compensate for link latency? | Throttle back then cut, attitude not held; no latency compensation. | `vehicles/monoprop/firmware/flight-core`, `vehicles/monoprop/ground-control` |
| Should guidance and MPC use the engine burnout mass (about 60.9 kg) instead of the dry mass (55.9 kg)? | They treat the 5 kg of nitrogen as burnable propellant. | `vehicles/monarch/vehicle.toml`, `crates/vehicle` |
| Should LCvx get its own tilt limit instead of reusing the gimbal limit? | Tilt is capped at the 15 deg gimbal limit. | `gnc/guidance/LosslessConvexification` |
| Should the slosh model use the real axial acceleration instead of 1 g? | Frequency is off by up to about 30% at high thrust. | `sim/` |
| Should the MPC library drop OpenBLAS (it only needs a vector norm)? | Every host build needs OpenBLAS installed. | `gnc/control/MPC/Cargo.toml` |
| Should the nozzle expansion ratio in CEA match the fixed design value (5.48)? | CEA assumes optimal expansion. | `vehicles/monarch/propulsion/` |
| Where should the 94 MB of copyrighted papers, 24 MB of Fluent output and 13 MB of stale `lossless_compare` fixtures live (Drive, LFS, or deleted)? | In git. | `vehicles/monarch/propulsion/`, `gnc/guidance/LosslessConvexification/lossless_compare` |
| Merge the three near-duplicate O/F sweep scripts and move `Pressure Ladder/MonarchGroundPFS.json` with the Monarch data? | Scattered. | `vehicles/monarch/propulsion/` |

## Moving into Propulsive-Landers-GT (needs Aneesh's go-ahead)

| P | Action | Why |
|---|---|---|
| P1 | Approve moving `GTPL-Testing/lander` into the real org. | All of the work so far is in the testing org only. |
| P1 | Push the 90 hotfire `.tdms` files' LFS objects to the real `Testing` repo. | They are missing on the real org's server (404). A good copy exists in `GTPL-Testing/Testing` and in the local archive. |
| P1 | Remove the old repos that were folded into this one or into `aiaa-research` (already done in the testing org; backups in `_archive/gtpl-testing-consolidation-2026-12-20`). | The org goes from 22 repos to 6. |
| P2 | Point the training site's GitHub Pages and its exercise links at the new repo. | They still point at the old `training` and `control` repos. |
