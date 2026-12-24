# Monarch (full-scale hybrid lander)

The team's 1000 N N2O / paraffin hybrid lander, about 80 kg wet. Goals: 10 s tethered hover, then an
untethered 10 m powered descent, then a 50 m hop.

| Path | What it is |
|---|---|
| [`vehicle.toml`](vehicle.toml) | Masses, inertia, thrust range, Isp, gimbal limit and lever arm. The source for the flight software, MPC, guidance and simulator. |
| [`hardware.toml`](hardware.toml) | Wiring and calibration of the servos and valves, sensor mounting, site constants. Nothing is recorded yet, so it is a commented template. |
| [`flight-software/`](flight-software) | `Lander`: the flight software for the Jetson (state machine, estimator, guidance thread, MPC, RCS, MCAP logging, ground link). Flies in the simulator. Drivers for the VN-300, servos and valves exist but have not touched hardware; the pressure transducers have none. |
| [`propulsion/`](propulsion) | Engine design: the `gtpl_prop` Python package (CEA, engine sizing, nozzle heat flux, relief sizing, injector), scripts, MATLAB, Fluent setups, P&ID, design literature. |
| [`export.toml`](export.toml) | What `tools/export_vehicle.py monarch` bundles. |

Shared pieces Monarch uses: `gnc/control/MPC` (controller), `gnc/guidance` (`planner_f` for
descents, LCvx for ascent), `gnc/navigation/estimation` (estimator), `sim/` (6-DOF plant with sloshing and feed system),
`ground/` (ground station, and the engine test stand in `ground/stand` and `ground/crates/gs-stand`).
Hotfire data is in the `Testing` repo.

Before the next hotfire or flight, read `ACTION_ITEMS.md` at the repo root.
