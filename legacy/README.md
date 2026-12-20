# legacy

Archived code kept for reference. Nothing here is built by either Cargo workspace (`legacy` is in
the root `Cargo.toml`'s `exclude`) and nothing live depends on it. Do not start new work here.

| Path | What it was | Replaced by |
|---|---|---|
| `navigation/rust-ekf` | Heap-based Rust ES-EKF the Lander used to navigate with | `gnc/navigation/estimation` |
| `navigation/AttitudeEstimation` | C++, Python and Java attitude filter prototypes | `gnc/navigation/estimation` |
| `Monoprop/` | Original MonopropUAV `Common` and `Drone` crates | `firmware/` and `flight/ground-control` |
| `ControlLoop/` | Early flight-software control loop | `flight/lander` |
| `control/` | Old control prototypes | `gnc/control/MPC` |
| `sim/` | Python and MATLAB dynamics models and sample runs | `sim/RocketSimulation/rust_rocket_sim` |
| `monoprop-firmware/` | First monoprop firmware | `firmware/` |

The full history of every file is still in git, so a folder here can be deleted once nobody needs
to read it.
