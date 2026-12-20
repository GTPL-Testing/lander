# legacy/control

Archived control prototypes moved out of `gnc/control/`. Nothing here is built or tested.
The live controller is the Rust MPC crate in `gnc/control/MPC` (see `gnc/control/README.md`).

| Path | What it was | Notes |
|------|-------------|-------|
| `Controllers/LQR.py` | Python LQR class | Review found several bugs (duplicate `__init__` shadows the first, so the default constructor does not exist). Not used anywhere. |
| `TVC/` | Early TVC path planning and dynamics (MATLAB, C++, Python) | Superseded by the MPC. |
| `ReactionControlSystem/` | RCS stabilisation studies (MATLAB) | Studies only. |
| `RCS/rust`, `RCS/matlab` | Stand-alone RCS controller crate (`rcs`) and MATLAB prototype | Nothing depended on the crate. The canonical RCS controller is `flight/lander/src/algorithms/rcs.rs`. |
| `LQR-codegen/calculateA`, `calculateB` | MATLAB Coder output of the LQR Jacobians | Generated code. The integrated C++ loop (`legacy/ControlLoop`, `legacy/monoprop-firmware`) carries its own copies, including `calculateABF`. The design scripts that generate it stay in `gnc/control/LQR/`. |
| `MPC-python/` | Python NMPC prototype (`nonlinear_mpc.py`, `rocketdynamics.py`, `rocketdynamics_plus.py`) | Still used by the training exercises: `training/controls/exercises/_repo.py` finds it here. Keep the file names stable or update that locator. |
