# legacy/navigation

Archived attitude- and state-estimation prototypes, moved out of `gnc/navigation/` so the live
navigation library only contains code that is built, tested and flown. Nothing here is built by
the workspace (`legacy/` is excluded in the root `Cargo.toml`) and nothing in `flight/`, `sim/`
or `ground/` uses it. The live estimator is the `Estimation` crate in
[`gnc/navigation/estimation`](../../gnc/navigation/estimation);
see [`gnc/navigation/README.md`](../../gnc/navigation/README.md).

| Path | What it is |
|------|------------|
| `rust-ekf/` | The heap-based (`ndarray`) Rust ES-EKF the Lander navigator used before it moved to `Estimation`. Retired, not a workspace member. |
| `AttitudeEstimation/` | C++ (Matrix/Vector/Quaternion/mathhelper, EKF boilerplate, Madgwick, Fourati), Python (complementary, Madgwick, Mahony, Euler EKFs and their `*_runner.py` drivers), Java/Python test-bench data generators, the input CSVs those scripts read, and their write-ups (`README.md`, `*.md`) |
| `AttitudeEstimation/ekf/` | Sympy-based Python EKF prototype |
| `SensorSimulation/` | Python scripts that generate synthetic at-rest IMU and lidar data, a stationary EKF test, and `imu_at_rest.csv` (synthetic, not a hardware capture) |
| `docs/` | The original Sensing & Controls README |

Generated outputs (`*_output.csv`, `fourati_error*.csv`, `ekf/predictions.csv`) were deleted;
rerun the scripts to regenerate them. The scripts open their inputs by relative path, so run
them from the directory they live in.

## Known bugs (found in review, not fixed)

Do not revive any of this without fixing these first. They are why the code was archived rather
than repaired; the Rust ES-EKF replaces all of it.

- **The C++ does not compile.** `Matrix.cpp`, `Vector.cpp`, `Quaternion.cpp`, `mathhelper.cpp`,
  `MatrixTester.cpp` and `ExtendedKalmanFilterGeneral.cpp` all fail `c++ -std=c++17
  -fsyntax-only`: `Matrix.h`, `Vector.h` and `Quaternion.h` include each other in a cycle, so
  each sees the others' types undeclared. (`Fouratis.cpp` and `Madgwick.cpp` are standalone and
  do parse.)
- **`Quaternion::inverse` is wrong.** It returns `conj(q) / |q|`; the inverse is
  `conj(q) / |q|^2`. Only correct for unit quaternions by accident, and `rotate` relies on it.
- **`Madgwick.cpp` deletes stack objects.** `delete &x` on local `std::vector`s, `double`s and
  members is undefined behaviour (typically a crash on the first update).
- **Wrong magnetic reference field.** `Fouratis.cpp` uses a horizontal-only reference
  `{5e-5, 0, 0}` (no dip, and not the field the simulator generates), and `Madgwick.cpp` builds
  the reference as `b = [0, |h|, 0, h_z]`, taking the norm of all three components instead of the
  horizontal part `sqrt(h_x^2 + h_y^2)` (`madgwick.py` gets this part right). The field the simulator and
  the live filter use is `rust_ekf::constants::MAG_FIELD_WORLD`.
- **`complementary.py` roll is wrong.** Roll is computed as `atan2(a_y, a_x)`; it should be
  `atan2(a_y, a_z)`. The filter also blends Euler angles linearly, which breaks near +/-180 deg.
- **`mahony.py` is not a Mahony filter.** The "attitude" is a 3-vector that is crossed with the
  normalized accelerometer and magnetometer readings and renormalized; it is not a rotation, so
  the output has no physical meaning.
