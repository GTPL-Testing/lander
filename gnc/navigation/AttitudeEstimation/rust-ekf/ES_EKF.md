# Error-State Extended Kalman Filter (ES-EKF)

This document describes the Error-State EKF (also called the Multiplicative EKF, MEKF)
implemented in `src/es_ekf/` and the rocket INS model in
`src/models/full_state_esekf.rs`. It covers the theory, the math, how the code maps
to that math, how to run it, and the current limitations / roadmap.

The old Euler-angle EKF that used to live next to it has been removed; see the [README](README.md).

> **See also:** `src/bare_es_ekf/` is a no-heap version of this filter (fixed-size matrices, no `std`) that
> covers most of the limitations and roadmap below: physical Q from IMU noise densities, magnetometer yaw
> aid, Joseph form and symmetrising, chi-squared gating, the covariance reset, the exact attitude transition,
> static alignment (TRIAD), configurable noise, and a simulated-flight system test with ground truth. See the
> README's *Bare ES-EKF template* section.

---

## 1. Why an error-state filter?

The standard EKF stores attitude as three Euler angles, which has two problems:

- **Singularities (gimbal lock)**: Euler kinematics contain `tan(theta)` and
  `1/cos(theta)`, which blow up at `theta = +/-90deg`.
- **Quaternions cannot be added**: a quaternion has 4 numbers but only 3 degrees of
  freedom (the unit-norm constraint removes one). Putting a quaternion directly in the
  EKF state and doing `x + K*y` breaks unit-norm, and the 4x4 attitude covariance
  becomes singular.

The ES-EKF splits the state into two pieces:

- **Nominal state** `x` (16D): `[p, v, q, a_b, w_b]`. Integrated at high rate straight
  from the IMU. Carries the full nonlinear quaternion. Has no covariance of its own.
- **Error state** `dx` (15D): `[dp, dv, dtheta, da_b, dw_b]`. The small deviation of the
  true state from the nominal. The Kalman filter runs on the error state. Attitude
  error `dtheta` is a **3-DOF rotation vector** (minimal, no singularity, always small),
  which is why `P` is 15x15 rather than 16x16.

The true state is `x_true = x_nominal (+) dx`, where for the quaternion the "(+)" is a
**multiplicative** correction `q_true = q_nom (x) dq`, with `dq ~= [1, 0.5*dtheta]`.

```mermaid
flowchart LR
    IMU["IMU accel+gyro (high rate)"] --> Nom["Nominal state x (16D)<br/>full nonlinear quaternion"]
    Nom --> Prop["Propagate error covariance<br/>P = F P Fᵀ + Q (15x15)"]
    GPS["GPS measurement (low rate)"] --> Upd["Error update:<br/>y = z - h(x), K = PHᵀS⁻¹<br/>dx = K y"]
    Prop --> Upd
    Upd --> Inj["Inject dx into x<br/>quaternion: q (x) dq<br/>reset dx to 0"]
    Inj --> Nom
```

---

## 2. State layout

| Block        | Nominal `x` (16D) | Error `dx` (15D) |
|--------------|-------------------|------------------|
| Position     | `0..3`            | `0..3`           |
| Velocity     | `3..6`            | `3..6`           |
| Attitude     | quaternion `6..10` (w,x,y,z) | `dtheta` `6..9` |
| Accel bias   | `10..13`          | `9..12`          |
| Gyro bias    | `13..16`          | `12..15`         |

The quaternion occupies 4 slots in the nominal state but only 3 (`dtheta`) in the error
state. `inject_error` maps the 15D error back onto the 16D nominal (see below).

---

## 3. The math and its code mapping

The filter lives in [`src/es_ekf/filter.rs`](src/es_ekf/filter.rs); the model in
[`src/models/full_state_esekf.rs`](src/models/full_state_esekf.rs).

### 3.1 Predict (fast IMU loop) — `predict(imu, dt)`

1. **Nominal propagation** (`nominal_prediction`), Z-up world frame:

   ```
   a_body  = a_measured - a_bias
   w_body  = w_measured - w_bias
   a_world = R(q) * a_body - g          , g = [0, 0, 9.81]
   p_next  = p + v*dt + 0.5*a_world*dt^2
   v_next  = v + a_world*dt
   q_next  = q (x) dq(w_body*dt)         (exact axis-angle integration)
   ```

2. **Error-covariance propagation**: `P = F P Fᵀ + Q`, with the 15x15 error-state
   transition Jacobian `F = I + A*dt` (Sola convention, `R` = body->world). Nonzero
   off-identity blocks (`error_transition_jacobian`):

   ```
   F[dp,     dv]     =  I * dt
   F[dv,     dtheta] = -R * skew(a_body) * dt
   F[dv,     da_b]   = -R * dt
   F[dtheta, dtheta] =  I - skew(w_body) * dt
   F[dtheta, dw_b]   = -I * dt
   ```

   The mean error is not propagated: it stays 0 because the nominal absorbs it.

### 3.2 Update (slow loop) — `update(z, R)` / `update_with` / `update_gated`

```
y   = z - h(x_nom)                    # innovation
S   = H P Hᵀ + R                      # innovation covariance, factored S = L Lᵀ (Cholesky)
NIS = yᵀ S⁻¹ y                        # optional chi-square gate (update_gated)
K   = P Hᵀ S⁻¹                        # computed as (S⁻¹ H P)ᵀ with the Cholesky solve
dx  = K y                             # ERROR estimate (not a new state)
P   = (I - K H) P (I - K H)ᵀ + K R Kᵀ  # Joseph form
```

`H` is the Jacobian of `h` **with respect to the error state**; for GPS position it is
`[I3 | 0]` (3x15). If the Cholesky factorization of `S` fails (S not positive definite:
a zero or negative R with an uninformative H, or a corrupted P) the update returns
`UpdateOutcome::RejectedSingular` and leaves the state and `P` untouched. Non-finite
measurements return `RejectedNonFinite`, gated outliers `RejectedGate { nis }`.

### 3.3 Inject + reset — `inject_error(x_nom, dx)` and `reset_jacobian`

```
p, v, biases : added directly
q_corrected  = q_nom (x) dq,  dq = normalize([1, 0.5*dtheta])
P            = G P Gᵀ,  G = blockdiag(I, I, I - [dtheta/2]x, I, I)
P            = (P + Pᵀ) / 2
```

After injection the error state is reset to 0 (the nominal now contains it). Because the
attitude correction is local, the attitude error after the reset is expressed in the
corrected frame, so the covariance is rotated with the reset Jacobian `G` (Sola sec. 7.2).
`ESEKFModel::reset_jacobian` returns `G`; the default (`None`) is identity, `RocketState`
returns the attitude block above.

---

## 4. Usage

`RocketESEKF` is the convenience alias for
`ErrorStateKalmanFilter<RocketState>`.

```rust
use rust_ekf::{RocketESEKF, RocketState};
use ndarray::{array, Array1, Array2};

// Nominal state (16D): [p, v, q(w,x,y,z), a_bias, w_bias]. Identity quaternion.
let mut initial_state = Array1::<f64>::zeros(16);
initial_state[6] = 1.0; // qw

let initial_p = RocketState::initial_covariance(); // error covariance P (15x15)
let q         = RocketState::process_noise(dt);    // discrete process noise Q for this IMU dt

let mut ekf = RocketESEKF::new(initial_state, initial_p, q, RocketState);

// Fast loop: integrate the IMU every step.
let imu = [ax, ay, az, gx, gy, gz]; // accel (m/s^2), gyro (rad/s)
ekf.predict(&imu, dt);

// Slow loop: fuse a GPS position fix when available.
let gps = array![px, py, pz];
let r   = Array2::<f64>::eye(3) * 1.0;   // GPS measurement noise
ekf.update(&gps, &r);

// Read results.
let x = &ekf.nominal_state;               // 16D
let (px, py, pz) = (x[0], x[1], x[2]);
let (qw, qx, qy, qz) = (x[6], x[7], x[8], x[9]);
```

A runnable smoke test lives at [`src/testing/esekf_test.rs`](src/testing/esekf_test.rs)
(binary `esekf_test`). It drives the fast loop from the IMU columns of
`flight_data.csv` and injects a synthetic GPS position on a slow cadence. It only proves
the code path is stable (finite, no panic) — the CSV has no real position data, so the
numeric trajectory is not meaningful.

```bash
cargo run --bin esekf_test
```

---

## 5. Status and limitations

Done (and covered by unit tests in `src/models/full_state_esekf.rs` and `src/es_ekf/tests.rs`):

- Physical process noise from the VN-200 datasheet (`RocketState::process_noise(dt)`,
  constants in `src/constants.rs`) and bounded initial covariance
  (`RocketState::initial_covariance()`).
- Magnetometer yaw aid (`mag_prediction` / `mag_jacobian`) and barometric height
  (`baro_prediction` / `baro_jacobian`) through `update_with`.
- Joseph-form update, symmetrized P, reset Jacobian, Cholesky solve, skip on non-PD `S`.
- NaN/Inf rejection on IMU and measurements; optional chi-square gate (`update_gated`).
- F and every H checked against finite differences; quaternion norm; exact P symmetry and
  PSD; static-attitude convergence; replay of `src/testing/flight_data.csv` against its
  reference attitude.

Still open:

- `F` uses first-order discretization (`I - skew(w)*dt` instead of `exp(-[w]x*dt)`);
  fine at 100-300 Hz, approximate at high spin rates.
- GPS antenna assumed at the IMU origin (`TODO(lever-arm)` in `full_state_esekf.rs`).
  The canonical `Estimation` crate has `update_gps_offset` for this.
- No GPS-velocity update, no static alignment / bias initialization routine (the
  `bare_es_ekf` and `Estimation` filters have TRIAD alignment).
- Gravity and frame (`Z-up`, `g = 9.81`) are hardcoded; `RocketState` is not configurable.
- `flight_data.csv` has no position truth, so position accuracy is not evaluated.

---

## 6. References

- [Joan Sola, "Quaternion kinematics for the error-state Kalman filter"](https://arxiv.org/abs/1711.02508)
- [Wikipedia: Extended Kalman Filter](https://en.wikipedia.org/wiki/Extended_Kalman_filter)
