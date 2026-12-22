# Handoff: porting planner F into the GTPL vehicle repos

For the Claude (or person) who will move the landing algorithm out of this research repository and into the flight
and simulation code. Everything named here lives in this repository on GitHub
(`Propulsive-Landers-GT/lossless-navigation-paper`). Until PR 10 merges, read the branch `claude/project-thread-vefwjk`;
after that, read `main`.

## What the algorithm is

Planner F is landing guidance for our single-gimbal lander. It plans the path of the **centre of percussion**,
y = r + ε b, about 0.54 m above the CG on the body axis. That point moves like a point mass whose thrust is locked to the
body axis, so the dynamics are linear in y. A quintic spline for y, 16 spans and 63 coefficients, is chosen by **one
second-order cone program per replan**: no initial guess, no iteration, no trust region. Attitude, body rate, gimbal
angle and throttle then follow from y by closed-form formulas (the flat map). Every feasible plan is flyable within the
planning limits at every instant (Theorem F). It is sound but not complete: it sometimes refuses a landing that exists.
Plain-language summary: `LANDING-ALGORITHM.md`. Proof: `math/10-landing-proof.md`.

It is **not** lossless convexification. That is proved impossible for this vehicle (`FINAL-REPORT.md`). Don't
describe it as LCvx.

## File map (`solver/gtpl_guidance/`)

| File | What it is |
|---|---|
| `landing.py` | **Entry point**, `LandingGuidance`. Picks the time of flight, replans, gives references. |
| `fcg.py` | The convex program (`FCG.solve`, `FCG.plan`). This is what has to be ported. |
| `flat.py` | Spline basis and the flat map (curve to attitude, rate, gimbal, throttle, mass). |
| `guidance.py` | `PlannerF` (the replan loop and fallbacks) and `bisect_min_tf`. |
| `flatcert.py` | `check_limits` and `certify_F`. The per-plan check every plan must pass before it is flown. |
| `params.py` | Vehicle constants and planning limits. |
| `fuelbound.py` | Offline only. Certified fuel and flight-time lower bounds, and the envelope certificate. Not needed on the vehicle. |
| `sim6dof.py`, `dynamics.py`, `rotations.py` | Python rigid-body simulator and helpers used by the tests and Monte Carlo. |

## Entry point

```python
from gtpl_guidance.landing import LandingGuidance
guide = LandingGuidance(target=[0, 0, 1.5])        # pad position of the CG when standing (m, world, +z up)
guide.update(t, x, actuators=(gimbal_theta, gimbal_phi, thrust))   # up to 10 Hz
ref = guide.reference(t)                            # every control tick
```

- **Inputs.** `x = [r(3), v(3), q(4) scalar-first body-to-world, body rate(3) rad/s, mass kg]`, SI units, world +z up,
  body +z along the thrust axis. `actuators` gives the current gimbal deflection (rad) and thrust (N), so each plan starts
  from where the gimbal is.
- **Outputs** (dict): `position`, `velocity`, `body_axis`, `body_axis_rate`, `throttle` (N), `gimbal_angle` (rad),
  `thrust_world`, `mass`, `time_to_go`. The tracking controller should follow the full reference: attitude, rate and
  gimbal feed-forward. The current flight MPC tracks thrust magnitude only (`context/vehicle.md`).
- **Fallbacks.** If a solve is infeasible or fails `check_limits`: drop the arrive-in-hover condition, then add 0.25,
  0.5 or 1.0 s, then keep the previous plan (`guidance.PlannerF`).
- **Cost.** 15 to 25 ms per SOCP in Python with Clarabel on an Apple M5; the worst replan, with every fallback tried, took
  0.22 s. Rust layout and sizes: `solver/PORTING.md` §6.

## Vehicle parameters (`params.py`, from `context/vehicle.md`)

80 kg wet, 55.88 kg dry, Isp 180 s (guidance value), thrust 400 to 1000 N physical and **440 to 920 N planning**,
gimbal ±15° per axis physical and **10° planning**, tilt limit 20°, J_t = 25.1 kg m², L = 0.580 m (gimbal pivot to CG),
ε = J_t/(m L) = 0.54 m, glide slope 10°. (Corrected 2026-12-21. The `params.py` in this folder still has 63.6 kg m² and 0.589 m, because the
Rust port's parity tests are built on it. The flight configuration reads the corrected values from `vehicles/monarch/vehicle.toml`.) The gaps between planning and physical limits are left for the tracking loop and
must not be removed.

## Settings that must stay at their defaults

The guarantee holds only for the shipped program (independent check, PR 11, `numerics/independent-check/THEOREM-F.md`):

- `FCG(..., centre_gimbal_at_td=True)` (default). `False` drops the centred-gimbal touchdown condition.
- `FCG.solve(..., soft_terminal=False)` (default). `True` turns the landing position into a penalty.
- Theorem F is for exactly feasible points. Clarabel's tolerance (about 1e-6) is absorbed by the planning margins.
  `FCG.solve` currently also accepts `optimal_inaccurate`. In the port, either refuse that status or run `check_limits` on
  every plan before it is flown (the Python loop already does the latter).
- Slew rates are not part of the guarantee. They are checked per plan. If the real gimbal is slower than 100°/s, turn on
  `FCG(slew=True)` and re-run the Monte Carlo.

## What is guaranteed, and where it stops

- **Per plan (Theorem F).** Starts from the measured state and gimbal deflection, lands at rest, upright, not
  rotating, gimbal centred, with throttle, gimbal and tilt inside the planning limits at every instant, and fuel at most
  the program's bound. Assumes ε constant: in the sim mass table it rises 3 to 4 % over a landing and 21 % until the
  oxidizer is gone. **Measure ε from real mass properties before flight.**
- **Over the 50 m hop descent envelope** (`solver/RESULTS-FLAT.md` §10). For every hand-over state 40 to 60 m up, up to
  20 m off the pad, up to 3 m/s across and 6 m/s down (upright, not rotating, at 80 and 77 kg), F has a flyable plan,
  at most 1.1 to 2.1 s longer than the shortest possible landing. Not covered: masses in between, initial tilt, rate or
  gimbal deflection; re-run `scripts/certify_envelope.py` with the real hand-over window.
- **Fuel.** Within 0.50 % of a certified lower bound for any flight on the eight benchmark descents (`RESULTS-FLAT.md` §1).
- **Not covered at all.** Altitude floor and glide slope between sample points, actuator lag, wind, estimation error,
  aerodynamics, jet damping. These are tested only in the Python Monte Carlo; nothing has run in `rust_rocket_sim` or on
  hardware.
- **Short pad hops** (about 4 s, under 4 m across) are where F is visibly incomplete: it refused 5 of the 9 reachable
  targets in the test grid. That is not part of the 50 m hop's descent.

## How to run the tests

```bash
cd solver
uv venv --python 3.12 .venv && uv pip install --python .venv/bin/python numpy scipy cvxpy clarabel ecos casadi matplotlib pytest
OMP_NUM_THREADS=1 .venv/bin/python -m pytest -q            # 36 tests, about 2 minutes
OMP_NUM_THREADS=1 .venv/bin/python scripts/example_landing.py
```

Any port should reproduce `example_landing.py`: about 8.19 s time of flight, a 3.7 kg plan, and a closed-loop
touchdown of about 0.3 cm. Then re-run the Monte Carlo (`scripts/run_mc_flat.py`) in the new simulator.

## Relevant pull requests

- **PR 10** (this branch): certified fuel and flight-time bounds, the envelope proof, paper updates, and this file.
- **PR 11** (`claude/project-thread-aju8vp`): the independent check of Theorem F. All six lemmas hold. It adds
  `test_initial_gimbal_deflection_is_matched`.

## Before it flies (from `LANDING-ALGORITHM.md` §8)

1. Measure ε at full, half and empty propellant.
2. Port the SOCP to Rust with the cone types `rust_lossless` already uses (`solver/PORTING.md` §6).
3. Feed the tracker the full reference.
4. Fix the flight MPC's vehicle model, which overstates angular authority by about 4.6 times.
5. Check the real gimbal slew rate.
6. Run everything in `rust_rocket_sim`.
