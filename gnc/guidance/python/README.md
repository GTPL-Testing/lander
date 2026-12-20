# Python reference planners (`gtpl_guidance`)

Reference implementations of the newer landing-guidance planners. They are the specification for a
future Rust port (see [`../PORTING.md`](../PORTING.md)); nothing in flight software or the sim calls
them today.

## Source

Copied without history from
[`GTPL-Testing/lossless-navigation-paper`](https://github.com/GTPL-Testing/lossless-navigation-paper),
directory `solver/`, at commit `64ed3dd43f14ab99c2a9d6bdd46572cea69d594d` (2026-11-10). The design
write-ups, proofs, benchmark results and run scripts stay in that repository
(`LANDING-ALGORITHM.md`, `solver/README.md`, `solver/RESULTS*.md`, `solver/PORTING.md`,
`solver/scripts/`). Fix bugs there first, or note here where this copy diverges.

No source changes were needed: the tests import `gtpl_guidance` from this directory through the
`sys.path` line at the top of each test file.

## Contents

| Module | What it is |
|---|---|
| `landing.py` | `LandingGuidance`: the recommended entry point (planner F plus the time-of-flight search) |
| `fcg.py`, `flat.py`, `flatcert.py` | Planner F: one convex program on the flat output (centre of percussion), its B-spline machinery and certificate |
| `aacg.py` | Planner B: attitude-aware convex guidance (sequence of SOCPs) |
| `scvx6dof.py` | Baseline S: standard 6DOF successive convexification |
| `certify.py` | A-posteriori certificates for planner B and the 3DOF baseline |
| `lcvx3dof.py` | 3DOF lossless-convexification baselines, including a re-implementation of the old `rust_lossless` |
| `attitude.py`, `dynamics.py`, `rotations.py`, `params.py` | Shared models and helpers |
| `guidance.py`, `sim6dof.py`, `reference_nlp.py` | Receding-horizon wrappers, 6DOF closed-loop simulator, IPOPT reference |

The task named `aacg.py`, `flat.py`, `landing.py`, `scvx6dof.py` and `certify.py`; the rest of the
package is copied because those modules and their tests import it.

## Running the tests

Needs Python 3.10+ with `numpy`, `scipy`, `cvxpy` (with Clarabel), `casadi` and `pytest`:

```sh
cd gnc/guidance/python
python3 -m venv .venv && .venv/bin/pip install numpy scipy cvxpy clarabel casadi pytest
OMP_NUM_THREADS=1 .venv/bin/python -m pytest -q
```

27 tests, about 50 s on an M-series Mac (`slow` marks the closed-loop and NLP tests; deselect with
`-m "not slow"`).
