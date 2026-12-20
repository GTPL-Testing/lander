# Python reference planners (`gtpl_guidance`)

Reference implementations of the landing-guidance planners developed in the lossless-navigation
research. **Planner F** (`landing.py`, `fcg.py`, `flat.py`) is the intended flight guidance
algorithm for the lander; see [LANDING-ALGORITHM.md](LANDING-ALGORITHM.md). Nothing in flight
software or the sim calls this code yet: the flight code still uses `rust_lossless` as interim
guidance. The Rust port of planner F is [`../planner_f`](../planner_f); this package stays as its
reference (oracle) implementation.

## Source

Copied without history from
the `lossless-navigation-paper` repo (now the `lossless-navigation/` folder of [`aiaa-research`](https://github.com/GTPL-Testing/aiaa-research)),
branch `main`, at commit
`c9e0f41a2a1f3e6bcfcc51b0dd45d58d5605d46e` (2026-12-20; earlier copy was
`claude/project-thread-vefwjk@1c5e06b`):

| Here | Upstream |
|---|---|
| `gtpl_guidance/` (whole package) | `solver/gtpl_guidance/` |
| `tests/`, `pytest.ini` | `solver/tests/`, `solver/pytest.ini` |
| `scripts/example_landing.py`, `scripts/run_mc_flat.py` | `solver/scripts/` |
| `scripts/run_montecarlo.py` | `solver/scripts/` (imported by `run_mc_flat.py`) |
| `LANDING-ALGORITHM.md` | `LANDING-ALGORITHM.md` |
| `PORTING.md` | `solver/PORTING.md` |
| `HANDOFF.md` | `HANDOFF.md` |

The source files are unmodified. Relative links in `LANDING-ALGORITHM.md` and `PORTING.md` point
into the upstream repository layout (`math/`, `paper/`, `AUDIT-2026-11.md`, `solver/...`); follow
them there. Proofs, benchmark results (`solver/RESULTS*.md`) and the other run scripts stay
upstream. Fix bugs upstream first, or note here where this copy diverges.

## Contents

| Module | What it is |
|---|---|
| `landing.py` | `LandingGuidance`: the entry point of the landing algorithm (planner F plus the time-of-flight search) |
| `fcg.py`, `flat.py`, `flatcert.py` | Planner F: one convex program on the flat output (centre of percussion), its B-spline machinery and certificate |
| `fuelbound.py` | Certified fuel lower bound used to rate planner F |
| `aacg.py` | Planner B: attitude-aware convex guidance (sequence of SOCPs) |
| `scvx6dof.py` | Baseline S: standard 6DOF successive convexification |
| `certify.py` | A-posteriori certificates for planner B and the 3DOF baseline |
| `lcvx3dof.py` | 3DOF lossless-convexification baselines (a re-implementation of the old `rust_lossless`) |
| `attitude.py`, `dynamics.py`, `rotations.py`, `params.py` | Shared models and helpers |
| `guidance.py`, `sim6dof.py`, `reference_nlp.py` | Receding-horizon wrappers, 6DOF closed-loop simulator, IPOPT reference |

## Running

Needs Python 3.10+ with `numpy`, `scipy`, `cvxpy`, `clarabel`, `casadi` and `pytest`. With
[uv](https://docs.astral.sh/uv/):

```sh
cd gnc/guidance/python
uv venv -p 3.12 .venv && VIRTUAL_ENV=.venv uv pip install numpy scipy cvxpy clarabel casadi pytest
OMP_NUM_THREADS=1 .venv/bin/python -m pytest -q          # add -m "not slow" to skip closed-loop/NLP tests
OMP_NUM_THREADS=1 .venv/bin/python scripts/example_landing.py
```

`scripts/run_mc_flat.py` and `run_montecarlo.py` write JSON under `results/` (git-ignored).
