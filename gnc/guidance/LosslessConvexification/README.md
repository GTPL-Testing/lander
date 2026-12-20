# Lossless Convexification

3DOF powered-descent guidance by lossless convexification (Acikmese and Ploen 2007; Blackmore et
al. 2010): a fuel-optimal landing trajectory from a single second-order cone program per time of
flight, solved with Clarabel.

## Layout

```
LosslessConvexification/
├── rust_lossless/                 # Canonical solver crate, used by vehicles/monarch/flight-software and sim/
│   └── src/
│       ├── lossless.rs            # LosslessSolver, TrajectoryResult, SolveStatus, unit tests
│       ├── lib.rs                 # Re-exports lossless::*
│       └── main.rs                # Runs one solve on the full-scale vehicle, writes generated/trajectory.csv
├── lossless_compare/              # ZOH vs Chebyshev (CGL) comparison study
│   ├── src/chebyshev_lossless.rs  # Chebyshev pseudospectral solver (and its unit tests)
│   ├── src/main.rs                # Comparison runner; writes under output/ (git-ignored)
│   ├── src/bin/test_chebyshev.rs  # Chebyshev smoke test
│   ├── src/bin/sweep_soft_corridor.rs
│   ├── fixtures/                  # trajectory_*_truth*.csv baselines read by the runner
│   └── scripts/                   # Comparison, plotting and inspect_rust_lossless*.py scripts
└── python_imp/                    # Original cvxpy prototype
    ├── lossless.py                # Python lossless solver (coarse search, then fine solve)
    ├── lossless_hover_estimator.py  # Propellant used by a hover
    ├── parse_trajectory.py        # Total impulse of a trajectory_data.csv
    └── lossless_venv.sh           # Creates a venv with the packages these scripts need
```

Generated outputs (`rust_lossless/generated/`, `lossless_compare/output/`, figures, run
directories) are git-ignored; see `.gitignore`.

## `rust_lossless`

The canonical implementation. Build a solver with struct-update syntax so new fields keep their
defaults, then call `solve()`:

```rust
use rust_lossless::{LosslessSolver, SolveStatus};

let vehicle = vehicle::VehicleParams::full_scale();
let mut solver = LosslessSolver {
    landing_point: [0.0, 0.0, 0.0],
    initial_position: [10.0, 20.0, 50.0],
    initial_velocity: [0.0, 0.0, -2.0],
    max_velocity: 15.0,
    coarse_delta_t: 0.5,
    fine_delta_t: 0.1,
    coarse_line_search_delta_t: 0.5,
    fine_line_search_delta_t: 0.1,
    timeout: 1.0,                      // seconds for the whole solve
    ..LosslessSolver::from_vehicle(&vehicle)
};
let run = solver.solve();
match run.status {
    SolveStatus::Converged => { let traj = run.trajectory.unwrap(); /* ... */ }
    other => eprintln!("guidance failed: {other:?}"),
}
```

`solve()` searches the number of coarse steps upward from a lower bound on the time of flight
until the SOCP is feasible, then re-solves at `fine_delta_t`, trying up to `fine_search_attempts`
step counts. `SolveRunResult::status` says what happened; `trajectory` is `Some` only when the
fine pass converged (`coarse_trajectory` holds the coarse solution).

### Formulation

Variables per step: position `r`, velocity `v`, log mass `w = ln m`, thrust acceleration `u = T/m`
and its slack `sigma`.

| Constraint | Form |
|---|---|
| Dynamics (exact zero-order hold) | `r+ = r + dt v + dt^2/2 (u + g)`, `v+ = v + dt (u + g)`, `w+ = w - alpha dt sigma` |
| Relaxation | `‖u‖ ≤ sigma` |
| Thrust bounds | `mu1 [1 - dz + dz^2/2] ≤ sigma ≤ mu2 [1 - dz]`, `dz = w - z0(t)`, `z0 = ln(max(m0 - alpha rho2 t, m_dry))` |
| Log-mass box | `ln(m0 - alpha rho2 t) ≤ w ≤ ln(m0 - alpha rho1 t)`, `w_N ≥ ln m_dry` |
| Pointing | `d · u ≥ sigma cos(tvc_range_rad)` |
| Speed | `‖v_k‖ ≤ max_velocity` for every node after the first |
| Glide slope (optional) | see below |
| Terminal lateral tube (optional) | `‖xy_k - xy_pad‖ ≤ radius` for the last `terminal_lateral_hard_tube_time_s` near a grounded endpoint |

Objective: minimise `sum sigma_k dt` (fuel).

### Glide slope

`glide_slope` is an **elevation angle above the horizontal**, in radians (clamped to 0..89°). With
`use_bottom_glide_slope` every interior node satisfies

```text
z_k - z_b >= tan(glide_slope) * ‖[x_k - x_b, y_k - y_b]‖
```

where `b` is the lower endpoint (the landing pad for a descent, the launch pad for a climb). `0`
only forbids going below that endpoint; larger angles force a steeper approach.
`use_top_glide_slope` adds the mirror-image cone hanging from the upper endpoint. When that
endpoint is the initial state and the vehicle is still climbing, the apex is lifted by the height
it must still gain, so replans with upward velocity stay feasible. Both cones are off by default
and are not applied at the endpoints, which are pinned anyway.

### Running

```sh
cargo test -p rust_lossless          # unit tests
cargo run -p rust_lossless           # writes rust_lossless/generated/trajectory.csv
python3 lossless_compare/scripts/inspect_rust_lossless.py rust_lossless/generated/trajectory.csv
```

## `lossless_compare`

See [lossless_compare/README.md](lossless_compare/README.md).

## `python_imp`

The original cvxpy prototype. It still uses forward-Euler dynamics and the ball pointing
constraint, so it no longer matches `rust_lossless` exactly. Edit the parameters in the
`__main__` block, then from `python_imp/`:

```sh
./lossless_venv.sh && source venv/bin/activate
python3 lossless.py                  # writes trajectory_data.csv and PNG plots
python3 parse_trajectory.py          # total impulse of that trajectory
python3 lossless_hover_estimator.py  # propellant used by a hover (edit the constants at the top)
```
