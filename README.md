# lander

GT Propulsive Landers vehicle monorepo (work in progress).

## Building the host Rust code

All host-side Rust (GN&C libraries, sim, flight software, ground tools, `vehicle`) is one Cargo
workspace rooted at `Cargo.toml`, with a single `Cargo.lock`:

```sh
cargo build --workspace --all-targets
cargo test --workspace
```

`ndarray-linalg` uses the system OpenBLAS, so install it first:

- macOS: `brew install openblas` (the build finds the Homebrew keg on its own)
- Ubuntu/Debian: `sudo apt install libopenblas-dev pkg-config libfontconfig1-dev libfreetype6-dev`
  (fontconfig and freetype are for `plotters`, used by MPC)

`firmware/` is a separate embedded workspace with its own `rust-toolchain.toml` and
`.cargo/config.toml`; build it from that directory as described in `firmware/README.md`.
`legacy/` is archived and not built, except `legacy/Monoprop/Common`, which
`flight/ground-control` still uses.

Vehicle parameters live in `vehicle/full-scale.toml` and `vehicle/monoprop.toml` and are exposed
by the `vehicle` crate (`vehicle::full_scale()`, `vehicle::monoprop()`).

CI (`.github/workflows/`): `rust-host` builds and tests this workspace, `rust-embedded` checks and
builds `firmware/`, and `web` builds `ground/web`. Each runs only when its paths change.
