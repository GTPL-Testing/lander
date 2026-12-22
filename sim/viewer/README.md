# viewer: flights in 3D

One HTML page that replays simulated flights with a model of each vehicle: play, scrub, orbit the camera, and
read height, speed, tilt and thrust. three.js loads from a CDN, so it needs a network connection and nothing installed.

```sh
cd sim/viewer
python3 build.py flights/scenes.json -o /tmp/flights.html && open /tmp/flights.html
```

`flights/` holds one flight of each vehicle. The command that made each one is in its `source` field and on the
page. To show a new flight, run the sim with `--export` and list the file in a `scenes.json`:

```sh
cd sim/RocketSimulation/rust_rocket_sim
cargo run --release -- --headless --wind --seed 22 --duration 90 --export ../../viewer/flights/monarch.json
cargo run --release -- --headless --plant monoprop --wind --seed 1 --export ../../viewer/flights/monoprop.json
```

`build.py` takes several `scenes.json` files. The papers' flights are in `lossless-navigation/simulations/` in the
`aiaa-research` repository and use the same page. After a change to `viewer.html`, rebuild the page committed there.

## Scenes

Each entry has the flight's `file`, an `id` (the `#id` in the address), a `name`, a `text` and `notes`. For several
vehicles in one scene there are also `lanes` (meters to move each one aside so they don't overlap), `ghosts` (which
ones cannot really be flown), `colors`, `untagged`, `look` (camera direction) and `width`.

## Flight format

Meters, seconds, newtons, kilograms. World z is up and the ground is at 0. Body z is the nose.

| Field | Contents |
|---|---|
| `format` | 1 |
| `vehicle` | `monarch` or `monoprop`: which model to draw |
| `com_height` | Center of mass above the feet |
| `thrust_min`, `thrust_max`, `gimbal_deg` | Limits |
| `target` | Landing point, x and y |
| `tracks[]` | One per vehicle: `name`, times `t`, and flattened rows `p` (center of mass), `v`, `q` (body to world, x y z w), `f` (thrust in the body frame), `m`, `wind` (x y) |
| `tracks[].phases` | `[time, name]` |
| `tracks[].plans` | `[time it took effect, points]` for each guidance plan |
| `tracks[].result` | `ok`, `text`, `miss_m`, `speed_mps`, `tilt_deg` at touchdown |

The simulator writes it in `rust_rocket_sim/src/replay.rs`; the papers in `solver/scripts/export_replays.py`.
