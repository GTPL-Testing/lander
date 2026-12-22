//! `--export <file.json>`: a flight as one JSON file for the 3D viewer in `sim/viewer`. The papers'
//! simulations write the same format (see `sim/viewer/README.md`).
//!
//! World frame: x, y level, z up, ground at 0. Body +z is the nose. Everything here is the plant's
//! true state, not the flight computer's estimate.

use nalgebra::{UnitQuaternion, Vector3};
use serde::Serialize;

/// Time between rows [s]. The viewer interpolates.
const ROW_S: f64 = 0.04;

#[derive(Serialize)]
pub struct Replay {
    pub format: u32,
    pub vehicle: &'static str,
    /// The command that repeats the flight.
    pub source: String,
    /// Height of the center of mass above the feet [m].
    pub com_height: f64,
    pub thrust_min: f64,
    pub thrust_max: f64,
    pub gimbal_deg: f64,
    pub target: [f64; 2],
    pub tracks: Vec<Track>,
}

/// One vehicle's flight. Vectors are flattened: `p` is x, y, z, x, y, z, ...
#[derive(Serialize, Default)]
pub struct Track {
    pub name: String,
    pub t: Vec<f64>,
    /// Center of mass [m].
    pub p: Vec<f64>,
    pub v: Vec<f64>,
    /// Body to world, x, y, z, w.
    pub q: Vec<f64>,
    /// Thrust in the body frame [N].
    pub f: Vec<f64>,
    pub m: Vec<f64>,
    /// Wind, level components only [m/s].
    pub wind: Vec<f64>,
    pub phases: Vec<(f64, String)>,
    /// Paths the guidance planned: when, and the center-of-mass points.
    pub plans: Vec<(f64, Vec<f64>)>,
    pub result: Outcome,
    #[serde(skip)]
    next_row: f64,
}

#[derive(Serialize, Default)]
pub struct Outcome {
    pub ok: bool,
    pub text: String,
    pub miss_m: f64,
    pub speed_mps: f64,
    pub tilt_deg: f64,
}

pub struct Row {
    pub t: f64,
    pub position: Vector3<f64>,
    pub velocity: Vector3<f64>,
    pub attitude: UnitQuaternion<f64>,
    pub thrust_body: Vector3<f64>,
    pub mass: f64,
    pub wind: Vector3<f64>,
}

fn round(value: f64, decimals: i32) -> f64 {
    let scale = 10f64.powi(decimals);
    (value * scale).round() / scale
}

impl Track {
    pub fn new(name: &str) -> Self {
        Self { name: name.into(), ..Self::default() }
    }

    /// Keeps the row if one is due. Call it every tick; `last` keeps the final state whatever its time.
    pub fn push(&mut self, row: &Row, phase: &str, last: bool) {
        if self.phases.last().is_none_or(|(_, name)| name != phase) {
            self.phases.push((round(row.t, 3), phase.into()));
        }
        if self.t.last().is_some_and(|&t| row.t <= t + 1e-6) || (!last && row.t < self.next_row - 1e-9) {
            return;
        }
        self.next_row = row.t + ROW_S;
        self.t.push(round(row.t, 3));
        self.p.extend(row.position.iter().map(|v| round(*v, 4)));
        self.v.extend(row.velocity.iter().map(|v| round(*v, 3)));
        self.q.extend(row.attitude.coords.iter().map(|v| round(*v, 5)));
        self.f.extend(row.thrust_body.iter().map(|v| round(*v, 2)));
        self.m.push(round(row.mass, 3));
        self.wind.extend([round(row.wind.x, 2), round(row.wind.y, 2)]);
    }

    pub fn push_plan(&mut self, t: f64, points: &[[f64; 3]]) {
        self.plans.push((round(t, 3), points.iter().flatten().map(|v| round(*v, 3)).collect()));
    }
}

pub fn write(path: &str, replay: &Replay) -> std::io::Result<()> {
    std::fs::write(path, serde_json::to_string(replay)?)?;
    println!("Flight written to {path}");
    Ok(())
}
