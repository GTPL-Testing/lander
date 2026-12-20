//! Planner F: the GTPL landing guidance (Rust port of `gnc/guidance/python/gtpl_guidance`,
//! `landing.py`, `fcg.py`, `flat.py`, `flatcert.py`, `guidance.PlannerF`).
//!
//! The planner plans the path of the centre of percussion y = r + eps b (b the body axis,
//! eps = J_t / (m L)). In y the pure-TVC vehicle is a point whose acceleration is along its body
//! axis, so the dynamics are linear and a quintic spline for y (16 spans, 63 coefficients) is chosen
//! by ONE second-order cone program per replan: no initial guess, no iteration. Attitude, body rate,
//! gimbal and throttle follow in closed form (the flat map). Every plan that passes the program and
//! the dense limit check is flyable within the planning limits at every instant (Theorem F,
//! upstream `math/10-landing-proof.md`).
//!

// Index loops mirror the Python reference row by row.
#![allow(clippy::needless_range_loop)]

pub mod config;
pub mod flat;
pub mod spline;

pub use config::{PlannerConfig, PlanningLimits, VehicleModel};
pub use flat::FlatTrajectory;
