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
//! ```no_run
//! use nalgebra::Vector3;
//! use planner_f::{LandingGuidance, PlannerConfig, VehicleState};
//!
//! let mut guide = LandingGuidance::new(Vector3::new(0.0, 0.0, 1.5), PlannerConfig::default());
//! let x = VehicleState {
//!     position: Vector3::new(10.0, 20.0, 50.0),
//!     velocity: Vector3::new(0.0, 0.0, -3.0),
//!     attitude: [1.0, 0.0, 0.0, 0.0],
//!     body_rate: Vector3::zeros(),
//!     mass: 79.0,
//! };
//! guide.update(0.0, &x, None).expect("a landing exists");
//! let r = guide.reference(0.5).expect("plan accepted");
//! println!("{:?} {}", r.position, r.throttle_n);
//! ```

// Index loops mirror the Python reference row by row.
#![allow(clippy::needless_range_loop)]

pub mod config;
pub mod flat;
pub mod landing;
pub mod limits;
pub mod socp;
pub mod spline;

pub use config::{PlannerConfig, PlanningLimits, VehicleModel};
pub use flat::FlatTrajectory;
pub use landing::{
    bisect_min_tf, fallback_sequence, gimbal_dir, ActivePlan, Actuators, GuidanceError,
    LandingGuidance, PlanStatus, Reference, ReplanInfo, VehicleState,
};
pub use limits::{check_limits, Checks, LimitReport};
pub use socp::{Fcg, InitialState, SolveOutcome};
