use ndarray::{Array1, Array2};
use std::any::Any;
use crate::state::{SensorData, VehicleState};

pub trait Navigator: Any {
    fn update(&mut self, sensor_data: &SensorData, dt: f64, in_prelaunch: bool) -> Option<VehicleState>;
    fn get_state_vector(&self) -> Option<Array1<f64>>;
    /// Replace the estimate and uncertainty, clearing any update history.
    fn inject_state(&mut self, initial_nominal: Array1<f64>, initial_p: Array2<f64>, q: Array2<f64>);
    /// True when the estimate is not being propagated with fresh IMU data. Blocks arming.
    fn is_degraded(&self) -> bool {
        false
    }
}

pub trait GuidancePlanner: Any {
    fn solve(
        &mut self,
        current_position: [f64; 3],
        current_velocity: [f64; 3],
        target_position: [f64; 3],
        propellant_mass: f64,
    ) -> Option<rust_lossless::TrajectoryResult>;
    
    fn configure(&mut self, _max_velocity: f64, _lower_thrust_bound: f64, _dry_mass: f64) {}

    /// Plan from the state at `now`. The default solves synchronously; `AsyncGuidance` solves on a
    /// worker thread, answers `Pending` until a result is ready, and reports the time of the state
    /// the result was planned from, which is where the reference trajectory starts.
    fn plan(
        &mut self,
        current_position: [f64; 3],
        current_velocity: [f64; 3],
        target_position: [f64; 3],
        propellant_mass: f64,
        now: f64,
    ) -> GuidanceOutcome {
        match self.solve(current_position, current_velocity, target_position, propellant_mass) {
            Some(trajectory) => GuidanceOutcome::Ready { trajectory, planned_at: now, target: target_position },
            None => GuidanceOutcome::Failed,
        }
    }
}

/// Result of `GuidancePlanner::plan`.
#[derive(Debug, Clone)]
pub enum GuidanceOutcome {
    /// A trajectory to `target` that starts at the state from time `planned_at`.
    Ready { trajectory: rust_lossless::TrajectoryResult, planned_at: f64, target: [f64; 3] },
    /// A solve is running; nothing new yet.
    Pending,
    /// The solve finished without a trajectory.
    Failed,
}

pub trait Controller: Any {
    fn update(
        &mut self,
        current_state: &Array1<f64>,
        reference_trajectory: &[Array1<f64>],
        uref_trajectory: &[Array1<f64>],
        warm_start: &[Array1<f64>],
        mass: f64,
    ) -> Result<Vec<Array1<f64>>, String>;
    
    fn get_horizon_steps(&self) -> usize;
    fn get_time_step(&self) -> f64;
    fn set_flight_phase(&mut self, _phase: crate::state::FlightPhase) {}
    fn as_any_mut(&mut self) -> &mut dyn Any;
}

// Module declarations
pub mod navigator;
pub mod guidance;
pub mod control;
pub mod rcs;
