use ndarray::{Array1, Array2};
use std::any::Any;
use nalgebra::{UnitQuaternion, Vector3};
use crate::mcap_logger::{MeasurementLog, MpcLog, NavigationLog};
use crate::state::{FlightPhase, SensorData, VehicleState};
pub use trajectory::{Planner, PoseNode, Trajectory};

pub trait Navigator: Any {
    fn update(&mut self, sensor_data: &SensorData, dt: f64, in_prelaunch: bool) -> Option<VehicleState>;
    fn get_state_vector(&self) -> Option<Array1<f64>>;
    /// Replace the estimate and uncertainty, clearing any update history.
    fn inject_state(&mut self, initial_nominal: Array1<f64>, initial_p: Array2<f64>, q: Array2<f64>);
    /// Replace the estimate and uncertainty with a pad alignment, keeping the update history: IMU
    /// samples and fixes already used stay used. `nominal` and `p` as in `inject_state`.
    fn align(&mut self, nominal: Array1<f64>, p: Array2<f64>);
    /// True when the estimate is not being propagated with fresh IMU data. Blocks arming.
    fn is_degraded(&self) -> bool {
        false
    }
    /// For the recording: the filter's biases and uncertainty. None if there is nothing to tell.
    fn log(&self) -> Option<NavigationLog> {
        None
    }
    /// For the recording: hands out the measurements the last `update` was offered, each once.
    fn take_measurements(&mut self) -> Vec<MeasurementLog> {
        Vec::new()
    }
}

/// The state and limits a guidance planner plans from.
#[derive(Debug, Clone)]
pub struct GuidanceInput {
    /// Time of this state [s].
    pub time: f64,
    pub phase: FlightPhase,
    /// Counts phase changes: planners that keep a plan between calls start over when it changes.
    pub phase_id: u32,
    pub position: [f64; 3],
    pub velocity: [f64; 3],
    pub attitude: UnitQuaternion<f64>,
    /// Body rates [rad/s].
    pub angular_velocity: Vector3<f64>,
    pub mass_kg: f64,
    pub dry_mass_kg: f64,
    pub target: [f64; 3],
    pub max_velocity_m_s: f64,
}

pub trait GuidancePlanner: Any {
    /// Plan from `input`. A synchronous planner answers at once; `AsyncGuidance` solves on a worker
    /// thread and answers `Pending` until the result is in.
    fn plan(&mut self, input: &GuidanceInput) -> GuidanceOutcome;
}

/// Result of `GuidancePlanner::plan`.
#[derive(Debug, Clone)]
pub enum GuidanceOutcome {
    /// A trajectory that starts at the state from time `planned_at`.
    Ready { trajectory: Trajectory, planned_at: f64 },
    /// The planner has nothing better than the trajectory it returned last: keep flying it.
    Unchanged,
    /// Nothing yet, ask again at the next control update: a solve is running, or the planner wants
    /// the state from then.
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
    /// For the recording: fill in what the last solve reported (status, times, prediction, weights).
    fn describe_solve(&self, _log: &mut MpcLog) {}
    fn as_any_mut(&mut self) -> &mut dyn Any;
}

// Module declarations
pub mod alignment;
pub mod navigator;
pub mod guidance;
pub mod landing;
pub mod trajectory;
pub mod control;
pub mod rcs;
