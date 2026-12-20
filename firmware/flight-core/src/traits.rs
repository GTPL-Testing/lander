use crate::state::{ActuatorCommand, FlightPhase, SensorData, VehicleState};

pub trait Navigator {
    fn update(
        &mut self,
        sensor_data: &SensorData,
        dt_s: f32,
        in_prelaunch: bool,
    ) -> Option<VehicleState>;

    fn get_state_vector(&self) -> Option<[f32; 16]> {
        None
    }

    /// True only after startup alignment has produced a usable estimate.
    fn is_ready(&self) -> bool;

    fn reset(&mut self) {}
}

pub trait GuidancePlanner {
    fn update(&mut self, _state: &VehicleState, _phase: FlightPhase, _now_us: u64) {}
}

pub trait Controller {
    fn update(&mut self, state: &VehicleState, phase: FlightPhase, dt_s: f32) -> ActuatorCommand;
    fn set_flight_phase(&mut self, _phase: FlightPhase) {}
}
