use crate::state::{ActuatorCommand, FlightPhase, SensorData, VehicleState};

pub trait Navigator {
    fn update(
        &mut self,
        sensor_data: &SensorData,
        dt_s: f32,
        in_prelaunch: bool,
    ) -> Option<VehicleState>;
}

pub trait GuidancePlanner {
    fn update(&mut self, _state: &VehicleState, _phase: FlightPhase, _now_s: f32) {}
}

pub trait Controller {
    fn update(&mut self, state: &VehicleState, phase: FlightPhase, dt_s: f32) -> ActuatorCommand;
}
