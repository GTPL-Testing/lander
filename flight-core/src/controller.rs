use crate::state::{ActuatorCommand, FlightPhase, VehicleState};
use crate::traits::Controller;

// Safety-only fallback. The monoprop flight computer expects actuator commands
// from the ESP32 link, so this controller intentionally outputs zeros unless a
// future onboard fallback policy replaces it.
#[derive(Debug, Clone, Copy)]
pub struct SafetyController;

impl Controller for SafetyController {
    fn update(&mut self, _state: &VehicleState, phase: FlightPhase, _dt_s: f32) -> ActuatorCommand {
        match phase {
            FlightPhase::Standby
            | FlightPhase::Ready
            | FlightPhase::Armed
            | FlightPhase::Ascent
            | FlightPhase::Hover
            | FlightPhase::Descent
            | FlightPhase::Landed => ActuatorCommand::default(),
        }
    }
}
