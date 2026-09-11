#![no_std]

use serde::{Deserialize, Serialize};

pub use monoprop_flight_core::state::{
    ActuatorCommand, ControlLoopState, FlightPhase, ImuData, SensorData, VehicleState,
};

#[derive(Debug, Clone, Copy, Serialize, Deserialize, Default)]
pub struct TelemetryFrame {
    pub sequence: u32,
    pub phase: FlightPhase,
    pub link_ok: bool,
    pub sensor_data: SensorData,
    pub vehicle_state: VehicleState,
    pub actuator_command: ActuatorCommand,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ControlCommand {
    pub sequence: u32,
    pub target_phase: FlightPhase,
    pub actuator_command: ActuatorCommand,
}

impl Default for ControlCommand {
    fn default() -> Self {
        Self {
            sequence: 0,
            target_phase: FlightPhase::Standby,
            actuator_command: ActuatorCommand::default(),
        }
    }
}
