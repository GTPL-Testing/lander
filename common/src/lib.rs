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

#[derive(Debug, Clone, Copy, Serialize, Deserialize, Default)]
pub struct LegacyDroneTelemetry {
    pub timestamp_us: u64,
    pub orientation: [f32; 4],
    pub position: [f32; 3],
    pub velocity: [f32; 3],
    pub angular_vel: [f32; 3],
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct LegacyGroundCommand {
    pub seq_id: u32,
    pub thrust_seq: [f32; 10],
    pub gimbal_theta_seq: [f32; 10],
    pub gimbal_phi_seq: [f32; 10],
}

impl Default for LegacyGroundCommand {
    fn default() -> Self {
        Self {
            seq_id: 0,
            thrust_seq: [0.0; 10],
            gimbal_theta_seq: [0.0; 10],
            gimbal_phi_seq: [0.0; 10],
        }
    }
}

impl LegacyGroundCommand {
    pub fn first_actuator_command(&self) -> ActuatorCommand {
        ActuatorCommand {
            thrust_norm: self.thrust_seq[0],
            gimbal_rad: [self.gimbal_theta_seq[0], self.gimbal_phi_seq[0]],
            body_rate_cmd_rps: [0.0; 3],
        }
    }
}

impl TelemetryFrame {
    pub fn as_legacy(&self) -> LegacyDroneTelemetry {
        LegacyDroneTelemetry {
            timestamp_us: (self.sensor_data.timestamp_s * 1.0e6) as u64,
            orientation: [
                self.vehicle_state.attitude_quat[1],
                self.vehicle_state.attitude_quat[2],
                self.vehicle_state.attitude_quat[3],
                self.vehicle_state.attitude_quat[0],
            ],
            position: self.vehicle_state.position_m,
            velocity: self.vehicle_state.velocity_mps,
            angular_vel: self.vehicle_state.angular_velocity_rps,
        }
    }
}
