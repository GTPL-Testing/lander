#![no_std]

use serde::{Deserialize, Serialize};

mod esc_test;
pub mod wire;
pub use esc_test::{EscTestPhase, EscTestTelemetry};

pub use monoprop_flight_core::state::{
    ActuatorCommand, ControlLoopState, ControlMode, DEFAULT_MPC_STEP_DT_US, FlightError,
    FlightLimits, FlightPhase, ImuData, JOG_TIMEOUT_US, JogSetpoint, MAX_TVC_GIMBAL_DEG,
    MAX_TVC_GIMBAL_RAD, MPC_HORIZON_STEPS, MissionMode, MpcCommandSequence, SensorData,
    TerminationReason, VehicleState,
};

/// Operator commands. Append new variants only: postcard encodes the index.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TextCommand {
    Ready,
    Arm,
    Disarm,
    Launch,
    Hover,
    Land,
    Abort,
    Kill,
    MissionStandard,
    MissionTetheredHover,
    // Append variants to preserve existing Postcard command discriminants.
    ResetEkf,
    /// Clear a latched termination (abort, kill or a safety trip) and return
    /// to Standby. Nothing else clears the latch.
    ResetTermination,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, Default)]
pub struct TelemetryFrame {
    pub sequence: u32,
    pub phase: FlightPhase,
    pub link_ok: bool,
    pub sensor_data: SensorData,
    pub vehicle_state: VehicleState,
    pub actuator_command: ActuatorCommand,
}

/// Single-step ground control command.
///
/// `sequence` must strictly increase between accepted commands (replays and
/// reordered packets are dropped). `target_phase` is the phase the sender
/// believes the vehicle is in; it never changes the phase (use a
/// `TextCommand`), and the command is dropped when it does not match.
/// `actuator_command.thrust_norm` is normalized collective throttle in `[0, 1]`.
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

impl ControlCommand {
    /// Finite values and throttle in the one wire unit (normalized `[0, 1]`).
    /// Out-of-range throttle is rejected, not rescaled. Gimbal angles are
    /// radians and are limited to the TVC disk by the vehicle.
    pub fn is_valid(&self) -> bool {
        self.actuator_command.is_finite() && self.actuator_command.thrust_in_range()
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
    pub thrust_seq: [f32; MPC_HORIZON_STEPS],
    pub gimbal_theta_seq: [f32; MPC_HORIZON_STEPS],
    pub gimbal_phi_seq: [f32; MPC_HORIZON_STEPS],
}

impl Default for LegacyGroundCommand {
    fn default() -> Self {
        Self {
            seq_id: 0,
            thrust_seq: [0.0; MPC_HORIZON_STEPS],
            gimbal_theta_seq: [0.0; MPC_HORIZON_STEPS],
            gimbal_phi_seq: [0.0; MPC_HORIZON_STEPS],
        }
    }
}

impl LegacyGroundCommand {
    /// Finite values and every throttle step normalized to `[0, 1]`.
    pub fn is_valid(&self) -> bool {
        self.thrust_seq.iter().all(|v| (0.0..=1.0).contains(v))
            && self.gimbal_theta_seq.iter().all(|v| v.is_finite())
            && self.gimbal_phi_seq.iter().all(|v| v.is_finite())
    }

    pub fn first_actuator_command(&self) -> ActuatorCommand {
        ActuatorCommand {
            thrust_norm: self.thrust_seq[0],
            gimbal_rad: [self.gimbal_theta_seq[0], self.gimbal_phi_seq[0]],
            body_rate_cmd_rps: [0.0; 3],
        }
    }

    pub fn to_mpc_sequence(&self, received_at_us: u64, step_dt_us: u64) -> MpcCommandSequence {
        MpcCommandSequence::horizon(
            self.seq_id,
            received_at_us,
            if step_dt_us > 0 {
                step_dt_us
            } else {
                DEFAULT_MPC_STEP_DT_US
            },
            self.thrust_seq,
            self.gimbal_theta_seq,
            self.gimbal_phi_seq,
        )
    }

    pub fn to_default_mpc_sequence(&self, received_at_us: u64) -> MpcCommandSequence {
        self.to_mpc_sequence(received_at_us, DEFAULT_MPC_STEP_DT_US)
    }
}

impl TelemetryFrame {
    pub fn as_legacy(&self) -> LegacyDroneTelemetry {
        LegacyDroneTelemetry {
            timestamp_us: self.sensor_data.timestamp_us,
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn legacy_ground_command_to_mpc_sequence() {
        let mut cmd = LegacyGroundCommand {
            seq_id: 7,
            thrust_seq: [0.5; MPC_HORIZON_STEPS],
            gimbal_theta_seq: [0.05; MPC_HORIZON_STEPS],
            gimbal_phi_seq: [-0.05; MPC_HORIZON_STEPS],
        };
        cmd.thrust_seq[4] = 0.75;
        assert!(cmd.is_valid());

        let seq = cmd.to_default_mpc_sequence(2_000_000);
        let (idx, act) = seq.command_at(2_420_000);
        assert_eq!(idx, 4);
        assert!((act.thrust_norm - 0.75).abs() < 1.0e-6);
        assert!((act.gimbal_rad[0] - 0.05).abs() < 1.0e-6);
        assert!((act.gimbal_rad[1] + 0.05).abs() < 1.0e-6);
    }

    #[test]
    fn telemetry_frame_as_legacy_quaternion_order() {
        let mut frame = TelemetryFrame::default();
        frame.sensor_data.timestamp_us = 1_500_000;
        // VehicleState stores [w, x, y, z]; LegacyDroneTelemetry expects [qx, qy, qz, qw]
        frame.vehicle_state.attitude_quat = [1.0, 0.1, 0.2, 0.3];

        let legacy = frame.as_legacy();
        assert_eq!(legacy.timestamp_us, 1_500_000);
        assert_eq!(legacy.orientation, [0.1, 0.2, 0.3, 1.0]);
    }
}
