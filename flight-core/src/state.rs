use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, Serialize, Deserialize, Default)]
pub struct ImuData {
    pub accel_mps2: [f32; 3],
    pub gyro_rps: [f32; 3],
    pub mag_ut: [f32; 3],
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, Default)]
pub struct SensorData {
    pub timestamp_s: f32,
    pub imu_data: Option<ImuData>,
    // Local position in meters in the monoprop navigation frame.
    pub gps_data: Option<[f32; 3]>,
    pub gps_velocity_mps: Option<[f32; 3]>,
    pub lidar_range_m: Option<f32>,
    pub uwb_data: Option<[f32; 3]>,
    pub chamber_pressure_pa: Option<f32>,
    pub tank_pressure_pa: Option<f32>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum FlightPhase {
    #[default]
    Standby,
    Armed,
    Ascent,
    Hover,
    Descent,
    Landed,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct VehicleState {
    pub position_m: [f32; 3],
    pub velocity_mps: [f32; 3],
    pub attitude_quat: [f32; 4],
    pub angular_velocity_rps: [f32; 3],
    pub mass_kg: f32,
    pub dry_mass_kg: f32,
}

impl Default for VehicleState {
    fn default() -> Self {
        Self {
            position_m: [0.0; 3],
            velocity_mps: [0.0; 3],
            attitude_quat: [1.0, 0.0, 0.0, 0.0],
            angular_velocity_rps: [0.0; 3],
            mass_kg: 0.7,
            dry_mass_kg: 0.55,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ActuatorCommand {
    pub thrust_norm: f32,
    pub gimbal_rad: [f32; 2],
    pub body_rate_cmd_rps: [f32; 3],
}

impl Default for ActuatorCommand {
    fn default() -> Self {
        Self {
            thrust_norm: 0.0,
            gimbal_rad: [0.0; 2],
            body_rate_cmd_rps: [0.0; 3],
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ControlLoopState {
    pub last_sensor_update_s: f32,
    pub last_navigation_update_s: f32,
    pub last_guidance_update_s: f32,
    pub last_control_update_s: f32,
    pub last_position_update_s: f32,
    pub start_time_s: f32,
    pub vehicle_state: VehicleState,
    pub flight_terminated: bool,
    pub flight_phase: FlightPhase,
    pub link_ok: bool,
    pub last_command: ActuatorCommand,
    pub last_command_update_s: f32,
}

impl Default for ControlLoopState {
    fn default() -> Self {
        Self {
            last_sensor_update_s: 0.0,
            last_navigation_update_s: 0.0,
            last_guidance_update_s: 0.0,
            last_control_update_s: 0.0,
            last_position_update_s: 0.0,
            start_time_s: 0.0,
            vehicle_state: VehicleState::default(),
            flight_terminated: false,
            flight_phase: FlightPhase::Standby,
            link_ok: false,
            last_command: ActuatorCommand::default(),
            last_command_update_s: 0.0,
        }
    }
}
