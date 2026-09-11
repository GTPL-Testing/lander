#![no_std]

use serde::{Deserialize, Serialize};

pub const CONTROL_HORIZON: usize = 8;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum FlightMode {
    #[default]
    Boot,
    Safe,
    Armed,
    Flight,
    Land,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ImuSample {
    pub timestamp_us: u64,
    pub accel_mps2: [f32; 3],
    pub gyro_rps: [f32; 3],
}

impl Default for ImuSample {
    fn default() -> Self {
        Self {
            timestamp_us: 0,
            accel_mps2: [0.0, 0.0, 9.80665],
            gyro_rps: [0.0; 3],
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, Default)]
pub struct GpsSample {
    pub timestamp_us: u64,
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    pub altitude_m: f32,
    pub ground_speed_ned_mps: [f32; 3],
    pub fix_valid: bool,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, Default)]
pub struct NavState {
    pub position_m: [f32; 3],
    pub velocity_mps: [f32; 3],
    pub attitude_rpy_rad: [f32; 3],
    pub angular_rate_rps: [f32; 3],
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, Default)]
pub struct TelemetryFrame {
    pub sequence: u32,
    pub mode: FlightMode,
    pub gps_fix: bool,
    pub link_ok: bool,
    pub imu: ImuSample,
    pub nav: NavState,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ControlCommand {
    pub sequence: u32,
    pub mode: FlightMode,
    pub thrust_norm: f32,
    pub gimbal_rad: [f32; 2],
    pub body_rate_cmd_rps: [f32; 3],
    pub horizon_thrust_norm: [f32; CONTROL_HORIZON],
}

impl Default for ControlCommand {
    fn default() -> Self {
        Self {
            sequence: 0,
            mode: FlightMode::Safe,
            thrust_norm: 0.0,
            gimbal_rad: [0.0; 2],
            body_rate_cmd_rps: [0.0; 3],
            horizon_thrust_norm: [0.0; CONTROL_HORIZON],
        }
    }
}
