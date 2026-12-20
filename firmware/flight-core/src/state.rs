use serde::{Deserialize, Serialize};

pub const MPC_HORIZON_STEPS: usize = 10;
pub const DEFAULT_MPC_STEP_DT_US: u64 = 100_000;
/// Maximum polar radius in the two gimbal-angle command coordinates.
pub const MAX_TVC_GIMBAL_DEG: f32 = 15.0;
pub const MAX_TVC_GIMBAL_RAD: f32 = MAX_TVC_GIMBAL_DEG * core::f32::consts::PI / 180.0;
pub const JOG_TIMEOUT_US: u64 = 500_000;
/// Five nominal 100 Hz periods without a fresh IMU sample terminates active flight.
pub const IMU_TIMEOUT_US: u64 = crate::config::CONFIG.imu_stale_timeout_us;

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
pub struct ImuData {
    pub accel_mps2: [f32; 3],
    pub gyro_rps: [f32; 3],
    pub mag_ut: [f32; 3],
}

impl ImuData {
    pub fn is_finite(&self) -> bool {
        self.accel_mps2.iter().all(|v| v.is_finite())
            && self.gyro_rps.iter().all(|v| v.is_finite())
            && self.mag_ut.iter().all(|v| v.is_finite())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
pub struct SensorData {
    /// Monotonic microseconds from the hardware clock, before sensor acquisition.
    pub timestamp_us: u64,
    /// A newly acquired IMU sample for this tick; None on no data or read failure.
    pub imu_data: Option<ImuData>,
    // Local position in meters in the monoprop navigation frame.
    pub gps_data: Option<[f32; 3]>,
    pub gps_velocity_mps: Option<[f32; 3]>,
    pub lidar_range_m: Option<f32>,
    pub chamber_pressure_pa: Option<f32>,
    pub tank_pressure_pa: Option<f32>,
}

impl SensorData {
    pub fn has_position_measurement(&self) -> bool {
        self.gps_data.is_some() || self.lidar_range_m.is_some()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum FlightPhase {
    #[default]
    Standby,
    Ready,
    Armed,
    Ascent,
    Hover,
    Descent,
    Landed,
}

impl FlightPhase {
    pub const fn is_flying(self) -> bool {
        matches!(self, Self::Ascent | Self::Hover | Self::Descent)
    }

    pub const fn is_prelaunch(self) -> bool {
        matches!(self, Self::Standby | Self::Ready | Self::Armed)
    }
}

/// Vehicle mission profile selected prior to `launch`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum MissionMode {
    /// Regular mission profile: `Ascent -> Hover -> Descent -> Landed`.
    #[default]
    Standard,
    /// Hover-only mission profile for tethered hover testing (`Armed -> Hover` on `launch`).
    TetheredHover,
}

/// `Jog` permits TVC checkout in Ready and TVC/motor checkout in Armed.
/// Any phase transition forces `Auto` and clears the jog setpoint.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum ControlMode {
    #[default]
    Auto,
    Jog,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TerminationReason {
    OperatorAbort,
    MissingImu,
    PositionTimeout,
    ExcessiveTilt,
    /// Ground commands stopped in flight and the onboard fallback ran out of time.
    LinkTimeout,
    /// Operator `kill`. Like every termination it latches until an explicit reset.
    OperatorKill,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum FlightError {
    FlightTerminated,
    InvalidPhaseTransition { from: FlightPhase, to: FlightPhase },
    InvalidControlMode,
    NonFiniteInput,
    InvalidLimits,
    NavigationNotReady,
    /// The mission needs an altitude source accurate enough for automatic
    /// hover/landing transitions, and none is enabled (see `FlightCore::height_source_ok`).
    NoHeightSource,
    /// A command value is finite but outside its documented unit range.
    InputOutOfRange,
    /// The link-loss fallback owns the vehicle until it lands or terminates.
    LinkLossActive,
    /// `reset_termination` was requested but nothing is latched.
    NotTerminated,
}

/// Operator-tunable flight safety and mission parameters for the Monoprop vehicle.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct FlightLimits {
    pub hover_altitude_m: f32,
    pub land_altitude_m: f32,
    pub hover_duration_s: f32,
    pub max_tilt_deg: f32,
    pub position_denial_descent_s: f32,
    pub position_denial_terminate_s: f32,
    /// Link-loss fallback: throttle held, as a fraction of the throttle at loss.
    pub link_loss_descent_throttle_fraction: f32,
    /// Link-loss fallback: seconds to ramp from the loss throttle to the held fraction.
    pub link_loss_ramp_s: f32,
    /// Link-loss fallback: seconds after loss when the motors are cut (`LinkTimeout`).
    pub link_loss_terminate_s: f32,
}

impl Default for FlightLimits {
    fn default() -> Self {
        Self {
            hover_altitude_m: 1.0,
            land_altitude_m: 0.07,
            hover_duration_s: 10.0,
            max_tilt_deg: 30.0,
            position_denial_descent_s: 5.0,
            position_denial_terminate_s: 15.0,
            link_loss_descent_throttle_fraction: crate::config::CONFIG
                .link_loss_descent_throttle_fraction
                as f32,
            link_loss_ramp_s: crate::config::CONFIG.link_loss_ramp_s as f32,
            link_loss_terminate_s: crate::config::CONFIG.link_loss_terminate_s as f32,
        }
    }
}

impl FlightLimits {
    pub fn validate(&self) -> Result<(), FlightError> {
        let in_range = |v: f32, min: f32, max: f32| v.is_finite() && v >= min && v <= max;
        if !in_range(self.hover_altitude_m, 0.1, 200.0)
            || !in_range(self.land_altitude_m, 0.0, self.hover_altitude_m)
            || !in_range(self.hover_duration_s, 0.0, 600.0)
            || !in_range(self.max_tilt_deg, 5.0, 75.0)
            || !in_range(self.position_denial_descent_s, 0.5, 60.0)
            || !in_range(
                self.position_denial_terminate_s,
                self.position_denial_descent_s,
                120.0,
            )
            || !in_range(self.link_loss_descent_throttle_fraction, 0.0, 1.0)
            || !in_range(self.link_loss_ramp_s, 0.0, 30.0)
            || !in_range(self.link_loss_terminate_s, self.link_loss_ramp_s, 60.0)
        {
            return Err(FlightError::InvalidLimits);
        }
        Ok(())
    }
}

/// Ground jog setpoint for Ready/Armed checkout, clamped to physical limits.
/// Ignored once older than `JOG_TIMEOUT_US` (deadman timer).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct JogSetpoint {
    pub gimbal_rad: [f32; 2],
    pub thrust_norm: f32,
    pub differential_norm: f32,
    pub timestamp_us: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct VehicleState {
    pub position_m: [f32; 3],
    pub velocity_mps: [f32; 3],
    /// Unit quaternion in `[qw, qx, qy, qz]` order.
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
            mass_kg: crate::config::CONFIG.vehicle_mass_kg as f32,
            dry_mass_kg: crate::config::CONFIG.vehicle_dry_mass_kg as f32,
        }
    }
}

impl VehicleState {
    /// Body +Z axis (thrust axis) expressed in world coordinates.
    pub fn body_z_world(&self) -> [f32; 3] {
        let [qw, qx, qy, qz] = normalize_quat(self.attitude_quat);
        [
            2.0 * (qx * qz + qw * qy),
            2.0 * (qy * qz - qw * qx),
            1.0 - 2.0 * (qx * qx + qy * qy),
        ]
    }

    /// Cosine of the angle between body +Z (thrust axis) and world +Z.
    pub fn cos_tilt_from_vertical(&self) -> f32 {
        self.body_z_world()[2].clamp(-1.0, 1.0)
    }

    /// True 3D tilt angle between body +Z and world +Z in radians.
    pub fn tilt_from_vertical_rad(&self) -> f32 {
        libm::acosf(self.cos_tilt_from_vertical())
    }

    /// Euclidean speed in m/s.
    pub fn speed_mps(&self) -> f32 {
        let [vx, vy, vz] = self.velocity_mps;
        libm::sqrtf(vx * vx + vy * vy + vz * vz)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ActuatorCommand {
    /// Collective normalized throttle in `[0.0, 1.0]`.
    pub thrust_norm: f32,
    /// TVC angles `[theta_x_rad, phi_y_rad]`; their vector magnitude is limited to 15 deg.
    pub gimbal_rad: [f32; 2],
    /// Optional body-rate command or differential yaw/roll mixing input `[wx, wy, wz]` in rad/s.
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

impl ActuatorCommand {
    /// The single wire unit for throttle: normalized collective in `[0.0, 1.0]`.
    /// Commands outside this range are rejected, never rescaled.
    pub fn thrust_in_range(&self) -> bool {
        (0.0..=1.0).contains(&self.thrust_norm)
    }

    pub fn is_finite(&self) -> bool {
        self.thrust_norm.is_finite()
            && self.gimbal_rad[0].is_finite()
            && self.gimbal_rad[1].is_finite()
            && self.body_rate_cmd_rps.iter().all(|v| v.is_finite())
    }

    pub fn clamped(&self, max_gimbal_rad: f32) -> Self {
        let limit = if max_gimbal_rad.is_finite() && max_gimbal_rad >= 0.0 {
            max_gimbal_rad
        } else {
            MAX_TVC_GIMBAL_RAD
        };
        Self {
            thrust_norm: self.thrust_norm.clamp(0.0, 1.0),
            gimbal_rad: crate::gimbal::limit_radius(self.gimbal_rad, limit),
            body_rate_cmd_rps: self.body_rate_cmd_rps,
        }
    }
}

/// Buffered control sequence from the ground: either a 10-step MPC horizon or
/// a single command held for the link timeout. The vehicle steps through the
/// horizon to ride out packet jitter, and drops the sequence at
/// `expires_at_us`: an old command is never stretched past its horizon.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MpcCommandSequence {
    pub seq_id: u32,
    pub received_at_us: u64,
    pub step_dt_us: u64,
    /// First instant at which the sequence is no longer valid.
    pub expires_at_us: u64,
    pub thrust_seq: [f32; MPC_HORIZON_STEPS],
    pub gimbal_theta_seq: [f32; MPC_HORIZON_STEPS],
    pub gimbal_phi_seq: [f32; MPC_HORIZON_STEPS],
    pub body_rate_cmd_rps: [f32; 3],
}

impl Default for MpcCommandSequence {
    fn default() -> Self {
        Self::horizon(
            0,
            0,
            DEFAULT_MPC_STEP_DT_US,
            [0.0; MPC_HORIZON_STEPS],
            [0.0; MPC_HORIZON_STEPS],
            [0.0; MPC_HORIZON_STEPS],
        )
    }
}

impl MpcCommandSequence {
    /// A full horizon: valid for `MPC_HORIZON_STEPS * step_dt_us` after receipt.
    pub fn horizon(
        seq_id: u32,
        received_at_us: u64,
        step_dt_us: u64,
        thrust_seq: [f32; MPC_HORIZON_STEPS],
        gimbal_theta_seq: [f32; MPC_HORIZON_STEPS],
        gimbal_phi_seq: [f32; MPC_HORIZON_STEPS],
    ) -> Self {
        Self {
            seq_id,
            received_at_us,
            step_dt_us,
            expires_at_us: received_at_us
                .saturating_add(step_dt_us.saturating_mul(MPC_HORIZON_STEPS as u64)),
            thrust_seq,
            gimbal_theta_seq,
            gimbal_phi_seq,
            body_rate_cmd_rps: [0.0; 3],
        }
    }

    /// One command held constant for `hold_us` after receipt.
    pub fn hold(seq_id: u32, command: ActuatorCommand, received_at_us: u64, hold_us: u64) -> Self {
        Self {
            seq_id,
            received_at_us,
            step_dt_us: hold_us.max(1),
            expires_at_us: received_at_us.saturating_add(hold_us),
            thrust_seq: [command.thrust_norm; MPC_HORIZON_STEPS],
            gimbal_theta_seq: [command.gimbal_rad[0]; MPC_HORIZON_STEPS],
            gimbal_phi_seq: [command.gimbal_rad[1]; MPC_HORIZON_STEPS],
            body_rate_cmd_rps: command.body_rate_cmd_rps,
        }
    }

    /// True from receipt until (not including) `expires_at_us`.
    pub fn is_live(&self, now_us: u64) -> bool {
        now_us >= self.received_at_us && now_us < self.expires_at_us
    }

    pub fn is_finite(&self) -> bool {
        self.step_dt_us > 0
            && self.expires_at_us > self.received_at_us
            && self.body_rate_cmd_rps.iter().all(|v| v.is_finite())
            && self.thrust_seq.iter().all(|v| v.is_finite())
            && self.gimbal_theta_seq.iter().all(|v| v.is_finite())
            && self.gimbal_phi_seq.iter().all(|v| v.is_finite())
    }

    pub fn command_at_index(&self, index: usize) -> ActuatorCommand {
        let idx = index.min(MPC_HORIZON_STEPS - 1);
        ActuatorCommand {
            thrust_norm: self.thrust_seq[idx],
            gimbal_rad: [self.gimbal_theta_seq[idx], self.gimbal_phi_seq[idx]],
            body_rate_cmd_rps: self.body_rate_cmd_rps,
        }
    }

    /// Selects the horizon step corresponding to `now_us - self.received_at_us`.
    /// Callers must check `is_live` first; this clamps to the last step.
    pub fn command_at(&self, now_us: u64) -> (usize, ActuatorCommand) {
        let elapsed_us = now_us.saturating_sub(self.received_at_us);
        let idx = if self.step_dt_us > 0 {
            ((elapsed_us / self.step_dt_us) as usize).min(MPC_HORIZON_STEPS - 1)
        } else {
            0
        };
        (idx, self.command_at_index(idx))
    }

    pub fn horizon_duration_us(&self) -> u64 {
        self.step_dt_us.saturating_mul(MPC_HORIZON_STEPS as u64)
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ControlLoopState {
    pub sensor_fusion_state: Option<[f32; 16]>,
    /// Mission time is monotonic microseconds from the hardware clock. Seconds
    /// only appear at the edges (configuration durations and logging).
    pub last_sensor_update_us: Option<u64>,
    pub last_navigation_update_us: Option<u64>,
    pub last_guidance_update_us: Option<u64>,
    pub last_control_update_us: Option<u64>,
    pub last_position_update_us: Option<u64>,
    /// Time of the most recent phase transition.
    pub last_state_time_us: u64,
    pub start_time_us: Option<u64>,
    pub vehicle_state: VehicleState,
    pub flight_terminated: bool,
    pub termination_reason: Option<TerminationReason>,
    pub flight_phase: FlightPhase,
    pub mission_mode: MissionMode,
    pub control_mode: ControlMode,
    pub jog_setpoint: Option<JogSetpoint>,
    pub link_ok: bool,
    pub last_command: ActuatorCommand,
    pub last_command_update_us: u64,
    pub active_mpc_horizon_index: usize,
}

impl Default for ControlLoopState {
    fn default() -> Self {
        Self {
            sensor_fusion_state: None,
            last_sensor_update_us: None,
            last_navigation_update_us: None,
            last_guidance_update_us: None,
            last_control_update_us: None,
            last_position_update_us: None,
            last_state_time_us: 0,
            start_time_us: None,
            vehicle_state: VehicleState::default(),
            flight_terminated: false,
            termination_reason: None,
            flight_phase: FlightPhase::Standby,
            mission_mode: MissionMode::Standard,
            control_mode: ControlMode::Auto,
            jog_setpoint: None,
            link_ok: false,
            last_command: ActuatorCommand::default(),
            last_command_update_us: 0,
            active_mpc_horizon_index: 0,
        }
    }
}

/// Elapsed seconds from `earlier_us` to `later_us` (zero if out of order).
/// For comparing against configured durations; never accumulate it.
#[inline]
pub fn elapsed_s(earlier_us: u64, later_us: u64) -> f32 {
    (later_us.saturating_sub(earlier_us) as f64 * 1.0e-6) as f32
}

/// Configured seconds to microseconds, saturating; negative or NaN gives zero.
#[inline]
pub fn seconds_to_us(seconds: f32) -> u64 {
    if seconds.is_finite() && seconds > 0.0 {
        (seconds as f64 * 1.0e6) as u64
    } else if seconds == f32::INFINITY {
        u64::MAX
    } else {
        0
    }
}

#[inline]
pub fn normalize_quat(q: [f32; 4]) -> [f32; 4] {
    let norm_sq = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    let norm = libm::sqrtf(norm_sq);
    if !norm.is_finite() {
        return [1.0, 0.0, 0.0, 0.0];
    }
    if norm <= 1.0e-6 {
        [1.0, 0.0, 0.0, 0.0]
    } else {
        [q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm]
    }
}
