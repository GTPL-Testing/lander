use crate::state::{
    ActuatorCommand, ControlLoopState, ControlMode, FlightLimits, FlightPhase, JOG_TIMEOUT_S,
    MAX_TVC_GIMBAL_RAD,
};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ActuatorControllerConfig {
    /// Maximum TVC gimbal deflection angle on X and Y axes in radians (default: 15 deg).
    pub max_gimbal_rad: f32,
    /// Maximum gimbal step per control update in radians (default: 15 deg).
    pub max_gimbal_step_rad: f32,
    /// Minimum normalized thrust command in active flight.
    pub min_thrust_norm: f32,
    /// Maximum normalized thrust command in active flight.
    pub max_thrust_norm: f32,
    /// Maximum normalized thrust step per control update (slew limit).
    pub max_thrust_step_norm: f32,
    /// Duration over which thrust ramps down to 0 once below `land_altitude_m + 0.02m` in `Descent`.
    pub landing_ramp_down_s: f32,
    /// Whether to automatically ramp down thrust upon reaching landing altitude in `Descent`.
    /// Disabled by default when ground MPC owns the descent trajectory.
    pub enable_landing_ramp_down: bool,
}

impl Default for ActuatorControllerConfig {
    fn default() -> Self {
        Self {
            max_gimbal_rad: MAX_TVC_GIMBAL_RAD,
            max_gimbal_step_rad: MAX_TVC_GIMBAL_RAD,
            min_thrust_norm: 0.0,
            max_thrust_norm: 1.0,
            max_thrust_step_norm: 0.5,
            landing_ramp_down_s: 2.0,
            enable_landing_ramp_down: false,
        }
    }
}

/// Onboard actuator safety and conditioning layer (modeled after `Lander/src/fsm/actuator.rs`).
///
/// Ensures that any command from ground MPC or onboard control is:
/// 1. Gated by flight phase and termination state (`Standby`/`Armed`/`Landed` output zero unless jogging),
/// 2. Protected against `NaN`/`Inf` values (falling back to the last valid command),
/// 3. Clamped to physical TVC (`+/- 15 deg`) and normalized ESC (`[0.0, 1.0]`) limits,
/// 4. Slew-rate limited per control step to protect TVC servos and contra-rotating ESCs.
#[derive(Debug, Clone, Copy, Default)]
pub struct ActuatorController {
    config: ActuatorControllerConfig,
    landing_ramp_start_s: Option<f32>,
}

impl ActuatorController {
    pub const fn new(config: ActuatorControllerConfig) -> Self {
        Self {
            config,
            landing_ramp_start_s: None,
        }
    }

    pub const fn config(&self) -> ActuatorControllerConfig {
        self.config
    }

    pub fn set_config(&mut self, config: ActuatorControllerConfig) {
        self.config = config;
    }

    pub fn reset(&mut self) {
        self.landing_ramp_start_s = None;
    }

    pub fn update(
        &mut self,
        state: &mut ControlLoopState,
        candidate_command: Option<ActuatorCommand>,
        limits: &FlightLimits,
        now_s: f32,
    ) -> ActuatorCommand {
        if state.flight_terminated {
            self.landing_ramp_start_s = None;
            state.last_command = ActuatorCommand::default();
            return state.last_command;
        }

        // Standby ground checkout jog mode (with 0.5s deadman timeout)
        if state.flight_phase == FlightPhase::Standby && state.control_mode == ControlMode::Jog {
            self.landing_ramp_start_s = None;
            let cmd = match state.jog_setpoint {
                Some(jog)
                    if now_s >= jog.timestamp_s && (now_s - jog.timestamp_s) <= JOG_TIMEOUT_S =>
                {
                    ActuatorCommand {
                        thrust_norm: normalize_thrust_input(jog.thrust_norm)
                            .clamp(self.config.min_thrust_norm, self.config.max_thrust_norm),
                        gimbal_rad: [
                            jog.gimbal_rad[0]
                                .clamp(-self.config.max_gimbal_rad, self.config.max_gimbal_rad),
                            jog.gimbal_rad[1]
                                .clamp(-self.config.max_gimbal_rad, self.config.max_gimbal_rad),
                        ],
                        body_rate_cmd_rps: [0.0, 0.0, jog.differential_norm.clamp(-1.0, 1.0)],
                    }
                }
                _ => ActuatorCommand::default(),
            };
            state.last_command = cmd;
            return cmd;
        }

        // Non-flying phases (Standby in Auto, Armed, Landed) always command zero thrust & neutral gimbal
        if !state.flight_phase.is_flying() {
            self.landing_ramp_start_s = None;
            state.last_command = ActuatorCommand::default();
            return state.last_command;
        }

        if let Some(raw) = candidate_command {
            // NaN / Inf guard: fall back to last valid command if corrupted
            let sanitized = if raw.is_finite() {
                raw
            } else {
                state.last_command
            };

            let target_theta = sanitized.gimbal_rad[0]
                .clamp(-self.config.max_gimbal_rad, self.config.max_gimbal_rad);
            let target_phi = sanitized.gimbal_rad[1]
                .clamp(-self.config.max_gimbal_rad, self.config.max_gimbal_rad);
            let mut target_thrust = normalize_thrust_input(sanitized.thrust_norm)
                .clamp(self.config.min_thrust_norm, self.config.max_thrust_norm);

            // Optional landing thrust ramp-down near touchdown in Descent
            if self.config.enable_landing_ramp_down
                && state.flight_phase == FlightPhase::Descent
                && state.vehicle_state.position_m[2] <= limits.land_altitude_m + 0.02
            {
                let start_s = *self.landing_ramp_start_s.get_or_insert(now_s);
                let elapsed_s = (now_s - start_s).max(0.0);
                let scale = if self.config.landing_ramp_down_s > 1.0e-6 {
                    (1.0 - elapsed_s / self.config.landing_ramp_down_s).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                target_thrust *= scale;
            } else {
                self.landing_ramp_start_s = None;
            }

            let delta_theta = (target_theta - state.last_command.gimbal_rad[0]).clamp(
                -self.config.max_gimbal_step_rad,
                self.config.max_gimbal_step_rad,
            );
            let delta_phi = (target_phi - state.last_command.gimbal_rad[1]).clamp(
                -self.config.max_gimbal_step_rad,
                self.config.max_gimbal_step_rad,
            );
            let delta_thrust = (target_thrust - state.last_command.thrust_norm).clamp(
                -self.config.max_thrust_step_norm,
                self.config.max_thrust_step_norm,
            );

            state.last_command = ActuatorCommand {
                thrust_norm: (state.last_command.thrust_norm + delta_thrust)
                    .clamp(self.config.min_thrust_norm, self.config.max_thrust_norm),
                gimbal_rad: [
                    (state.last_command.gimbal_rad[0] + delta_theta)
                        .clamp(-self.config.max_gimbal_rad, self.config.max_gimbal_rad),
                    (state.last_command.gimbal_rad[1] + delta_phi)
                        .clamp(-self.config.max_gimbal_rad, self.config.max_gimbal_rad),
                ],
                body_rate_cmd_rps: sanitized.body_rate_cmd_rps,
            };
        }

        state.last_command
    }
}

/// Normalizes thrust commands: normalized values in `[0.0, 1.0]` (or slightly above
/// up to `2.0` due to float tolerance) are clamped to `[0.0, 1.0]`, while unnormalized
/// MPC/PWM values `> 2.0` (such as `[300.0, 1000.0]` from `GroundControl`) are scaled by `1e-3`.
// TODO(pre-hover): Agree on explicit thrust units with GroundControl, replace this
// magnitude heuristic with a measured dual-prop thrust-to-ESC mapping, and verify
// the ground model's actual vehicle mass, inertia, thrust limits, and motor trim.
#[inline]
pub fn normalize_thrust_input(thrust: f32) -> f32 {
    if !thrust.is_finite() || thrust <= 0.0 {
        0.0
    } else if thrust > 2.0 {
        (thrust * 1.0e-3).clamp(0.0, 1.0)
    } else {
        thrust.clamp(0.0, 1.0)
    }
}
