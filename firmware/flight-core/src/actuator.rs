use crate::config::CONFIG;
use crate::gimbal::{limit_radius, step_towards};
use crate::state::{
    ActuatorCommand, ControlLoopState, ControlMode, FlightLimits, FlightPhase, JOG_TIMEOUT_US,
    MAX_TVC_GIMBAL_RAD, elapsed_s,
};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ActuatorControllerConfig {
    /// Maximum polar radius of the X/Y gimbal command, in radians (default: 15 deg).
    pub max_gimbal_rad: f32,
    /// Gimbal slew limit as a vector rate in rad/s (default from `[actuator]` in the config).
    pub max_gimbal_rate_rad_s: f32,
    /// Minimum normalized thrust command in active flight.
    pub min_thrust_norm: f32,
    /// Maximum normalized thrust command in active flight.
    pub max_thrust_norm: f32,
    /// Throttle slew limit in normalized throttle per second.
    pub max_thrust_rate_per_s: f32,
    /// Per-axis clamp of the body-rate / differential command (rad/s).
    pub max_body_rate_rps: f32,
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
            max_gimbal_rate_rad_s: CONFIG.actuator_max_gimbal_rate_rad_s as f32,
            min_thrust_norm: 0.0,
            max_thrust_norm: 1.0,
            max_thrust_rate_per_s: CONFIG.actuator_max_thrust_rate_per_s as f32,
            max_body_rate_rps: CONFIG.actuator_max_body_rate_rps as f32,
            landing_ramp_down_s: 2.0,
            enable_landing_ramp_down: false,
        }
    }
}

/// Longest interval credited to one slew step. A late or first call must not
/// turn into a large instantaneous jump.
const MAX_SLEW_DT_S: f32 = 0.05;
/// Interval assumed for the first call after a reset (one 50 Hz control period).
const FIRST_SLEW_DT_S: f32 = 0.02;

/// Onboard actuator safety and conditioning layer (modeled after `Lander/src/fsm/actuator.rs`).
///
/// Ensures that any command from ground MPC, jog, the link-loss fallback or onboard control is:
/// 1. Gated by phase: Ready permits TVC only, Armed permits explicit motor jogging,
///    and active flight permits control commands. Standby/Landed/termination output zero.
/// 2. Protected against `NaN`/`Inf` values (falling back to the last valid command),
/// 3. Clamped to a 15 deg polar TVC command radius, normalized ESC (`[0.0, 1.0]`)
///    limits and the body-rate limit,
/// 4. Slew-rate limited in units per second, so limits do not depend on the call rate.
#[derive(Debug, Clone, Copy, Default)]
pub struct ActuatorController {
    config: ActuatorControllerConfig,
    landing_ramp_start_us: Option<u64>,
    last_update_us: Option<u64>,
}

impl ActuatorController {
    pub const fn new(config: ActuatorControllerConfig) -> Self {
        Self {
            config,
            landing_ramp_start_us: None,
            last_update_us: None,
        }
    }

    pub const fn config(&self) -> ActuatorControllerConfig {
        self.config
    }

    pub fn set_config(&mut self, config: ActuatorControllerConfig) {
        self.config = config;
    }

    pub fn reset(&mut self) {
        self.landing_ramp_start_us = None;
        self.last_update_us = None;
    }

    fn slew_dt_s(&mut self, now_us: u64) -> f32 {
        let dt = match self.last_update_us {
            Some(last) if now_us >= last => elapsed_s(last, now_us).min(MAX_SLEW_DT_S),
            Some(_) => 0.0,
            None => FIRST_SLEW_DT_S,
        };
        self.last_update_us = Some(now_us);
        dt
    }

    fn slew_thrust(&self, current: f32, target: f32, dt_s: f32) -> f32 {
        let step = (self.config.max_thrust_rate_per_s * dt_s).max(0.0);
        current + (target - current).clamp(-step, step)
    }

    fn slew_gimbal(&self, current: [f32; 2], target: [f32; 2], dt_s: f32) -> [f32; 2] {
        step_towards(
            current,
            target,
            self.config.max_gimbal_rad,
            (self.config.max_gimbal_rate_rad_s * dt_s).max(0.0),
        )
    }

    fn clamp_body_rate(&self, rates: [f32; 3]) -> [f32; 3] {
        let limit = self.config.max_body_rate_rps;
        rates.map(|v| if v.is_finite() { v.clamp(-limit, limit) } else { 0.0 })
    }

    pub fn update(
        &mut self,
        state: &mut ControlLoopState,
        candidate_command: Option<ActuatorCommand>,
        limits: &FlightLimits,
        now_us: u64,
    ) -> ActuatorCommand {
        let dt_s = self.slew_dt_s(now_us);
        if state.flight_terminated {
            self.landing_ramp_start_us = None;
            state.last_command = ActuatorCommand::default();
            return state.last_command;
        }

        // Ground checkout: Ready is TVC-only, Armed also allows motors (0.5s deadman).
        if matches!(state.flight_phase, FlightPhase::Ready | FlightPhase::Armed)
            && state.control_mode == ControlMode::Jog
        {
            let motors_armed = state.flight_phase == FlightPhase::Armed;
            self.landing_ramp_start_us = None;
            let target = match state.jog_setpoint {
                Some(jog)
                    if now_us >= jog.timestamp_us
                        && (now_us - jog.timestamp_us) <= JOG_TIMEOUT_US
                        && jog.gimbal_rad.iter().all(|v| v.is_finite())
                        && jog.thrust_norm.is_finite()
                        && jog.differential_norm.is_finite() =>
                {
                    ActuatorCommand {
                        thrust_norm: if motors_armed {
                            jog.thrust_norm
                                .clamp(self.config.min_thrust_norm, self.config.max_thrust_norm)
                        } else {
                            0.0
                        },
                        gimbal_rad: limit_radius(jog.gimbal_rad, self.config.max_gimbal_rad),
                        body_rate_cmd_rps: [
                            0.0,
                            0.0,
                            if motors_armed {
                                jog.differential_norm.clamp(-1.0, 1.0)
                            } else {
                                0.0
                            },
                        ],
                    }
                }
                _ => ActuatorCommand::default(),
            };
            // Releasing the jog (deadman) drops the motors at once; spinning up
            // and moving the TVC are slew limited like flight commands.
            let thrust = if target.thrust_norm <= state.last_command.thrust_norm {
                target.thrust_norm
            } else {
                self.slew_thrust(state.last_command.thrust_norm, target.thrust_norm, dt_s)
            };
            let cmd = ActuatorCommand {
                thrust_norm: thrust,
                gimbal_rad: self.slew_gimbal(state.last_command.gimbal_rad, target.gimbal_rad, dt_s),
                body_rate_cmd_rps: target.body_rate_cmd_rps,
            };
            state.last_command = cmd;
            return cmd;
        }

        // Ready accepts TVC checkout packets, with an unconditional motor cutoff.
        if state.flight_phase == FlightPhase::Ready {
            self.landing_ramp_start_us = None;
            let target = candidate_command
                .filter(ActuatorCommand::is_finite)
                .unwrap_or_default();
            let mut command = ActuatorCommand::default();
            command.gimbal_rad =
                self.slew_gimbal(state.last_command.gimbal_rad, target.gimbal_rad, dt_s);
            state.last_command = command;
            return command;
        }

        // Standby, Armed in Auto, and Landed are neutral. Armed motor checks require Jog.
        if !state.flight_phase.is_flying() {
            self.landing_ramp_start_us = None;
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

            // Throttle is normalized on the wire; anything else was rejected
            // at the link. Clamp only as a last line of defence.
            let mut target_thrust = sanitized
                .thrust_norm
                .clamp(self.config.min_thrust_norm, self.config.max_thrust_norm);

            // Optional landing thrust ramp-down near touchdown in Descent
            if self.config.enable_landing_ramp_down
                && state.flight_phase == FlightPhase::Descent
                && state.vehicle_state.position_m[2] <= limits.land_altitude_m + 0.02
            {
                let start_us = *self.landing_ramp_start_us.get_or_insert(now_us);
                let elapsed_s = crate::state::elapsed_s(start_us, now_us);
                let scale = if self.config.landing_ramp_down_s > 1.0e-6 {
                    (1.0 - elapsed_s / self.config.landing_ramp_down_s).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                target_thrust *= scale;
            } else {
                self.landing_ramp_start_us = None;
            }

            state.last_command = ActuatorCommand {
                thrust_norm: self
                    .slew_thrust(state.last_command.thrust_norm, target_thrust, dt_s)
                    .clamp(self.config.min_thrust_norm, self.config.max_thrust_norm),
                gimbal_rad: self.slew_gimbal(
                    state.last_command.gimbal_rad,
                    sanitized.gimbal_rad,
                    dt_s,
                ),
                body_rate_cmd_rps: self.clamp_body_rate(sanitized.body_rate_cmd_rps),
            };
        }

        // Enforce current limits even while holding the previous command.
        state.last_command.gimbal_rad =
            limit_radius(state.last_command.gimbal_rad, self.config.max_gimbal_rad);
        state.last_command.body_rate_cmd_rps =
            self.clamp_body_rate(state.last_command.body_rate_cmd_rps);
        state.last_command
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ready_and_flight_slew_inside_polar_envelope() {
        let radius = MAX_TVC_GIMBAL_RAD;
        // 0.5 rad/s at a 20 ms tick is 0.01 rad per update.
        let mut controller = ActuatorController::new(ActuatorControllerConfig {
            max_gimbal_rate_rad_s: 0.5,
            ..ActuatorControllerConfig::default()
        });
        let mut now_us = 1_000_000;
        for phase in [FlightPhase::Ready, FlightPhase::Hover] {
            let mut state = ControlLoopState {
                flight_phase: phase,
                ..ControlLoopState::default()
            };
            for target in [[1.0, 1.0], [-1.0, 1.0], [-1.0, -1.0], [1.0, -1.0]] {
                for _ in 0..100 {
                    now_us += 20_000;
                    let before = state.last_command.gimbal_rad;
                    let out = controller.update(
                        &mut state,
                        Some(ActuatorCommand {
                            gimbal_rad: target,
                            thrust_norm: 0.5,
                            ..ActuatorCommand::default()
                        }),
                        &FlightLimits::default(),
                        now_us,
                    );
                    let [x, y] = out.gimbal_rad;
                    assert!(libm::sqrtf(x * x + y * y) <= radius + 1e-6);
                    let delta = [x - before[0], y - before[1]];
                    assert!(libm::sqrtf(delta[0] * delta[0] + delta[1] * delta[1]) <= 0.010001);
                    if phase == FlightPhase::Ready {
                        assert_eq!(out.thrust_norm, 0.0);
                    }
                }
                let [x, y] = state.last_command.gimbal_rad;
                assert!((x.abs() - radius / core::f32::consts::SQRT_2).abs() < 1e-6);
                assert!((y.abs() - radius / core::f32::consts::SQRT_2).abs() < 1e-6);
            }
        }
    }

    fn hover_state() -> ControlLoopState {
        ControlLoopState {
            flight_phase: FlightPhase::Hover,
            ..ControlLoopState::default()
        }
    }

    #[test]
    fn throttle_and_gimbal_slew_at_configured_rates_independent_of_call_rate() {
        let config = ActuatorControllerConfig::default();
        for period_us in [5_000_u64, 10_000, 20_000] {
            let mut controller = ActuatorController::new(config);
            let mut state = hover_state();
            let mut now_us = 1_000_000;
            controller.update(&mut state, Some(ActuatorCommand::default()), &FlightLimits::default(), now_us);
            let target = ActuatorCommand {
                thrust_norm: 1.0,
                gimbal_rad: [MAX_TVC_GIMBAL_RAD, 0.0],
                ..ActuatorCommand::default()
            };
            let mut thrust_full_us = None;
            let mut gimbal_full_us = None;
            for _ in 0..200 {
                now_us += period_us;
                let out = controller.update(&mut state, Some(target), &FlightLimits::default(), now_us);
                if out.thrust_norm >= 1.0 - 1e-6 {
                    thrust_full_us.get_or_insert(now_us - 1_000_000);
                }
                if out.gimbal_rad[0] >= MAX_TVC_GIMBAL_RAD - 1e-6 {
                    gimbal_full_us.get_or_insert(now_us - 1_000_000);
                }
            }
            let thrust_s = thrust_full_us.unwrap() as f32 * 1e-6;
            let expected = 1.0 / config.max_thrust_rate_per_s;
            assert!((thrust_s - expected).abs() <= period_us as f32 * 1e-6 + 1e-4, "{thrust_s}");
            let gimbal_s = gimbal_full_us.unwrap() as f32 * 1e-6;
            let expected = MAX_TVC_GIMBAL_RAD / config.max_gimbal_rate_rad_s;
            assert!((gimbal_s - expected).abs() <= period_us as f32 * 1e-6 + 1e-4, "{gimbal_s}");
        }
    }

    #[test]
    fn configured_rates_are_physically_plausible() {
        let config = ActuatorControllerConfig::default();
        // Servo about 0.6 s per 60 deg: no faster than 120 deg/s.
        assert!(config.max_gimbal_rate_rad_s <= 120.0_f32.to_radians());
        assert!(config.max_thrust_rate_per_s <= 4.0);
        assert!(config.max_body_rate_rps > 0.0);
    }

    #[test]
    fn late_calls_do_not_turn_into_large_jumps() {
        let mut controller = ActuatorController::new(ActuatorControllerConfig::default());
        let mut state = hover_state();
        controller.update(&mut state, Some(ActuatorCommand::default()), &FlightLimits::default(), 0);
        let out = controller.update(
            &mut state,
            Some(ActuatorCommand {
                thrust_norm: 1.0,
                ..ActuatorCommand::default()
            }),
            &FlightLimits::default(),
            2_000_000,
        );
        assert!(out.thrust_norm <= MAX_SLEW_DT_S * controller.config().max_thrust_rate_per_s + 1e-6);
    }

    #[test]
    fn body_rate_command_is_clamped() {
        let mut controller = ActuatorController::new(ActuatorControllerConfig::default());
        let limit = controller.config().max_body_rate_rps;
        let mut state = hover_state();
        let out = controller.update(
            &mut state,
            Some(ActuatorCommand {
                thrust_norm: 0.5,
                body_rate_cmd_rps: [10.0, -10.0, 0.5],
                ..ActuatorCommand::default()
            }),
            &FlightLimits::default(),
            20_000,
        );
        assert_eq!(out.body_rate_cmd_rps, [limit, -limit, 0.5]);
    }

    #[test]
    fn command_clamp_preserves_direction_instead_of_clipping_each_axis() {
        let out = ActuatorCommand {
            gimbal_rad: [2.0, -1.0],
            ..ActuatorCommand::default()
        }
        .clamped(MAX_TVC_GIMBAL_RAD);
        let [x, y] = out.gimbal_rad;
        assert!((x / y + 2.0).abs() < 1e-6);
        assert!((libm::sqrtf(x * x + y * y) - MAX_TVC_GIMBAL_RAD).abs() < 1e-6);
    }
}
