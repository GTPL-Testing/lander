use crate::actuator::{ActuatorController, ActuatorControllerConfig};
use crate::scheduler::Scheduler;
use crate::state::{
    ActuatorCommand, ControlLoopState, ControlMode, DEFAULT_MPC_STEP_DT_US, FlightError,
    FlightLimits, FlightPhase, IMU_TIMEOUT_US, JOG_TIMEOUT_US, JogSetpoint, MAX_TVC_GIMBAL_RAD,
    MPC_HORIZON_STEPS, MissionMode, MpcCommandSequence, SensorData, TerminationReason,
    VehicleState, elapsed_s,
};
use crate::traits::{Controller, GuidancePlanner, Navigator};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ControlAuthority {
    Onboard,
    External,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GuidanceAuthority {
    Onboard,
    External,
}

#[derive(Debug, Clone, Copy)]
pub struct StepOutput {
    pub state: VehicleState,
    pub phase: FlightPhase,
    pub actuator_command: ActuatorCommand,
    pub terminated: bool,
    pub termination_reason: Option<TerminationReason>,
}

pub struct FlightCore<N, G, C>
where
    N: Navigator,
    G: GuidancePlanner,
    C: Controller,
{
    state: ControlLoopState,
    scheduler: Scheduler,
    navigator: N,
    guidance: G,
    controller: C,
    actuator_controller: ActuatorController,
    limits: FlightLimits,
    goal_m: [f32; 3],
    control_authority: ControlAuthority,
    guidance_authority: GuidanceAuthority,
    mpc_sequence: Option<MpcCommandSequence>,
    last_imu_update_us: Option<u64>,
}

impl<N, G, C> FlightCore<N, G, C>
where
    N: Navigator,
    G: GuidancePlanner,
    C: Controller,
{
    pub fn new(scheduler: Scheduler, navigator: N, guidance: G, controller: C) -> Self {
        let limits = FlightLimits::default();
        Self {
            state: ControlLoopState::default(),
            scheduler,
            navigator,
            guidance,
            controller,
            actuator_controller: ActuatorController::new(ActuatorControllerConfig::default()),
            goal_m: [0.0, 0.0, limits.hover_altitude_m],
            limits,
            control_authority: ControlAuthority::External,
            guidance_authority: GuidanceAuthority::External,
            mpc_sequence: None,
            last_imu_update_us: None,
        }
    }

    pub fn initialize(&mut self) {
        self.state = ControlLoopState::default();
        self.navigator.reset();
        self.actuator_controller.reset();
        self.mpc_sequence = None;
        self.last_imu_update_us = None;
    }

    pub fn state(&self) -> &ControlLoopState {
        &self.state
    }

    /// Restart navigation on the pad without changing the mission, clock,
    /// configuration, or flight termination latch. Never reset during flight.
    pub fn reset_navigation(&mut self, now_us: u64) -> Result<(), FlightError> {
        if self.state.flight_terminated {
            return Err(FlightError::FlightTerminated);
        }
        if self.state.flight_phase != FlightPhase::Standby {
            return Err(FlightError::InvalidPhaseTransition {
                from: self.state.flight_phase,
                to: FlightPhase::Standby,
            });
        }
        if self.state.control_mode != ControlMode::Auto {
            return Err(FlightError::InvalidControlMode);
        }
        self.navigator.reset();
        self.state.sensor_fusion_state = None;
        self.state.vehicle_state = VehicleState {
            mass_kg: self.state.vehicle_state.mass_kg,
            dry_mass_kg: self.state.vehicle_state.dry_mass_kg,
            ..VehicleState::default()
        };
        self.state.last_navigation_update_us = None;
        self.state.last_position_update_us = None;
        self.last_imu_update_us = None;
        self.mpc_sequence = None;
        self.state.active_mpc_horizon_index = 0;
        self.state.last_command = ActuatorCommand::default();
        self.state.last_command_update_us = now_us;
        self.state.jog_setpoint = None;
        self.actuator_controller.reset();
        Ok(())
    }

    pub fn state_mut(&mut self) -> &mut ControlLoopState {
        &mut self.state
    }

    pub fn navigator(&self) -> &N {
        &self.navigator
    }

    pub fn navigator_mut(&mut self) -> &mut N {
        &mut self.navigator
    }

    pub fn actuator_controller(&self) -> &ActuatorController {
        &self.actuator_controller
    }

    pub fn actuator_controller_mut(&mut self) -> &mut ActuatorController {
        &mut self.actuator_controller
    }

    pub fn mpc_sequence(&self) -> Option<&MpcCommandSequence> {
        self.mpc_sequence.as_ref()
    }

    pub fn flight_limits(&self) -> FlightLimits {
        self.limits
    }

    pub fn set_flight_limits(&mut self, limits: FlightLimits) -> Result<(), FlightError> {
        limits.validate()?;
        self.limits = limits;
        self.goal_m[2] = limits.hover_altitude_m;
        Ok(())
    }

    pub fn goal(&self) -> [f32; 3] {
        self.goal_m
    }

    pub fn set_goal(&mut self, goal_m: [f32; 3]) {
        if goal_m.iter().all(|v| v.is_finite()) {
            self.goal_m = goal_m;
        }
    }

    pub fn mission_mode(&self) -> MissionMode {
        self.state.mission_mode
    }

    /// Selects the mission profile (`MissionMode::Standard` vs `MissionMode::TetheredHover`).
    /// Only permitted while not actively flying (`Standby`, `Ready`, `Armed`, or `Landed`).
    pub fn set_mission_mode(&mut self, mode: MissionMode) -> Result<(), FlightError> {
        if self.state.flight_terminated {
            return Err(FlightError::FlightTerminated);
        }
        if self.state.flight_phase.is_flying() {
            return Err(FlightError::InvalidPhaseTransition {
                from: self.state.flight_phase,
                to: self.state.flight_phase,
            });
        }
        self.state.mission_mode = mode;
        Ok(())
    }

    pub fn control_mode(&self) -> ControlMode {
        self.state.control_mode
    }

    pub fn set_control_mode(&mut self, mode: ControlMode) -> Result<(), FlightError> {
        if self.state.flight_terminated {
            return Err(FlightError::FlightTerminated);
        }
        if mode == ControlMode::Jog
            && !matches!(
                self.state.flight_phase,
                FlightPhase::Ready | FlightPhase::Armed
            )
        {
            return Err(FlightError::InvalidControlMode);
        }
        self.state.control_mode = mode;
        self.state.jog_setpoint = None;
        self.state.last_command = ActuatorCommand::default();
        Ok(())
    }

    pub fn set_jog(
        &mut self,
        gimbal_rad: [f32; 2],
        thrust_norm: f32,
        differential_norm: f32,
        now_us: u64,
    ) -> Result<(), FlightError> {
        if self.state.flight_terminated {
            return Err(FlightError::FlightTerminated);
        }
        if self.state.control_mode != ControlMode::Jog
            || !matches!(
                self.state.flight_phase,
                FlightPhase::Ready | FlightPhase::Armed
            )
        {
            return Err(FlightError::InvalidControlMode);
        }
        if !gimbal_rad[0].is_finite()
            || !gimbal_rad[1].is_finite()
            || !thrust_norm.is_finite()
            || !differential_norm.is_finite()
        {
            return Err(FlightError::NonFiniteInput);
        }

        self.state.jog_setpoint = Some(JogSetpoint {
            gimbal_rad: crate::gimbal::limit_radius(gimbal_rad, MAX_TVC_GIMBAL_RAD),
            thrust_norm: if self.state.flight_phase == FlightPhase::Armed {
                thrust_norm.clamp(0.0, 1.0)
            } else {
                0.0
            },
            differential_norm: if self.state.flight_phase == FlightPhase::Armed {
                differential_norm.clamp(-1.0, 1.0)
            } else {
                0.0
            },
            timestamp_us: now_us,
        });
        Ok(())
    }

    /// Step 1 of the prelaunch sequence (`ready -> arm -> launch`):
    /// Transitions from `Standby` (or `Landed`) to `Ready`, starting in `Auto`.
    /// TVC checkout is allowed in Ready; motor output requires Armed.
    pub fn ready(&mut self, now_us: u64) -> Result<(), FlightError> {
        if self.state.flight_terminated {
            return Err(FlightError::FlightTerminated);
        }
        match self.state.flight_phase {
            FlightPhase::Standby | FlightPhase::Landed => {
                let from = self.state.flight_phase;
                self.on_transition(from, FlightPhase::Ready, now_us);
                Ok(())
            }
            _ => Err(FlightError::InvalidPhaseTransition {
                from: self.state.flight_phase,
                to: FlightPhase::Ready,
            }),
        }
    }

    /// Step 2 of the prelaunch sequence (`ready -> arm -> launch`):
    /// Transitions from `Ready` to `Armed` when in `ControlMode::Auto`.
    pub fn arm(&mut self, now_us: u64) -> Result<(), FlightError> {
        if self.state.flight_terminated {
            return Err(FlightError::FlightTerminated);
        }
        if self.state.flight_phase != FlightPhase::Ready {
            return Err(FlightError::InvalidPhaseTransition {
                from: self.state.flight_phase,
                to: FlightPhase::Armed,
            });
        }
        if self.state.control_mode != ControlMode::Auto {
            return Err(FlightError::InvalidControlMode);
        }
        self.on_transition(FlightPhase::Ready, FlightPhase::Armed, now_us);
        Ok(())
    }

    /// Disarms the vehicle from `Ready` or `Armed` back to `Standby`.
    pub fn disarm(&mut self, now_us: u64) -> Result<(), FlightError> {
        if self.state.flight_terminated {
            return Err(FlightError::FlightTerminated);
        }
        match self.state.flight_phase {
            FlightPhase::Ready | FlightPhase::Armed => {
                let from = self.state.flight_phase;
                self.on_transition(from, FlightPhase::Standby, now_us);
                Ok(())
            }
            _ => Err(FlightError::InvalidPhaseTransition {
                from: self.state.flight_phase,
                to: FlightPhase::Standby,
            }),
        }
    }

    /// Step 3 of the prelaunch sequence (`ready -> arm -> launch`):
    /// Transitions from `Armed` into active flight:
    /// - `MissionMode::Standard`: `Armed -> Ascent` (regular `Ascent -> Hover -> Descent` mission)
    /// - `MissionMode::TetheredHover`: `Armed -> Hover` (hover-only mission for tethered testing)
    pub fn launch(&mut self, now_us: u64) -> Result<(), FlightError> {
        if self.state.flight_terminated {
            return Err(FlightError::FlightTerminated);
        }
        let target_phase = match self.state.mission_mode {
            MissionMode::Standard => FlightPhase::Ascent,
            MissionMode::TetheredHover => FlightPhase::Hover,
        };
        if self.state.flight_phase != FlightPhase::Armed {
            return Err(FlightError::InvalidPhaseTransition {
                from: self.state.flight_phase,
                to: target_phase,
            });
        }
        if self.state.control_mode != ControlMode::Auto {
            return Err(FlightError::InvalidControlMode);
        }
        if !self.navigator.is_ready()
            || self
                .last_imu_update_us
                .is_none_or(|last| now_us < last || now_us - last >= IMU_TIMEOUT_US)
        {
            return Err(FlightError::NavigationNotReady);
        }
        self.state.last_command_update_us = now_us;
        self.on_transition(FlightPhase::Armed, target_phase, now_us);
        Ok(())
    }

    /// Transitions from `Ascent` or `Hover` into `Descent`.
    pub fn land(&mut self, now_us: u64) -> Result<(), FlightError> {
        if self.state.flight_terminated {
            return Err(FlightError::FlightTerminated);
        }
        match self.state.flight_phase {
            FlightPhase::Ascent | FlightPhase::Hover => {
                let from = self.state.flight_phase;
                self.on_transition(from, FlightPhase::Descent, now_us);
                Ok(())
            }
            FlightPhase::Descent => Ok(()),
            _ => Err(FlightError::InvalidPhaseTransition {
                from: self.state.flight_phase,
                to: FlightPhase::Descent,
            }),
        }
    }

    /// Operator phase override (`Hover` or `Descent` while in flight), matching `Lander/src/fsm/mod.rs`.
    pub fn command_phase(&mut self, phase: FlightPhase, now_us: u64) -> Result<(), FlightError> {
        if self.state.flight_terminated {
            return Err(FlightError::FlightTerminated);
        }
        if !matches!(phase, FlightPhase::Hover | FlightPhase::Descent) {
            return Err(FlightError::InvalidPhaseTransition {
                from: self.state.flight_phase,
                to: phase,
            });
        }
        if !self.state.flight_phase.is_flying() {
            return Err(FlightError::InvalidPhaseTransition {
                from: self.state.flight_phase,
                to: phase,
            });
        }
        let from = self.state.flight_phase;
        self.on_transition(from, phase, now_us);
        Ok(())
    }

    /// Operator abort: latches `flight_terminated` and immediately zeroes all actuator commands.
    pub fn abort(&mut self, _now_us: u64) {
        if self.state.flight_terminated {
            return;
        }
        self.terminate(TerminationReason::OperatorAbort);
    }

    /// Monoprop `"kill"` command: returns to `Standby`, clears pending MPC commands, and zeroes outputs.
    pub fn kill(&mut self, now_us: u64) {
        let from = self.state.flight_phase;
        self.mpc_sequence = None;
        self.actuator_controller.reset();
        self.state.flight_terminated = false;
        self.state.termination_reason = None;
        self.state.last_command = ActuatorCommand::default();
        self.state.last_command_update_us = now_us;
        self.state.active_mpc_horizon_index = 0;
        self.on_transition(from, FlightPhase::Standby, now_us);
    }

    /// Binary and text commands use the same phase transitions and launch gate.
    pub fn request_phase(&mut self, phase: FlightPhase, now_us: u64) -> Result<(), FlightError> {
        if self.state.flight_terminated {
            return Err(FlightError::FlightTerminated);
        }
        if phase == self.state.flight_phase {
            return Ok(());
        }
        match phase {
            FlightPhase::Standby => self.disarm(now_us),
            FlightPhase::Ready => self.ready(now_us),
            FlightPhase::Armed => self.arm(now_us),
            FlightPhase::Ascent if self.state.mission_mode == MissionMode::Standard => {
                self.launch(now_us)
            }
            FlightPhase::Hover
                if self.state.flight_phase == FlightPhase::Armed
                    && self.state.mission_mode == MissionMode::TetheredHover =>
            {
                self.launch(now_us)
            }
            FlightPhase::Hover | FlightPhase::Descent => self.command_phase(phase, now_us),
            _ => Err(FlightError::InvalidPhaseTransition {
                from: self.state.flight_phase,
                to: phase,
            }),
        }
    }

    pub fn set_link_ok(&mut self, link_ok: bool) {
        self.state.link_ok = link_ok;
    }

    pub fn set_control_authority(&mut self, authority: ControlAuthority) {
        self.control_authority = authority;
    }

    pub fn set_guidance_authority(&mut self, authority: GuidanceAuthority) {
        self.guidance_authority = authority;
    }

    pub fn set_external_command(&mut self, command: ActuatorCommand, now_us: u64) {
        if !command.is_finite() {
            return;
        }
        let sequence = MpcCommandSequence {
            seq_id: 0,
            received_at_us: now_us,
            step_dt_us: DEFAULT_MPC_STEP_DT_US,
            thrust_seq: [command.thrust_norm; MPC_HORIZON_STEPS],
            gimbal_theta_seq: [command.gimbal_rad[0]; MPC_HORIZON_STEPS],
            gimbal_phi_seq: [command.gimbal_rad[1]; MPC_HORIZON_STEPS],
        };
        self.set_mpc_sequence(sequence);
        self.state.last_command.body_rate_cmd_rps = command.body_rate_cmd_rps;
    }

    pub fn set_mpc_sequence(&mut self, sequence: MpcCommandSequence) {
        if !sequence.is_finite() {
            return;
        }
        self.state.last_command_update_us = sequence.received_at_us;
        self.state.active_mpc_horizon_index = 0;
        self.mpc_sequence = Some(sequence);
    }

    pub fn clear_external_command(&mut self, _now_us: u64) {
        self.mpc_sequence = None;
        self.state.active_mpc_horizon_index = 0;
        // Do not force self.state.last_command = ActuatorCommand::default() here,
        // allowing ActuatorController to slew actuators smoothly to neutral.
    }

    fn terminate(&mut self, reason: TerminationReason) {
        self.state.flight_terminated = true;
        self.state.termination_reason = Some(reason);
        self.state.last_command = ActuatorCommand::default();
        self.state.jog_setpoint = None;
        self.mpc_sequence = None;
        self.actuator_controller.reset();
    }

    fn on_transition(&mut self, _from: FlightPhase, to: FlightPhase, now_us: u64) {
        self.state.flight_phase = to;
        self.state.last_state_time_us = now_us;
        self.state.control_mode = ControlMode::Auto;
        self.state.jog_setpoint = None;
        if !to.is_flying() {
            self.state.last_command = ActuatorCommand::default();
            self.mpc_sequence = None;
            self.actuator_controller.reset();
        }
        self.controller.set_flight_phase(to);
    }

    fn next_phase(&self, now_us: u64) -> FlightPhase {
        let current_alt_m = self.state.vehicle_state.position_m[2];
        let goal_alt_m = self.goal_m[2];

        // Emergency descent on prolonged position denial in Ascent or Hover (onboard autonomy only)
        if self.control_authority == ControlAuthority::Onboard
            && matches!(
                self.state.flight_phase,
                FlightPhase::Ascent | FlightPhase::Hover
            )
            && self.state.last_position_update_us.is_some_and(|last| {
                elapsed_s(last, now_us) > self.limits.position_denial_descent_s
            })
        {
            return FlightPhase::Descent;
        }

        match self.state.flight_phase {
            FlightPhase::Ascent => match self.state.mission_mode {
                MissionMode::TetheredHover => FlightPhase::Hover,
                MissionMode::Standard => {
                    if current_alt_m >= goal_alt_m {
                        FlightPhase::Hover
                    } else {
                        FlightPhase::Ascent
                    }
                }
            },
            FlightPhase::Hover => match self.state.mission_mode {
                // In TetheredHover mode, stay in Hover until explicitly commanded to Descent/Land/Abort/Kill.
                MissionMode::TetheredHover => FlightPhase::Hover,
                // In Standard mission mode, transition from Hover -> Descent once hover_duration_s elapses.
                MissionMode::Standard => {
                    if self.limits.hover_duration_s > 0.0
                        && elapsed_s(self.state.last_state_time_us, now_us)
                            >= self.limits.hover_duration_s
                    {
                        FlightPhase::Descent
                    } else {
                        FlightPhase::Hover
                    }
                }
            },
            FlightPhase::Descent => {
                let vertical_speed_mps = self.state.vehicle_state.velocity_mps[2].abs();
                let descent_time_s = elapsed_s(self.state.last_state_time_us, now_us);
                if descent_time_s >= 0.5
                    && current_alt_m <= self.limits.land_altitude_m
                    && vertical_speed_mps < 0.25
                {
                    FlightPhase::Landed
                } else {
                    FlightPhase::Descent
                }
            }
            FlightPhase::Standby => FlightPhase::Standby,
            FlightPhase::Ready => FlightPhase::Ready,
            FlightPhase::Armed => FlightPhase::Armed,
            FlightPhase::Landed => FlightPhase::Landed,
        }
    }

    fn check_flight_termination(
        &self,
        sensor_data: &SensorData,
        now_us: u64,
    ) -> Option<TerminationReason> {
        if !self.state.flight_phase.is_flying() {
            return None;
        }

        if self
            .last_imu_update_us
            .is_none_or(|last| sensor_data.timestamp_us.saturating_sub(last) >= IMU_TIMEOUT_US)
        {
            return Some(TerminationReason::MissingImu);
        }

        if self.control_authority == ControlAuthority::Onboard
            && !sensor_data.has_position_measurement()
            && let Some(last) = self.state.last_position_update_us
        {
            if elapsed_s(last, now_us) > self.limits.position_denial_terminate_s {
                return Some(TerminationReason::PositionTimeout);
            }
        }

        let tilt_deg =
            self.state.vehicle_state.tilt_from_vertical_rad() * (180.0 / core::f32::consts::PI);
        if tilt_deg > self.limits.max_tilt_deg {
            return Some(TerminationReason::ExcessiveTilt);
        }

        None
    }

    pub fn step(&mut self, mut sensor_data: SensorData) -> StepOutput {
        let now_us = sensor_data.timestamp_us;
        // Disabled GPS must not reach navigation or keep position-denial timers alive.
        if !crate::config::CONFIG.gps_enabled {
            sensor_data.gps_data = None;
            sensor_data.gps_velocity_mps = None;
        }
        sensor_data.imu_data = sensor_data.imu_data.filter(|imu| {
            imu.is_finite()
                && self
                    .last_imu_update_us
                    .is_none_or(|last| sensor_data.timestamp_us > last)
        });
        if sensor_data.imu_data.is_some() {
            self.last_imu_update_us = Some(sensor_data.timestamp_us);
        }

        if self.state.start_time_us.is_none() {
            self.state.start_time_us = Some(now_us);
        }

        if sensor_data.has_position_measurement() {
            self.state.last_position_update_us = Some(now_us);
        }

        // Samples already have acquisition timestamps. Always deliver each tick;
        // the navigator deduplicates samples and computes its own IMU dt.
        {
            let dt_s = self
                .scheduler
                .sensor_dt(self.state.last_sensor_update_us, now_us);
            let in_prelaunch = self.state.flight_phase.is_prelaunch()
                && self.state.control_mode == ControlMode::Auto;

            if let Some(vehicle_state) = self.navigator.update(&sensor_data, dt_s, in_prelaunch) {
                self.state.vehicle_state = vehicle_state;
                self.state.sensor_fusion_state = self.navigator.get_state_vector();
                self.state.last_navigation_update_us = Some(now_us);
            }

            self.state.last_sensor_update_us = Some(now_us);
        }

        // Termination cuts actuation, not sensing. Keep the estimator and its
        // measurement timestamp advancing so ground receives fresh state feedback.
        if self.state.flight_terminated {
            return StepOutput {
                state: self.state.vehicle_state,
                phase: self.state.flight_phase,
                actuator_command: ActuatorCommand::default(),
                terminated: true,
                termination_reason: self.state.termination_reason,
            };
        }

        if let Some(reason) = self.check_flight_termination(&sensor_data, now_us) {
            self.terminate(reason);
            return StepOutput {
                state: self.state.vehicle_state,
                phase: self.state.flight_phase,
                actuator_command: ActuatorCommand::default(),
                terminated: true,
                termination_reason: self.state.termination_reason,
            };
        }

        let old_phase = self.state.flight_phase;
        let new_phase = self.next_phase(now_us);
        if new_phase != old_phase {
            self.on_transition(old_phase, new_phase, now_us);
        }

        if self
            .scheduler
            .guidance_due(self.state.last_guidance_update_us, now_us)
        {
            if self.guidance_authority == GuidanceAuthority::Onboard {
                self.guidance
                    .update(&self.state.vehicle_state, self.state.flight_phase, now_us);
            }
            self.state.last_guidance_update_us = Some(now_us);
        }

        let control_due = self
            .scheduler
            .control_due(self.state.last_control_update_us, now_us);
        let in_jog = matches!(
            self.state.flight_phase,
            FlightPhase::Ready | FlightPhase::Armed
        ) && self.state.control_mode == ControlMode::Jog;

        if control_due || in_jog || !self.state.flight_phase.is_flying() {
            let candidate_command = if self.state.flight_phase == FlightPhase::Ready {
                // Ground packets can exercise TVC before arming. The actuator gate
                // removes all motor commands and stale packets return TVC to neutral.
                if self.control_authority == ControlAuthority::External {
                    self.mpc_sequence
                        .as_ref()
                        .filter(|seq| {
                            now_us >= seq.received_at_us
                                && now_us - seq.received_at_us <= JOG_TIMEOUT_US
                        })
                        .map(|seq| seq.command_at(now_us).1)
                } else {
                    None
                }
            } else if !self.state.flight_phase.is_flying() {
                None
            } else {
                match self.control_authority {
                    ControlAuthority::Onboard => {
                        let dt_s = self
                            .state
                            .last_control_update_us
                            .map_or(1.0e-3, |last| elapsed_s(last, now_us).max(1.0e-3));
                        Some(self.controller.update(
                            &self.state.vehicle_state,
                            self.state.flight_phase,
                            dt_s,
                        ))
                    }
                    ControlAuthority::External => {
                        if let Some(seq) = &self.mpc_sequence {
                            let (idx, mut cmd) = seq.command_at(now_us);
                            self.state.active_mpc_horizon_index = idx;
                            cmd.body_rate_cmd_rps = self.state.last_command.body_rate_cmd_rps;
                            Some(cmd)
                        } else {
                            Some(ActuatorCommand::default())
                        }
                    }
                }
            };

            let _ = self.actuator_controller.update(
                &mut self.state,
                candidate_command,
                &self.limits,
                now_us,
            );

            if control_due {
                self.state.last_control_update_us = Some(now_us);
            }
        }

        StepOutput {
            state: self.state.vehicle_state,
            phase: self.state.flight_phase,
            actuator_command: self.state.last_command,
            terminated: self.state.flight_terminated,
            termination_reason: self.state.termination_reason,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::controller::SafetyController;
    use crate::state::ImuData;

    #[derive(Default)]
    struct DummyGuidance;
    impl GuidancePlanner for DummyGuidance {}

    // These tests exercise phase transitions against known navigation outputs.
    // EKF fusion and its launch-relative altitude are covered in navigator tests.
    struct TestNavigator;
    impl Navigator for TestNavigator {
        fn is_ready(&self) -> bool {
            true
        }
        fn update(
            &mut self,
            sensor: &SensorData,
            _dt_s: f32,
            _in_prelaunch: bool,
        ) -> Option<VehicleState> {
            Some(VehicleState {
                position_m: [0.0, 0.0, sensor.lidar_range_m.unwrap_or(0.0)],
                velocity_mps: sensor.gps_velocity_mps.unwrap_or([0.0; 3]),
                ..VehicleState::default()
            })
        }
    }

    fn us(seconds: f32) -> u64 {
        (seconds as f64 * 1.0e6).round() as u64
    }

    fn make_core() -> FlightCore<TestNavigator, DummyGuidance, SafetyController> {
        let mut core = FlightCore::new(
            Scheduler::new(100.0, 10.0, 50.0),
            TestNavigator,
            DummyGuidance,
            SafetyController,
        );
        core.set_control_authority(ControlAuthority::External);
        core
    }

    fn nominal_sensor(now_s: f32, z_m: f32) -> SensorData {
        SensorData {
            timestamp_us: us(now_s),
            imu_data: Some(ImuData {
                accel_mps2: [0.0, 0.0, 9.80665],
                gyro_rps: [0.0, 0.0, 0.0],
                mag_ut: [0.0; 3],
            }),
            gps_data: None,
            gps_velocity_mps: Some([0.0, 0.0, 0.0]),
            lidar_range_m: Some(z_m),
            chamber_pressure_pa: None,
            tank_pressure_pa: None,
        }
    }

    #[test]
    fn gps_freshness_and_velocity_respect_compiled_enable_switch() {
        let mut core = make_core();
        core.step(nominal_sensor(1.0, 0.3));
        let last_position = core.state().last_position_update_us;
        let mut gps_only = nominal_sensor(1.01, 0.3);
        gps_only.lidar_range_m = None;
        gps_only.gps_data = Some([1.0, 2.0, 3.0]);
        gps_only.gps_velocity_mps = Some([4.0, 5.0, 6.0]);
        let out = core.step(gps_only);
        if crate::config::CONFIG.gps_enabled {
            assert!(core.state().last_position_update_us > last_position);
            assert_eq!(out.state.velocity_mps, [4.0, 5.0, 6.0]);
        } else {
            assert_eq!(core.state().last_position_update_us, last_position);
            assert_eq!(out.state.velocity_mps, [0.0; 3]);
        }
        core.step(nominal_sensor(1.02, 0.3));
        assert!(core.state().last_position_update_us > last_position);
    }

    #[test]
    fn standard_mission_ready_arm_launch_sequence_and_gating() {
        let mut core = make_core();
        assert_eq!(core.state().flight_phase, FlightPhase::Standby);
        assert_eq!(core.mission_mode(), MissionMode::Standard);

        // Cannot arm or launch directly from Standby (must go Ready -> Armed -> Launch)
        assert_eq!(
            core.arm(us(0.05)),
            Err(FlightError::InvalidPhaseTransition {
                from: FlightPhase::Standby,
                to: FlightPhase::Armed,
            })
        );
        assert_eq!(
            core.launch(us(0.05)),
            Err(FlightError::InvalidPhaseTransition {
                from: FlightPhase::Standby,
                to: FlightPhase::Ascent,
            })
        );

        // Ready -> Armed -> Launch -> Ascent -> Hover -> Descent -> Landed
        assert_eq!(core.ready(us(0.08)), Ok(()));
        assert_eq!(core.state().flight_phase, FlightPhase::Ready);

        // Cannot launch from Ready without arming first
        assert_eq!(
            core.launch(us(0.09)),
            Err(FlightError::InvalidPhaseTransition {
                from: FlightPhase::Ready,
                to: FlightPhase::Ascent,
            })
        );

        assert_eq!(core.arm(us(0.1)), Ok(()));
        assert_eq!(core.state().flight_phase, FlightPhase::Armed);

        // External commands while Armed must still be gated to zero
        core.set_external_command(
            ActuatorCommand {
                thrust_norm: 0.8,
                gimbal_rad: [0.1, -0.1],
                body_rate_cmd_rps: [0.0; 3],
            },
            us(0.1),
        );
        let out = core.step(nominal_sensor(0.1, 0.0));
        assert_eq!(out.actuator_command.thrust_norm, 0.0);
        assert_eq!(out.actuator_command.gimbal_rad, [0.0, 0.0]);

        core.step(nominal_sensor(0.2 - 0.001, 0.0));
        assert_eq!(core.launch(us(0.2)), Ok(()));
        assert_eq!(core.state().flight_phase, FlightPhase::Ascent);

        // Reach goal altitude (default 1.0 m) -> transitions to Hover
        let out = core.step(nominal_sensor(0.3, 1.2));
        assert_eq!(out.phase, FlightPhase::Hover);
        assert!(out.actuator_command.thrust_norm > 0.0);

        // Step through hover until hover_duration_s (10.0s) elapses
        let mut t = 0.3_f32;
        while (t - 0.3) < 10.0 {
            t += 0.1;
            core.step(nominal_sensor(t, 1.2));
        }

        // Once hover_duration_s elapses in Standard mode -> auto-transitions to Descent
        let out_descent = core.step(nominal_sensor(t + 0.1, 1.2));
        assert_eq!(out_descent.phase, FlightPhase::Descent);

        // Descend smoothly to ground in steps <= max_imu_gap_us
        // Descend smoothly to ground at realistic descent rate (0.01m per 0.02s = 0.5 m/s)
        let mut current_z = 1.2_f32;
        let mut now = t + 0.1;
        while current_z > 0.05 {
            now += 0.02;
            current_z = (current_z - 0.01).max(0.05);
            core.step(nominal_sensor(now, current_z));
        }

        // Dwell at touchdown altitude to satisfy >=0.5s descent dwell time
        for _ in 0..30 {
            now += 0.02;
            core.step(nominal_sensor(now, 0.05));
        }

        // Touchdown at low altitude & low speed after >=0.5s descent dwell -> Landed, actuators gated to zero
        let out = core.step(nominal_sensor(now + 0.02, 0.05));
        assert_eq!(out.phase, FlightPhase::Landed);
        assert_eq!(out.actuator_command.thrust_norm, 0.0);
        assert_eq!(out.actuator_command.gimbal_rad, [0.0, 0.0]);
    }

    #[test]
    fn tethered_hover_mission_mode() {
        let mut core = make_core();
        assert_eq!(core.set_mission_mode(MissionMode::TetheredHover), Ok(()));
        assert_eq!(core.mission_mode(), MissionMode::TetheredHover);

        assert_eq!(core.ready(us(0.1)), Ok(()));
        assert_eq!(core.arm(us(0.2)), Ok(()));
        // In TetheredHover mode, launch transitions Armed -> Hover directly
        core.step(nominal_sensor(0.3 - 0.001, 0.0));
        assert_eq!(core.launch(us(0.3)), Ok(()));
        assert_eq!(core.state().flight_phase, FlightPhase::Hover);

        core.set_external_command(
            ActuatorCommand {
                thrust_norm: 0.6,
                gimbal_rad: [0.05, -0.05],
                body_rate_cmd_rps: [0.0; 3],
            },
            us(0.3),
        );

        // Even well past hover_duration_s (default 10.0s), TetheredHover stays in Hover
        let out = core.step(nominal_sensor(25.0, 0.8));
        assert_eq!(out.phase, FlightPhase::Hover);
        assert!(out.actuator_command.thrust_norm > 0.0);

        // Explicit land command transitions Hover -> Descent
        assert_eq!(core.land(us(25.1)), Ok(()));
        assert_eq!(core.state().flight_phase, FlightPhase::Descent);
    }

    #[test]
    fn tvc_clamping_to_15_degrees_and_mpc_horizon_stepping() {
        let mut core = make_core();
        // Disable step rate limit to directly verify horizon indexing and +/- 15 deg clamping
        core.actuator_controller_mut()
            .set_config(ActuatorControllerConfig {
                max_gimbal_step_rad: f32::MAX,
                max_thrust_step_norm: 1.0,
                ..ActuatorControllerConfig::default()
            });

        assert_eq!(core.set_mission_mode(MissionMode::TetheredHover), Ok(()));
        assert_eq!(core.ready(us(0.8)), Ok(()));
        assert_eq!(core.arm(us(0.9)), Ok(()));
        core.step(nominal_sensor(1.0 - 0.001, 0.0));
        assert_eq!(core.launch(us(1.0)), Ok(()));
        assert_eq!(core.state().flight_phase, FlightPhase::Hover);

        let mut thrust_seq = [0.0; MPC_HORIZON_STEPS];
        let mut theta_seq = [0.0; MPC_HORIZON_STEPS];
        let mut phi_seq = [0.0; MPC_HORIZON_STEPS];
        for i in 0..MPC_HORIZON_STEPS {
            thrust_seq[i] = 0.1 * ((i + 1) as f32);
            theta_seq[i] = 0.02 * (i as f32);
            phi_seq[i] = -0.5; // Exceeds -15 deg (-0.261799 rad)
        }

        core.set_mpc_sequence(MpcCommandSequence {
            seq_id: 42,
            received_at_us: us(1.0),
            step_dt_us: 100_000,
            thrust_seq,
            gimbal_theta_seq: theta_seq,
            gimbal_phi_seq: phi_seq,
        });

        // Step k=0 at t=1.02s
        let out0 = core.step(nominal_sensor(1.02, 1.5));
        assert_eq!(core.state().active_mpc_horizon_index, 0);
        assert!((out0.actuator_command.thrust_norm - 0.1).abs() < 1.0e-5);
        assert!((out0.actuator_command.gimbal_rad[0] - 0.0).abs() < 1.0e-5);
        assert!((out0.actuator_command.gimbal_rad[1] + MAX_TVC_GIMBAL_RAD).abs() < 1.0e-5);

        // Step k=3 at t=1.35s
        let out3 = core.step(nominal_sensor(1.35, 1.5));
        assert_eq!(core.state().active_mpc_horizon_index, 3);
        assert!((out3.actuator_command.thrust_norm - 0.4).abs() < 1.0e-5);
        let gimbal = out3.actuator_command.gimbal_rad;
        assert!((gimbal[0] / gimbal[1] - 0.06 / -0.5).abs() < 1.0e-5);
        let radius = libm::sqrtf(gimbal[0]*gimbal[0] + gimbal[1]*gimbal[1]);
        assert!((radius - MAX_TVC_GIMBAL_RAD).abs() < 1.0e-5);

        // Beyond horizon (t=2.5s) clamps to final step k=9
        let out9 = core.step(nominal_sensor(2.50, 1.5));
        assert_eq!(core.state().active_mpc_horizon_index, 9);
        assert!((out9.actuator_command.thrust_norm - 1.0).abs() < 1.0e-5);
    }

    #[test]
    fn ready_jog_moves_tvc_but_cannot_spin_motors() {
        let mut core = make_core();
        assert_eq!(
            core.set_control_mode(ControlMode::Jog),
            Err(FlightError::InvalidControlMode)
        );
        core.ready(us(0.9)).unwrap();
        assert_eq!(core.set_control_mode(ControlMode::Jog), Ok(()));
        assert_eq!(core.set_jog([0.2, -0.2], 0.35, 0.8, us(1.0)), Ok(()));

        // Within 0.5s deadman window
        let out_active = core.step(nominal_sensor(1.2, 0.0));
        assert_eq!(out_active.actuator_command.thrust_norm, 0.0);
        assert_eq!(out_active.actuator_command.body_rate_cmd_rps, [0.0; 3]);
        let diagonal = MAX_TVC_GIMBAL_RAD / core::f32::consts::SQRT_2;
        assert!((out_active.actuator_command.gimbal_rad[0] - diagonal).abs() < 1.0e-5);
        assert!((out_active.actuator_command.gimbal_rad[1] + diagonal).abs() < 1.0e-5);

        // Past 0.5s deadman window (t = 1.6s > 1.0 + 0.5)
        let out_expired = core.step(nominal_sensor(1.6, 0.0));
        assert_eq!(out_expired.actuator_command.thrust_norm, 0.0);
        assert_eq!(out_expired.actuator_command.gimbal_rad, [0.0, 0.0]);
    }

    #[test]
    fn motor_jog_requires_armed_and_disarm_kill_abort_cut_output() {
        for stop in 0..3 {
            let mut core = make_core();
            core.ready(us(0.8)).unwrap();
            core.arm(us(0.9)).unwrap();
            core.set_control_mode(ControlMode::Jog).unwrap();
            core.set_jog([0.1, -0.1], 0.35, 0.2, us(1.0)).unwrap();
            assert_eq!(core.launch(us(1.01)), Err(FlightError::InvalidControlMode));
            let active = core.step(nominal_sensor(1.1, 0.3));
            assert_eq!(active.actuator_command.thrust_norm, 0.35);
            assert_eq!(
                core.step(nominal_sensor(1.6, 0.3)).actuator_command,
                ActuatorCommand::default()
            );
            core.set_jog([0.1, -0.1], 0.35, 0.2, us(1.61)).unwrap();
            assert!(
                core.step(nominal_sensor(1.62, 0.3))
                    .actuator_command
                    .thrust_norm
                    > 0.0
            );
            match stop {
                0 => core.disarm(us(1.63)).unwrap(),
                1 => core.kill(us(1.63)),
                _ => core.abort(us(1.63)),
            }
            assert_eq!(
                core.step(nominal_sensor(1.64, 0.3)).actuator_command,
                ActuatorCommand::default()
            );
        }
    }

    #[test]
    fn actuator_gate_blocks_unarmed_motor_commands_even_with_injected_jog_state() {
        let mut controller = ActuatorController::new(ActuatorControllerConfig {
            min_thrust_norm: 0.2,
            ..ActuatorControllerConfig::default()
        });
        for phase in [
            FlightPhase::Standby,
            FlightPhase::Ready,
            FlightPhase::Landed,
        ] {
            for mode in [ControlMode::Auto, ControlMode::Jog] {
                let mut state = ControlLoopState {
                    flight_phase: phase,
                    control_mode: mode,
                    last_command: ActuatorCommand {
                        thrust_norm: 1.0,
                        ..ActuatorCommand::default()
                    },
                    jog_setpoint: Some(JogSetpoint {
                        gimbal_rad: [0.1, -0.1],
                        thrust_norm: 1.0,
                        differential_norm: 1.0,
                        timestamp_us: us(1.0),
                    }),
                    ..ControlLoopState::default()
                };
                let output = controller.update(
                    &mut state,
                    Some(ActuatorCommand {
                        thrust_norm: 1.0,
                        gimbal_rad: [0.1, -0.1],
                        body_rate_cmd_rps: [1.0; 3],
                    }),
                    &FlightLimits::default(),
                    us(1.1),
                );
                assert_eq!(output.thrust_norm, 0.0);
                assert_eq!(output.body_rate_cmd_rps, [0.0; 3]);
                assert_eq!(
                    output.gimbal_rad,
                    if phase == FlightPhase::Ready {
                        [0.1, -0.1]
                    } else {
                        [0.0; 2]
                    }
                );
            }
        }
    }

    #[test]
    fn safety_termination_on_missing_imu() {
        let mut core = make_core();
        assert_eq!(core.ready(us(0.8)), Ok(()));
        assert_eq!(core.arm(us(0.9)), Ok(()));
        core.step(nominal_sensor(1.0 - 0.001, 0.0));
        assert_eq!(core.launch(us(1.0)), Ok(()));

        let mut bad_sensor = nominal_sensor(1.05, 1.5);
        bad_sensor.imu_data = None;

        let out = core.step(bad_sensor);
        assert!(out.terminated);
        assert_eq!(out.termination_reason, Some(TerminationReason::MissingImu));
        assert_eq!(out.actuator_command.thrust_norm, 0.0);
        assert_eq!(out.actuator_command.gimbal_rad, [0.0, 0.0]);
    }

    #[test]
    fn imu_gap_recovers_but_persistent_loss_latches_termination() {
        let mut core = make_core();
        core.set_mission_mode(MissionMode::TetheredHover).unwrap();
        core.ready(us(0.8)).unwrap();
        core.arm(us(0.9)).unwrap();
        core.step(nominal_sensor(0.999, 0.0));
        core.launch(us(1.0)).unwrap();
        core.set_external_command(
            ActuatorCommand {
                thrust_norm: 0.4,
                ..ActuatorCommand::default()
            },
            us(1.0),
        );
        assert!(!core.step(nominal_sensor(1.01, 0.8)).terminated);

        let missing = |timestamp_s: f32| SensorData {
            timestamp_us: us(timestamp_s),
            ..SensorData::default()
        };
        assert!(!core.step(missing(1.02)).terminated);
        assert!(!core.step(missing(1.04)).terminated);
        // A real sample within the timeout restores freshness.
        assert!(!core.step(nominal_sensor(1.05, 0.8)).terminated);
        assert!(!core.step(missing(1.09)).terminated);

        // Invalid IMU values must not keep the timeout alive.
        let mut invalid = nominal_sensor(1.11, 0.8);
        invalid.imu_data.as_mut().unwrap().gyro_rps[0] = f32::NAN;
        let out = core.step(invalid);
        assert_eq!(out.termination_reason, Some(TerminationReason::MissingImu));
        assert_eq!(out.actuator_command, ActuatorCommand::default());
        assert!(core.step(nominal_sensor(1.12, 0.8)).terminated);
    }
}
