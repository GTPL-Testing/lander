use crate::link::{LinkCommand, TextCommand};
use monoprop_common::{
    ActuatorCommand, ControlCommand, DEFAULT_MPC_STEP_DT_US, FlightPhase, LegacyGroundCommand,
    MPC_HORIZON_STEPS, MissionMode, SensorData, TelemetryFrame,
};
use monoprop_flight_core::config::CONFIG;
use monoprop_flight_core::controller::SafetyController;
use monoprop_flight_core::navigator::MonopropNavigator;
use monoprop_flight_core::orchestrator::{
    ControlAuthority, FlightCore, GuidanceAuthority, StepOutput,
};
use monoprop_flight_core::scheduler::Scheduler;
use monoprop_flight_core::traits::GuidancePlanner;

pub const DEFAULT_SINGLE_COMMAND_TIMEOUT_US: u64 = 250_000;
pub const DEFAULT_MPC_HORIZON_TIMEOUT_US: u64 = (MPC_HORIZON_STEPS as u64) * DEFAULT_MPC_STEP_DT_US;
/// After launch the ground MPC stream has this long to start before link loss.
pub const LAUNCH_LINK_GRACE_US: u64 = 1_000_000;

#[derive(Debug, Clone, Copy, Default)]
pub struct NoGuidance;

impl GuidancePlanner for NoGuidance {}

#[derive(Debug, Clone, Copy)]
enum PendingCommand {
    Single(ActuatorCommand),
    Mpc(LegacyGroundCommand),
}

// Maximum age when a GPS event is queued for transmission, measured from receiver receipt.
// Single-use events preserve the existing Postcard schema without making cached fixes fresh.
const GPS_TELEMETRY_MAX_AGE_US: u64 = 100_000;

pub struct Runtime {
    pending_gps: Option<monoprop_flight_core::gps::LocalGps>,
    core: FlightCore<MonopropNavigator, NoGuidance, SafetyController>,
    last_command_sequence: u32,
    has_received_command: bool,
    has_received_flight_command: bool,
    pending_command: Option<PendingCommand>,
    active_is_mpc_horizon: bool,
    command_timeout_us: u64,
    mpc_horizon_timeout_us: u64,
    mpc_step_dt_us: u64,
}

impl Default for Runtime {
    fn default() -> Self {
        Self::new()
    }
}

impl Runtime {
    pub fn new() -> Self {
        let scheduler = Scheduler::new(
            CONFIG.imu_rate_hz as f32,
            CONFIG.control_guidance_rate_hz as f32,
            CONFIG.control_rate_hz as f32,
        );
        let navigator = MonopropNavigator::default();
        let guidance = NoGuidance;
        let controller = SafetyController;

        let mut core = FlightCore::new(scheduler, navigator, guidance, controller);
        core.set_control_authority(ControlAuthority::External);
        core.set_guidance_authority(GuidanceAuthority::External);

        Self {
            pending_gps: None,
            core,
            last_command_sequence: 0,
            has_received_command: false,
            has_received_flight_command: false,
            pending_command: None,
            active_is_mpc_horizon: false,
            command_timeout_us: DEFAULT_SINGLE_COMMAND_TIMEOUT_US,
            mpc_horizon_timeout_us: DEFAULT_MPC_HORIZON_TIMEOUT_US,
            mpc_step_dt_us: DEFAULT_MPC_STEP_DT_US,
        }
    }

    pub fn core(&self) -> &FlightCore<MonopropNavigator, NoGuidance, SafetyController> {
        &self.core
    }

    pub fn core_mut(&mut self) -> &mut FlightCore<MonopropNavigator, NoGuidance, SafetyController> {
        &mut self.core
    }

    pub fn set_command_timeout_us(&mut self, timeout_us: u64) {
        if timeout_us > 0 {
            self.command_timeout_us = timeout_us;
        }
    }

    pub fn set_mpc_horizon_timeout_us(&mut self, timeout_us: u64) {
        if timeout_us > 0 {
            self.mpc_horizon_timeout_us = timeout_us;
        }
    }

    pub fn set_mpc_step_dt_us(&mut self, step_dt_us: u64) {
        if step_dt_us > 0 {
            self.mpc_step_dt_us = step_dt_us;
        }
    }

    pub fn apply_command(&mut self, command: ControlCommand, now_us: u64) {
        if !command.is_valid()
            || self
                .core
                .request_phase(command.target_phase, now_us)
                .is_err()
        {
            return;
        }
        self.last_command_sequence = command.sequence;
        self.has_received_command = true;
        if self.core.state().flight_phase.is_flying() {
            self.has_received_flight_command = true;
        }
        self.pending_command = Some(PendingCommand::Single(command.actuator_command));
        self.core.set_link_ok(true);
    }

    pub fn apply_legacy_command(&mut self, command: LegacyGroundCommand) {
        if !command.is_valid() {
            return;
        }
        self.last_command_sequence = command.seq_id;
        self.has_received_command = true;
        if self.core.state().flight_phase.is_flying() {
            self.has_received_flight_command = true;
        }
        self.pending_command = Some(PendingCommand::Mpc(command));
        self.core.set_link_ok(true);
    }

    pub fn apply_text_command(&mut self, command: TextCommand, now_us: u64) {
        if command == TextCommand::ResetEkf {
            match self.core.reset_navigation(now_us) {
                Ok(()) => {
                    self.pending_gps = None;
                    self.pending_command = None;
                    self.active_is_mpc_horizon = false;
                    self.has_received_command = false;
                    self.has_received_flight_command = false;
                    self.last_command_sequence = 0;
                    self.core.set_link_ok(true);
                    log::info!(
                        "EKF reset accepted: Standby; collecting new alignment and GPS origin"
                    );
                }
                Err(reason) => log::warn!("EKF reset rejected: {:?}", reason),
            }
            return;
        }
        self.core.set_link_ok(true);
        if now_us > 0 {
            self.core.state_mut().last_command_update_us = now_us;
        }

        match command {
            TextCommand::Ready => {
                let _ = self.core.ready(now_us);
            }
            TextCommand::Arm => {
                let _ = self.core.arm(now_us);
            }
            TextCommand::Disarm => {
                self.has_received_flight_command = false;
                let _ = self.core.disarm(now_us);
            }
            TextCommand::Launch => {
                self.has_received_flight_command = false;
                let _ = self.core.launch(now_us);
            }
            TextCommand::Hover => {
                let _ = self.core.command_phase(FlightPhase::Hover, now_us);
            }
            TextCommand::Land => {
                let _ = self.core.land(now_us);
            }
            TextCommand::Abort => {
                self.pending_command = None;
                self.active_is_mpc_horizon = false;
                self.has_received_command = false;
                self.has_received_flight_command = false;
                self.core.abort(now_us);
            }
            TextCommand::Kill => {
                self.pending_command = None;
                self.active_is_mpc_horizon = false;
                self.has_received_command = false;
                self.has_received_flight_command = false;
                self.core.kill(now_us);
            }
            TextCommand::MissionStandard => {
                let _ = self.core.set_mission_mode(MissionMode::Standard);
            }
            TextCommand::MissionTetheredHover => {
                let _ = self.core.set_mission_mode(MissionMode::TetheredHover);
            }
            TextCommand::ResetEkf => unreachable!("handled before command freshness updates"),
        }
    }

    pub fn handle_link_command(&mut self, command: LinkCommand, now_us: u64) {
        match command {
            LinkCommand::Control(command) => self.apply_command(command, now_us),
            LinkCommand::LegacyControl(command) => self.apply_legacy_command(command),
            LinkCommand::Text(command) => self.apply_text_command(command, now_us),
        }
    }

    pub fn step(&mut self, sensor_data: SensorData) -> StepOutput {
        let now_us = sensor_data.timestamp_us;

        if let Some(pending) = self.pending_command.take() {
            match pending {
                PendingCommand::Single(command) => {
                    self.active_is_mpc_horizon = false;
                    self.core.set_external_command(command, now_us);
                }
                PendingCommand::Mpc(mpc) => {
                    self.active_is_mpc_horizon = true;
                    let seq = mpc.to_mpc_sequence(now_us, self.mpc_step_dt_us);
                    self.core.set_mpc_sequence(seq);
                }
            }
        }

        if now_us > 0 && self.core.state().flight_phase.is_flying() {
            if self.has_received_flight_command {
                let command_age_us =
                    now_us.saturating_sub(self.core.state().last_command_update_us);
                let timeout_us = if self.active_is_mpc_horizon {
                    self.mpc_horizon_timeout_us
                } else {
                    self.command_timeout_us
                };
                let link_is_fresh = command_age_us <= timeout_us;
                self.core.set_link_ok(link_is_fresh);

                if !link_is_fresh {
                    self.active_is_mpc_horizon = false;
                    self.core.clear_external_command(now_us);
                    if matches!(
                        self.core.state().flight_phase,
                        FlightPhase::Ascent | FlightPhase::Hover
                    ) {
                        let _ = self.core.land(now_us);
                    }
                }
            } else {
                // Post-launch grace period allowing the ground MPC stream to start.
                let time_since_launch_us =
                    now_us.saturating_sub(self.core.state().last_state_time_us);
                let link_is_fresh = time_since_launch_us <= LAUNCH_LINK_GRACE_US;
                self.core.set_link_ok(link_is_fresh);
                if !link_is_fresh
                    && matches!(
                        self.core.state().flight_phase,
                        FlightPhase::Ascent | FlightPhase::Hover
                    )
                {
                    let _ = self.core.land(now_us);
                }
            }
        } else if now_us > 0 && self.has_received_command {
            let command_age_us = now_us.saturating_sub(self.core.state().last_command_update_us);
            let timeout_us = if self.active_is_mpc_horizon {
                self.mpc_horizon_timeout_us
            } else {
                self.command_timeout_us
            };
            self.core.set_link_ok(command_age_us <= timeout_us);
        } else {
            self.core.set_link_ok(false);
        }

        self.core.step(sensor_data)
    }

    /// Flight hardware path. Preserve the existing telemetry schema while the
    /// navigator receives the fix's own receipt time and accuracy estimates.
    pub fn step_with_gps(
        &mut self,
        data: &mut SensorData,
        fix: Option<monoprop_flight_core::gps::GpsFix>,
    ) -> StepOutput {
        data.gps_data = None;
        data.gps_velocity_mps = None;
        let prelaunch = self.core.state().flight_phase.is_prelaunch()
            && self.core.state().control_mode == monoprop_common::ControlMode::Auto;
        if let Some(local) = fix.and_then(|fix| {
            self.core
                .navigator_mut()
                .prepare_gps_fix(fix, data.timestamp_us, prelaunch)
        }) {
            self.pending_gps = Some(local);
            data.gps_data = Some(local.position.position.map(|v| v as f32));
            data.gps_velocity_mps = Some(local.velocity.velocity.map(|v| v as f32));
        }
        self.step(*data)
    }

    /// Call only after serialization succeeds and the complete frame is queued.
    pub fn telemetry_queued(&mut self) {
        self.pending_gps = None;
    }

    pub fn telemetry(
        &self,
        sequence: u32,
        mut sensor_data: SensorData,
        actuator_command: ActuatorCommand,
    ) -> Option<TelemetryFrame> {
        if let Some(gps) = self.pending_gps {
            // The cache is telemetry-only; never feed it back into the EKF.
            let age = sensor_data.timestamp_us.checked_sub(gps.position.t_us);
            let fresh = age.is_some_and(|age| age <= GPS_TELEMETRY_MAX_AGE_US);
            sensor_data.gps_data = fresh.then_some(gps.position.position.map(|v| v as f32));
            sensor_data.gps_velocity_mps = fresh.then_some(gps.velocity.velocity.map(|v| v as f32));
        }
        // No fabricated navigation packet before alignment. Timestamp the state
        // at its last IMU sample, not the time a cached estimate is transmitted.
        sensor_data.timestamp_us = self.core.navigator().estimate_timestamp_us()?;
        Some(TelemetryFrame {
            sequence,
            phase: self.core.state().flight_phase,
            link_ok: self.core.state().link_ok,
            sensor_data,
            vehicle_state: self.core.state().vehicle_state,
            actuator_command,
        })
    }
}

#[cfg(test)]
#[path = "runtime_tests.rs"]
mod tests;

#[cfg(test)]
#[path = "runtime_reset_tests.rs"]
mod reset_tests;
