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

pub const DEFAULT_SINGLE_COMMAND_TIMEOUT_US: u64 = CONFIG.link_command_timeout_us;
pub const DEFAULT_MPC_HORIZON_TIMEOUT_US: u64 = (MPC_HORIZON_STEPS as u64) * DEFAULT_MPC_STEP_DT_US;
/// After launch the ground MPC stream has this long to start before link loss.
pub const LAUNCH_LINK_GRACE_US: u64 = CONFIG.link_launch_grace_us;
/// On the ground, a sender silent this long may restart its sequence numbers.
pub const SEQUENCE_RESET_US: u64 = CONFIG.link_sequence_reset_us;

#[derive(Debug, Clone, Copy, Default)]
pub struct NoGuidance;

impl GuidancePlanner for NoGuidance {}

#[derive(Debug, Clone, Copy)]
enum PendingCommand {
    Single {
        sequence: u32,
        command: ActuatorCommand,
        received_us: u64,
    },
    Mpc {
        command: LegacyGroundCommand,
        received_us: u64,
    },
}

/// Why a binary control frame was not applied. Counted for link diagnostics.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CommandRejection {
    /// Non-finite value, or throttle outside the normalized `[0, 1]` unit.
    Invalid,
    /// Sequence number not greater than the last accepted one (replay/reorder).
    StaleSequence,
    /// `target_phase` disagrees with the vehicle's phase.
    PhaseMismatch,
    /// A termination is latched; only `ResetTermination` clears it.
    Terminated,
    /// The link-loss fallback owns the vehicle until it lands or terminates.
    LinkLossActive,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CommandStats {
    pub accepted: u32,
    pub invalid: u32,
    pub stale_sequence: u32,
    pub phase_mismatch: u32,
    pub refused: u32,
}

// Maximum age when a GPS event is queued for transmission, measured from receiver receipt.
// Single-use events preserve the existing Postcard schema without making cached fixes fresh.
const GPS_TELEMETRY_MAX_AGE_US: u64 = 100_000;

pub struct Runtime {
    pending_gps: Option<monoprop_flight_core::gps::LocalGps>,
    core: FlightCore<MonopropNavigator, NoGuidance, SafetyController>,
    /// Last accepted binary command sequence (`ControlCommand::sequence` or
    /// `LegacyGroundCommand::seq_id`; one counter for both).
    last_command_sequence: Option<u32>,
    /// Receipt time of the last accepted binary command. Only these refresh
    /// link freshness; text commands never do.
    last_valid_command_us: Option<u64>,
    pending_command: Option<PendingCommand>,
    active_is_mpc_horizon: bool,
    command_timeout_us: u64,
    mpc_horizon_timeout_us: u64,
    mpc_step_dt_us: u64,
    stats: CommandStats,
}

impl Default for Runtime {
    fn default() -> Self {
        Self::new()
    }
}

fn phases_compatible(target: FlightPhase, current: FlightPhase) -> bool {
    // Automatic in-flight transitions (Ascent -> Hover, -> Descent) can race
    // the ground's view by a packet or two; any flying phase may command any
    // other flying phase's actuators. Nothing crosses the ground/flight line.
    target == current || (target.is_flying() && current.is_flying())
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
        core.set_launch_link_grace_us(LAUNCH_LINK_GRACE_US);

        Self {
            pending_gps: None,
            core,
            last_command_sequence: None,
            last_valid_command_us: None,
            pending_command: None,
            active_is_mpc_horizon: false,
            command_timeout_us: DEFAULT_SINGLE_COMMAND_TIMEOUT_US,
            mpc_horizon_timeout_us: DEFAULT_MPC_HORIZON_TIMEOUT_US,
            mpc_step_dt_us: DEFAULT_MPC_STEP_DT_US,
            stats: CommandStats::default(),
        }
    }

    pub fn core(&self) -> &FlightCore<MonopropNavigator, NoGuidance, SafetyController> {
        &self.core
    }

    pub fn core_mut(&mut self) -> &mut FlightCore<MonopropNavigator, NoGuidance, SafetyController> {
        &mut self.core
    }

    pub fn command_stats(&self) -> CommandStats {
        self.stats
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

    /// Forget the sequence baseline so a restarted ground station is accepted.
    fn reset_command_tracking(&mut self) {
        self.pending_command = None;
        self.active_is_mpc_horizon = false;
        self.last_command_sequence = None;
        self.last_valid_command_us = None;
    }

    /// Gates shared by both binary command types. On success the sequence
    /// baseline and freshness clock advance; nothing else changes.
    fn admit(
        &mut self,
        sequence: u32,
        target_phase: Option<FlightPhase>,
        valid: bool,
        now_us: u64,
    ) -> Result<(), CommandRejection> {
        let result = self.check_admission(sequence, target_phase, valid, now_us);
        match result {
            Ok(()) => {
                self.stats.accepted = self.stats.accepted.wrapping_add(1);
                self.last_command_sequence = Some(sequence);
                self.last_valid_command_us = Some(now_us);
            }
            Err(CommandRejection::Invalid) => {
                self.stats.invalid = self.stats.invalid.wrapping_add(1)
            }
            Err(CommandRejection::StaleSequence) => {
                self.stats.stale_sequence = self.stats.stale_sequence.wrapping_add(1)
            }
            Err(CommandRejection::PhaseMismatch) => {
                self.stats.phase_mismatch = self.stats.phase_mismatch.wrapping_add(1)
            }
            Err(_) => self.stats.refused = self.stats.refused.wrapping_add(1),
        }
        result
    }

    fn check_admission(
        &self,
        sequence: u32,
        target_phase: Option<FlightPhase>,
        valid: bool,
        now_us: u64,
    ) -> Result<(), CommandRejection> {
        if !valid {
            return Err(CommandRejection::Invalid);
        }
        let state = self.core.state();
        if state.flight_terminated {
            return Err(CommandRejection::Terminated);
        }
        if self.core.link_loss().is_some() {
            return Err(CommandRejection::LinkLossActive);
        }
        if let Some(target) = target_phase
            && !phases_compatible(target, state.flight_phase)
        {
            return Err(CommandRejection::PhaseMismatch);
        }
        if let Some(last) = self.last_command_sequence
            && sequence <= last
        {
            // In flight, sequences must strictly increase. On the ground a long
            // silence means the sender restarted; accept its new numbering.
            let quiet_us = self
                .last_valid_command_us
                .map_or(u64::MAX, |t| now_us.saturating_sub(t));
            if state.flight_phase.is_flying() || quiet_us < SEQUENCE_RESET_US {
                return Err(CommandRejection::StaleSequence);
            }
        }
        Ok(())
    }

    /// Single-step binary command. Never changes the flight phase.
    pub fn apply_command(
        &mut self,
        command: ControlCommand,
        now_us: u64,
    ) -> Result<(), CommandRejection> {
        self.admit(
            command.sequence,
            Some(command.target_phase),
            command.is_valid(),
            now_us,
        )?;
        self.pending_command = Some(PendingCommand::Single {
            sequence: command.sequence,
            command: command.actuator_command,
            received_us: now_us,
        });
        Ok(())
    }

    /// Ground MPC horizon. Carries no phase; never changes the flight phase.
    pub fn apply_legacy_command(
        &mut self,
        command: LegacyGroundCommand,
        now_us: u64,
    ) -> Result<(), CommandRejection> {
        self.admit(command.seq_id, None, command.is_valid(), now_us)?;
        self.pending_command = Some(PendingCommand::Mpc {
            command,
            received_us: now_us,
        });
        Ok(())
    }

    /// Operator commands. These are the only way to change phase. They never
    /// refresh link freshness: only valid binary control frames do.
    pub fn apply_text_command(&mut self, command: TextCommand, now_us: u64) {
        match command {
            TextCommand::ResetEkf => match self.core.reset_navigation(now_us) {
                Ok(()) => {
                    self.pending_gps = None;
                    self.reset_command_tracking();
                    log::info!(
                        "EKF reset accepted: Standby; collecting new alignment and GPS origin"
                    );
                }
                Err(reason) => log::warn!("EKF reset rejected: {:?}", reason),
            },
            TextCommand::Ready => {
                let _ = self.core.ready(now_us);
            }
            TextCommand::Arm => {
                let _ = self.core.arm(now_us);
            }
            TextCommand::Disarm => {
                let _ = self.core.disarm(now_us);
            }
            TextCommand::Launch => {
                if let Err(reason) = self.core.launch(now_us) {
                    log::warn!("launch rejected: {:?}", reason);
                } else {
                    // Commands queued before launch belong to the ground phase.
                    self.pending_command = None;
                    self.active_is_mpc_horizon = false;
                }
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
                self.core.abort(now_us);
            }
            TextCommand::Kill => {
                self.pending_command = None;
                self.active_is_mpc_horizon = false;
                self.core.kill(now_us);
            }
            TextCommand::ResetTermination => match self.core.reset_termination(now_us) {
                Ok(()) => {
                    self.reset_command_tracking();
                    log::info!("termination reset: Standby");
                }
                Err(reason) => log::warn!("termination reset rejected: {:?}", reason),
            },
            TextCommand::MissionStandard => {
                let _ = self.core.set_mission_mode(MissionMode::Standard);
            }
            TextCommand::MissionTetheredHover => {
                let _ = self.core.set_mission_mode(MissionMode::TetheredHover);
            }
        }
    }

    pub fn handle_link_command(&mut self, command: LinkCommand, now_us: u64) {
        match command {
            LinkCommand::Control(command) => {
                let _ = self.apply_command(command, now_us);
            }
            LinkCommand::LegacyControl(command) => {
                let _ = self.apply_legacy_command(command, now_us);
            }
            LinkCommand::Text(command) => self.apply_text_command(command, now_us),
        }
    }

    pub fn step(&mut self, sensor_data: SensorData) -> StepOutput {
        let now_us = sensor_data.timestamp_us;

        if let Some(pending) = self.pending_command.take() {
            let installed = match pending {
                PendingCommand::Single {
                    sequence,
                    command,
                    received_us,
                } => self
                    .core
                    .set_mpc_sequence(monoprop_common::MpcCommandSequence::hold(
                        sequence,
                        command,
                        received_us,
                        self.command_timeout_us,
                    ))
                    .map(|()| false),
                PendingCommand::Mpc {
                    command,
                    received_us,
                } => self
                    .core
                    .set_mpc_sequence(command.to_mpc_sequence(received_us, self.mpc_step_dt_us))
                    .map(|()| true),
            };
            if let Ok(is_mpc) = installed {
                self.active_is_mpc_horizon = is_mpc;
            }
        }

        // Freshness for telemetry: the age of the last accepted binary frame.
        // In flight the core itself drops expired commands and engages the
        // link-loss fallback (see FlightCore::supervise_external_link).
        let timeout_us = if self.active_is_mpc_horizon {
            self.mpc_horizon_timeout_us
        } else {
            self.command_timeout_us
        };
        let fresh = self
            .last_valid_command_us
            .is_some_and(|t| now_us >= t && now_us - t <= timeout_us);
        self.core
            .set_link_ok(fresh && self.core.link_loss().is_none());

        let out = self.core.step(sensor_data);
        if self.core.link_loss().is_some() {
            self.core.set_link_ok(false);
        }
        out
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
