use crate::link::{LinkCommand, TextCommand};
use monoprop_common::{
    ActuatorCommand, ControlCommand, FlightPhase, LegacyGroundCommand, SensorData, TelemetryFrame,
};
use monoprop_flight_core::controller::SafetyController;
use monoprop_flight_core::navigator::MonopropNavigator;
use monoprop_flight_core::orchestrator::{
    ControlAuthority, FlightCore, GuidanceAuthority, StepOutput,
};
use monoprop_flight_core::scheduler::Scheduler;
use monoprop_flight_core::traits::GuidancePlanner;

#[derive(Debug, Clone, Copy, Default)]
pub struct NoGuidance;

impl GuidancePlanner for NoGuidance {}

pub struct Runtime {
    core: FlightCore<MonopropNavigator, NoGuidance, SafetyController>,
    last_command_sequence: u32,
    pending_link_command: Option<ActuatorCommand>,
    command_timeout_s: f32,
}

impl Runtime {
    pub fn new() -> Self {
        let scheduler = Scheduler::new(100.0, 5.0, 50.0);
        let navigator = MonopropNavigator::default();
        let guidance = NoGuidance;
        let controller = SafetyController;

        let mut core = FlightCore::new(scheduler, navigator, guidance, controller);
        core.set_control_authority(ControlAuthority::External);
        core.set_guidance_authority(GuidanceAuthority::External);

        Self {
            core,
            last_command_sequence: 0,
            pending_link_command: None,
            command_timeout_s: 0.25,
        }
    }

    pub fn apply_command(&mut self, command: ControlCommand) {
        self.last_command_sequence = command.sequence;
        self.pending_link_command = Some(command.actuator_command);
        self.core.set_phase(command.target_phase);
        self.core.set_link_ok(true);
    }

    pub fn apply_legacy_command(&mut self, command: LegacyGroundCommand) {
        self.last_command_sequence = command.seq_id;
        self.pending_link_command = Some(command.first_actuator_command());
        self.core.set_link_ok(true);
    }

    pub fn apply_text_command(&mut self, command: TextCommand, now_s: f32) {
        self.core.set_link_ok(true);

        match command {
            TextCommand::Go => {
                if matches!(
                    self.core.state().flight_phase,
                    FlightPhase::Standby | FlightPhase::Armed | FlightPhase::Landed
                ) {
                    self.core.set_phase(FlightPhase::Hover);
                }
            }
            TextCommand::Land => {
                if matches!(
                    self.core.state().flight_phase,
                    FlightPhase::Ascent | FlightPhase::Hover
                ) {
                    self.core.set_phase(FlightPhase::Descent);
                }
            }
            TextCommand::Kill => {
                self.core.set_phase(FlightPhase::Standby);
                self.core
                    .set_external_command(ActuatorCommand::default(), now_s);
            }
        }
    }

    pub fn handle_link_command(&mut self, command: LinkCommand, now_s: f32) {
        match command {
            LinkCommand::Control(command) => self.apply_command(command),
            LinkCommand::LegacyControl(command) => self.apply_legacy_command(command),
            LinkCommand::Text(command) => self.apply_text_command(command, now_s),
        }
    }

    pub fn step(&mut self, sensor_data: SensorData) -> StepOutput {
        if let Some(command) = self.pending_link_command.take() {
            self.core
                .set_external_command(command, sensor_data.timestamp_s);
        }

        if sensor_data.timestamp_s > 0.0 && self.last_command_sequence > 0 {
            let command_age_s = sensor_data.timestamp_s - self.core.state().last_command_update_s;
            let link_is_fresh = command_age_s <= self.command_timeout_s;
            self.core.set_link_ok(link_is_fresh);

            if !link_is_fresh {
                self.core
                    .set_external_command(ActuatorCommand::default(), sensor_data.timestamp_s);
                if matches!(
                    self.core.state().flight_phase,
                    FlightPhase::Ascent | FlightPhase::Hover
                ) {
                    self.core.set_phase(FlightPhase::Descent);
                }
            }
        } else {
            self.core.set_link_ok(false);
        }

        self.core.step(sensor_data)
    }

    pub fn telemetry(
        &self,
        sequence: u32,
        sensor_data: SensorData,
        actuator_command: ActuatorCommand,
    ) -> TelemetryFrame {
        TelemetryFrame {
            sequence,
            phase: self.core.state().flight_phase,
            link_ok: self.core.state().link_ok,
            sensor_data,
            vehicle_state: self.core.state().vehicle_state,
            actuator_command,
        }
    }
}
