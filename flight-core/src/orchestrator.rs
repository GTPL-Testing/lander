use crate::scheduler::Scheduler;
use crate::state::{ActuatorCommand, ControlLoopState, FlightPhase, SensorData, VehicleState};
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
    control_authority: ControlAuthority,
    guidance_authority: GuidanceAuthority,
}

impl<N, G, C> FlightCore<N, G, C>
where
    N: Navigator,
    G: GuidancePlanner,
    C: Controller,
{
    pub fn new(scheduler: Scheduler, navigator: N, guidance: G, controller: C) -> Self {
        Self {
            state: ControlLoopState::default(),
            scheduler,
            navigator,
            guidance,
            controller,
            control_authority: ControlAuthority::External,
            guidance_authority: GuidanceAuthority::External,
        }
    }

    pub fn state(&self) -> &ControlLoopState {
        &self.state
    }

    pub fn set_phase(&mut self, phase: FlightPhase) {
        self.state.flight_phase = phase;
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

    pub fn set_external_command(&mut self, command: ActuatorCommand, now_s: f32) {
        self.state.last_command = command;
        self.state.last_command_update_s = now_s;
    }

    pub fn step(&mut self, sensor_data: SensorData) -> StepOutput {
        let now_s = sensor_data.timestamp_s;

        if self.state.start_time_s == 0.0 {
            self.state.start_time_s = now_s;
        }

        if sensor_data.gps_data.is_some() || sensor_data.uwb_data.is_some() {
            self.state.last_position_update_s = now_s;
        }

        if self
            .scheduler
            .sensor_due(self.state.last_sensor_update_s, now_s)
        {
            let dt_s = self
                .scheduler
                .sensor_dt(self.state.last_sensor_update_s, now_s);
            let in_prelaunch = matches!(
                self.state.flight_phase,
                FlightPhase::Standby | FlightPhase::Armed
            );

            if let Some(vehicle_state) = self.navigator.update(&sensor_data, dt_s, in_prelaunch) {
                self.state.vehicle_state = vehicle_state;
                self.state.last_navigation_update_s = now_s;
            }

            self.state.last_sensor_update_s = now_s;
        }

        if self
            .scheduler
            .guidance_due(self.state.last_guidance_update_s, now_s)
            && self.guidance_authority == GuidanceAuthority::Onboard
        {
            self.guidance
                .update(&self.state.vehicle_state, self.state.flight_phase, now_s);
            self.state.last_guidance_update_s = now_s;
        } else if self
            .scheduler
            .guidance_due(self.state.last_guidance_update_s, now_s)
        {
            self.state.last_guidance_update_s = now_s;
        }

        if self
            .scheduler
            .control_due(self.state.last_control_update_s, now_s)
            && self.control_authority == ControlAuthority::Onboard
        {
            self.state.last_command = self.controller.update(
                &self.state.vehicle_state,
                self.state.flight_phase,
                now_s - self.state.last_control_update_s,
            );
            self.state.last_command_update_s = now_s;
            self.state.last_control_update_s = now_s;
        } else if self
            .scheduler
            .control_due(self.state.last_control_update_s, now_s)
        {
            self.state.last_control_update_s = now_s;
        }

        StepOutput {
            state: self.state.vehicle_state,
            phase: self.state.flight_phase,
            actuator_command: self.state.last_command,
        }
    }
}
