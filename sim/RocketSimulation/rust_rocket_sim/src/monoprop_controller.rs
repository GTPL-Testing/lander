//! Everything that flies Monoprop, for the `--plant monoprop` sim: the firmware's own flight state
//! machine (`FlightCore`, which runs on the Teensy) and the laptop's own MPC and target logic
//! (`ground_control`). Only the radio and the sensors are replaced.
//!
//! - Navigation is the true state, so a failed flight here is a GNC failure, not an avionics one.
//! - The radio and the solver are a fixed delay, [`LINK_DELAY_S`]. The MPC's real time budget is
//!   lifted so that a run gives the same answer on a busy computer as on an idle one.
//! - The firmware has no height sensor today, so on the real vehicle the Standard mission cannot
//!   launch and Descent never declares Landed. The sim says height is trusted, to fly the whole
//!   mission.

use crate::monoprop::Monoprop;
use ground_control::{
    config::Config,
    mpc_crate::{Mpc, N, setpoint},
    protocol::Sample,
    station::Station,
};
use monoprop_common::{ActuatorCommand, FlightPhase, ImuData, LegacyGroundCommand, SensorData, TelemetryFrame, VehicleState};
use monoprop_flight_core::{
    config::CONFIG,
    controller::SafetyController,
    orchestrator::FlightCore,
    scheduler::Scheduler,
    traits::{GuidancePlanner, Navigator},
};
use std::time::Instant;

const GROUND_TOML: &str = include_str!("../../../../vehicles/monoprop/ground-control/ground.toml");

/// Telemetry sample taken to its command reaching the vehicle [s]: the 30 ms solver budget in
/// ground.toml. TODO: measure the radio's share.
pub const LINK_DELAY_S: f64 = 0.03;

/// Hands the firmware the true state in place of its estimator.
struct TruthNavigator(VehicleState);

impl Navigator for TruthNavigator {
    fn update(&mut self, _: &SensorData, _: f32, _: bool) -> Option<VehicleState> {
        Some(self.0)
    }
    fn is_ready(&self) -> bool {
        true
    }
}

/// The laptop does the guidance, as on the real vehicle.
struct NoGuidance;
impl GuidancePlanner for NoGuidance {}

pub struct MonopropController {
    core: FlightCore<TruthNavigator, NoGuidance, SafetyController>,
    pub config: Config,
    station: Station,
    solver: Mpc,
    solver_generation: u64,
    next_solve_us: u64,
    in_transit: Option<(u64, LegacyGroundCommand)>,
    sequence: u32,
}

pub fn ground_config() -> Config {
    let mut config: Config = toml::from_str(GROUND_TOML).expect("ground.toml is invalid");
    // Wall-clock limit: the iteration limit stops the solver instead (see the module notes).
    config.vehicle.mpc_budget_ms = 10_000;
    config
}

impl MonopropController {
    pub fn new() -> Self {
        let config = ground_config();
        let scheduler = Scheduler::new(
            CONFIG.imu_rate_hz as f32,
            CONFIG.control_guidance_rate_hz as f32,
            CONFIG.control_rate_hz as f32,
        );
        let mut core = FlightCore::new(scheduler, TruthNavigator(VehicleState::default()), NoGuidance, SafetyController);
        core.set_height_source_ok(true);
        Self {
            core,
            solver: Mpc::new(config.vehicle.clone()),
            station: Station::default(),
            config,
            solver_generation: 0,
            next_solve_us: 0,
            in_transit: None,
            sequence: 0,
        }
    }

    pub fn phase(&self) -> FlightPhase {
        self.core.state().flight_phase
    }

    pub fn terminated(&self) -> Option<String> {
        self.core.state().termination_reason.map(|reason| format!("{reason:?}"))
    }

    /// Where the ground station is steering to.
    pub fn target(&self) -> [f64; 3] {
        self.station.setpoint(&self.config)
    }

    /// The operator's `ready`, `arm`, `launch`. `throttle` is what the motors already run at: zero
    /// on the pad, hover for a start in the air.
    pub fn launch(&mut self, now_us: u64, throttle: f32) {
        self.core.ready(now_us).expect("ready refused");
        self.core.arm(now_us).expect("arm refused");
        self.core.launch(now_us).expect("launch refused");
        self.core.state_mut().last_command.thrust_norm = throttle;
    }

    /// The operator's `land`.
    pub fn land(&mut self, now_us: u64) {
        let _ = self.core.land(now_us);
    }

    /// One 100 Hz firmware tick, and the ground station's work when it is due. Returns what the
    /// firmware sends to the motors and servos.
    pub fn step(&mut self, body: &Monoprop, now_us: u64) -> ActuatorCommand {
        let f = |v: nalgebra::Vector3<f64>| [v.x as f32, v.y as f32, v.z as f32];
        let q = body.attitude.quaternion();
        let state = VehicleState {
            position_m: f(body.reported_position()),
            velocity_mps: f(body.velocity),
            attitude_quat: [q.w as f32, q.i as f32, q.j as f32, q.k as f32],
            angular_velocity_rps: f(body.ang_vel),
            ..VehicleState::default()
        };
        self.core.navigator_mut().0 = state;

        if let Some((arrival, command)) = self.in_transit
            && now_us >= arrival
        {
            self.in_transit = None;
            let _ = self.core.set_mpc_sequence(command.to_default_mpc_sequence(now_us));
        }
        let sensor_data = SensorData {
            timestamp_us: now_us,
            imu_data: Some(ImuData::default()), // only its presence matters: navigation is the truth
            lidar_range_m: Some(state.position_m[2]),
            ..SensorData::default()
        };
        let out = self.core.step(sensor_data);

        let frame = TelemetryFrame { phase: out.phase, link_ok: true, sensor_data, vehicle_state: state, actuator_command: out.actuator_command, ..Default::default() };
        self.station.accept(Sample { nav: frame.as_legacy(), modern: Some(frame), received: Instant::now() });
        if out.phase.is_flying() && now_us >= self.next_solve_us && self.in_transit.is_none() {
            self.next_solve_us = now_us + (1e6 / self.config.control_rate_hz) as u64;
            // The ground station starts a fresh solver whenever the flight phase changes
            if self.solver_generation != self.station.generation {
                self.solver = Mpc::new(self.config.vehicle.clone());
                self.solver_generation = self.station.generation;
            }
            let sample = self.station.latest.as_ref().expect("a sample was just accepted");
            self.solver.set_throttle(Some(out.actuator_command.thrust_norm as f64));
            let weight = [self.config.vehicle.mass_kg * vehicle::G0; N];
            match self.solver.solve(&sample.state(), &setpoint(self.target()), &weight, now_us) {
                Ok(mut solution) => {
                    solution.command.seq_id = self.sequence;
                    self.sequence += 1;
                    self.in_transit = Some((now_us + (LINK_DELAY_S * 1e6) as u64, solution.command));
                }
                Err(error) => eprintln!("Monoprop MPC: {error}"),
            }
        }
        out.actuator_command
    }
}
