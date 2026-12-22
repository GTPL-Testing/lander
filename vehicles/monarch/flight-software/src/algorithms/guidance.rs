use std::sync::mpsc::{self, Receiver, Sender, TryRecvError};
use std::thread::JoinHandle;

use super::landing::CopLanding;
use super::{GuidanceInput, GuidanceOutcome, GuidancePlanner};
use crate::state::FlightPhase;
use crate::vehicle::VehicleParameters;

#[allow(dead_code)]
pub struct Lossless {
    pub max_velocity: f64,
    pub dry_mass: f64,
    pub alpha: f64,
    pub lower_thrust_bound: f64,
    pub upper_thrust_bound: f64,
    pub tvc_range_rad: f64,
    pub coarse_delta_t: f64,
    pub fine_delta_t: f64,
    pub coarse_line_search_delta_t: f64,
    pub fine_line_search_delta_t: f64,
    pub glide_slope: f64,
    pub use_glide_slope: bool,
    pub flip_glide_slope: bool,
    /// Wall-clock budget for one solve [s] (rust_lossless checks it between attempts).
    pub timeout_s: f64,
}

impl Lossless {
    pub fn new() -> Self {
        let vehicle = VehicleParameters::default();
        let max_velocity = vehicle.ascent_max_velocity_m_s;
        let dry_mass = vehicle.dry_mass_kg();
        // Engine bank alpha (Isp from the vehicle crate), same as the FSM's mass model.
        let alpha = vehicle.engines[0].propulsion.alpha();
        let lower_thrust_bound = vehicle.min_thrust_n();
        let upper_thrust_bound = vehicle.max_thrust_n();
        let tvc_range_rad = vehicle.tvc.max_angle_rad;
        let coarse_delta_t = 0.5;
        let fine_delta_t = 0.2;
        let coarse_line_search_delta_t = 0.5;
        let fine_line_search_delta_t = 0.2;
        let glide_slope = 0.05_f64.to_radians();
        let use_glide_slope = true;
        let flip_glide_slope = true;
        let timeout_s = rust_lossless::LosslessSolver::default().timeout;

        Self {
            max_velocity,
            dry_mass,
            alpha,
            lower_thrust_bound,
            upper_thrust_bound,
            tvc_range_rad,
            coarse_delta_t,
            fine_delta_t,
            coarse_line_search_delta_t,
            fine_line_search_delta_t,
            glide_slope,
            use_glide_slope,
            flip_glide_slope,
            timeout_s,
        }
    }

    pub fn solve(&mut self, current_position: [f64; 3], current_velocity: [f64; 3], target_position: [f64; 3], propellant_mass: f64) -> Option<rust_lossless::TrajectoryResult> {
        let mut solver = rust_lossless::LosslessSolver {
            landing_point: target_position,
            initial_position: current_position,
            initial_velocity: current_velocity,
            max_velocity: self.max_velocity,
            dry_mass: self.dry_mass,
            fuel_mass: propellant_mass,
            alpha: self.alpha,
            lower_thrust_bound: self.lower_thrust_bound,
            upper_thrust_bound: self.upper_thrust_bound,
            tvc_range_rad: self.tvc_range_rad,
            coarse_line_search_delta_t: self.coarse_line_search_delta_t,
            fine_line_search_delta_t: self.fine_line_search_delta_t,
            coarse_delta_t: self.coarse_delta_t,
            fine_delta_t: self.fine_delta_t,
            use_bottom_glide_slope: self.use_glide_slope,
            use_top_glide_slope: self.use_glide_slope,
            glide_slope: self.glide_slope,
            N: 20,
            timeout: self.timeout_s,
            ..Default::default()
        };

        let result = solver.solve();
        if std::env::var_os("GTPL_NOV17_TRACE").is_some() {
            let tof = result.trajectory.as_ref().map(|t| t.time_of_flight_s);
            eprintln!(
                "NOV17_GUIDANCE wall={} budget={} coarse={} fine={} tof={tof:?} position={current_position:?} velocity={current_velocity:?}",
                result.total_metrics.wall_time_s, solver.timeout,
                result.coarse_metrics.attempts, result.fine_metrics.attempts,
            );
        }
        result.trajectory
    }
}

impl GuidancePlanner for Lossless {
    fn plan(&mut self, input: &GuidanceInput) -> GuidanceOutcome {
        self.max_velocity = input.max_velocity_m_s;
        self.dry_mass = input.dry_mass_kg;
        match self.solve(input.position, input.velocity, input.target, input.mass_kg - input.dry_mass_kg) {
            Some(result) => GuidanceOutcome::Ready { trajectory: result.into(), planned_at: input.time },
            None => GuidanceOutcome::Failed,
        }
    }
}

/// Monarch's guidance: CoP-SOCP lands, LCvx climbs. CoP-SOCP is a landing planner (it ends at rest on
/// the pad and stays above it), so it has no ascent mode.
///
/// CoP-SOCP refuses a landing it cannot prove flyable, for example one that starts tilted past its
/// limit. LCvx plans the descent then, and CoP-SOCP is tried again at the next replan.
pub struct FlightGuidance {
    pub lossless: Lossless,
    pub landing: CopLanding,
}

impl FlightGuidance {
    pub fn new() -> Self {
        Self { lossless: Lossless::new(), landing: CopLanding::new() }
    }
}

impl GuidancePlanner for FlightGuidance {
    fn plan(&mut self, input: &GuidanceInput) -> GuidanceOutcome {
        if input.phase == FlightPhase::Descent {
            match self.landing.plan(input) {
                GuidanceOutcome::Failed => {}
                outcome => return outcome,
            }
        }
        self.lossless.plan(input)
    }
}

/// Runs a guidance planner on its own thread so a slow solve cannot stall the control loop (IMU
/// handling, termination checks and MPC keep running at their rates). `plan` starts a solve when
/// none is running and returns `Pending` until it finishes; the result carries the time of the state
/// it was planned from. The flight binary uses this; the simulator models the delay instead, so runs
/// stay deterministic.
pub struct AsyncGuidance {
    requests: Option<Sender<GuidanceInput>>,
    results: Receiver<(u32, GuidanceOutcome)>,
    worker: Option<JoinHandle<()>>,
    busy: bool,
}

impl AsyncGuidance {
    pub fn new<P: GuidancePlanner + Send + 'static>(mut planner: P) -> Self {
        let (request_tx, request_rx) = mpsc::channel::<GuidanceInput>();
        let (result_tx, result_rx) = mpsc::channel();
        let worker = std::thread::Builder::new()
            .name("guidance".into())
            .spawn(move || {
                for request in request_rx {
                    if result_tx.send((request.phase_id, planner.plan(&request))).is_err() {
                        break;
                    }
                }
            })
            .expect("failed to start the guidance thread");
        Self { requests: Some(request_tx), results: result_rx, worker: Some(worker), busy: false }
    }

    /// True while a solve is running.
    pub fn is_busy(&self) -> bool {
        self.busy
    }
}

impl GuidancePlanner for AsyncGuidance {
    fn plan(&mut self, input: &GuidanceInput) -> GuidanceOutcome {
        if self.busy {
            match self.results.try_recv() {
                Ok((phase_id, outcome)) => {
                    self.busy = false;
                    if phase_id == input.phase_id {
                        return outcome;
                    }
                    // Planned for a phase that is over: drop it and plan for this one.
                }
                Err(TryRecvError::Empty) => return GuidanceOutcome::Pending,
                Err(TryRecvError::Disconnected) => {
                    self.busy = false;
                    return GuidanceOutcome::Failed;
                }
            }
        }
        match self.requests.as_ref().map(|tx| tx.send(input.clone())) {
            Some(Ok(())) => {
                self.busy = true;
                GuidanceOutcome::Pending
            }
            _ => GuidanceOutcome::Failed,
        }
    }
}

impl Drop for AsyncGuidance {
    fn drop(&mut self) {
        // Closing the request channel ends the worker after its current solve.
        self.requests = None;
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::algorithms::{Planner, Trajectory};
    use nalgebra::{UnitQuaternion, Vector3};
    use std::time::{Duration, Instant};

    fn input(phase: FlightPhase, position: [f64; 3], time: f64, phase_id: u32) -> GuidanceInput {
        GuidanceInput {
            time,
            phase,
            phase_id,
            position,
            velocity: [0.0; 3],
            attitude: UnitQuaternion::identity(),
            angular_velocity: Vector3::zeros(),
            mass_kg: 72.0,
            dry_mass_kg: 55.88,
            target: [0.0, 0.0, if phase == FlightPhase::Descent { 1.5 } else { 50.0 }],
            max_velocity_m_s: 15.0,
        }
    }

    /// A planner that takes `delay` and returns a one-point trajectory at the requested position.
    struct Slow {
        delay: Duration,
    }

    impl GuidancePlanner for Slow {
        fn plan(&mut self, input: &GuidanceInput) -> GuidanceOutcome {
            std::thread::sleep(self.delay);
            let trajectory = Trajectory { positions: vec![input.position], time_of_flight_s: 1.0, ..Default::default() };
            GuidanceOutcome::Ready { trajectory, planned_at: input.time }
        }
    }

    fn wait(guidance: &mut AsyncGuidance, input: &GuidanceInput) -> (Trajectory, f64) {
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            match guidance.plan(input) {
                GuidanceOutcome::Ready { trajectory, planned_at } => return (trajectory, planned_at),
                GuidanceOutcome::Pending => assert!(Instant::now() < deadline, "no result"),
                other => panic!("{other:?}"),
            }
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    #[test]
    fn a_slow_solve_does_not_block_the_caller() {
        let mut guidance = AsyncGuidance::new(Slow { delay: Duration::from_millis(200) });
        let start = Instant::now();
        assert!(matches!(guidance.plan(&input(FlightPhase::Descent, [1.0, 2.0, 3.0], 5.0, 1)), GuidanceOutcome::Pending));
        assert!(matches!(guidance.plan(&input(FlightPhase::Descent, [9.0; 3], 5.1, 1)), GuidanceOutcome::Pending));
        assert!(start.elapsed() < Duration::from_millis(50), "plan() must return immediately");
        let (trajectory, planned_at) = wait(&mut guidance, &input(FlightPhase::Descent, [9.0; 3], 5.3, 1));
        assert_eq!(planned_at, 5.0, "the result is stamped with its request time");
        assert_eq!(trajectory.positions[0], [1.0, 2.0, 3.0], "planned from the requested state");
        assert!(!guidance.is_busy());
    }

    #[test]
    fn a_plan_for_an_earlier_phase_is_dropped() {
        let mut guidance = AsyncGuidance::new(Slow { delay: Duration::from_millis(50) });
        guidance.plan(&input(FlightPhase::Ascent, [1.0; 3], 5.0, 1));
        let (trajectory, planned_at) = wait(&mut guidance, &input(FlightPhase::Descent, [2.0; 3], 6.0, 2));
        assert_eq!((trajectory.positions[0], planned_at), ([2.0; 3], 6.0));
    }

    fn planner_of(guidance: &mut FlightGuidance, input: &GuidanceInput) -> Planner {
        let mut outcome = guidance.plan(input);
        if matches!(outcome, GuidanceOutcome::Pending) {
            outcome = guidance.plan(input);
        }
        match outcome {
            GuidanceOutcome::Ready { trajectory, .. } => trajectory.planner,
            other => panic!("no trajectory: {other:?}"),
        }
    }

    #[test]
    fn cop_socp_lands_and_lcvx_climbs() {
        let mut guidance = FlightGuidance::new();
        assert_eq!(planner_of(&mut guidance, &input(FlightPhase::Ascent, [0.0, 0.0, 1.5], 0.0, 1)), Planner::Lcvx);
        assert_eq!(planner_of(&mut guidance, &input(FlightPhase::Descent, [1.0, 0.0, 50.0], 20.0, 2)), Planner::CopSocp);
    }

    #[test]
    fn lcvx_backs_up_a_landing_cop_socp_refuses() {
        let mut guidance = FlightGuidance::new();
        let mut tilted = input(FlightPhase::Descent, [1.0, 0.0, 50.0], 20.0, 1);
        tilted.attitude = UnitQuaternion::from_euler_angles(25f64.to_radians(), 0.0, 0.0);
        assert_eq!(planner_of(&mut guidance, &tilted), Planner::Lcvx);
        // Upright again a second later, in the same descent: back to CoP-SOCP.
        assert_eq!(planner_of(&mut guidance, &input(FlightPhase::Descent, [1.0, 0.0, 49.0], 21.0, 1)), Planner::CopSocp);
    }
}
