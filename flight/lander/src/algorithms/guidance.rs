use std::sync::mpsc::{self, Receiver, Sender, TryRecvError};
use std::thread::JoinHandle;

use super::{GuidanceOutcome, GuidancePlanner};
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
    fn solve(&mut self, current_position: [f64; 3], current_velocity: [f64; 3], target_position: [f64; 3], propellant_mass: f64) -> Option<rust_lossless::TrajectoryResult> {
        self.solve(current_position, current_velocity, target_position, propellant_mass)
    }

    fn configure(&mut self, max_velocity: f64, lower_thrust_bound: f64, dry_mass: f64) {
        self.max_velocity = max_velocity;
        self.lower_thrust_bound = lower_thrust_bound;
        self.dry_mass = dry_mass;
    }
}

struct GuidanceRequest {
    position: [f64; 3],
    velocity: [f64; 3],
    target: [f64; 3],
    propellant_mass: f64,
    configuration: Option<(f64, f64, f64)>,
    planned_at: f64,
}

/// Runs a guidance planner on its own thread so a slow solve cannot stall the control loop (IMU
/// handling, termination checks and MPC keep running at their rates). `plan` starts a solve when
/// none is running and returns `Pending` until it finishes; the result carries the time of the state
/// it was planned from. The flight binary uses this; the simulator keeps the synchronous planner so
/// runs stay deterministic.
pub struct AsyncGuidance {
    requests: Option<Sender<GuidanceRequest>>,
    results: Receiver<(Option<rust_lossless::TrajectoryResult>, f64, [f64; 3])>,
    worker: Option<JoinHandle<()>>,
    busy: bool,
    configuration: Option<(f64, f64, f64)>,
}

impl AsyncGuidance {
    pub fn new<P: GuidancePlanner + Send + 'static>(mut planner: P) -> Self {
        let (request_tx, request_rx) = mpsc::channel::<GuidanceRequest>();
        let (result_tx, result_rx) = mpsc::channel();
        let worker = std::thread::Builder::new()
            .name("guidance".into())
            .spawn(move || {
                for request in request_rx {
                    if let Some((max_velocity, lower_thrust, dry_mass)) = request.configuration {
                        planner.configure(max_velocity, lower_thrust, dry_mass);
                    }
                    let trajectory = planner.solve(request.position, request.velocity, request.target, request.propellant_mass);
                    if result_tx.send((trajectory, request.planned_at, request.target)).is_err() {
                        break;
                    }
                }
            })
            .expect("failed to start the guidance thread");
        Self { requests: Some(request_tx), results: result_rx, worker: Some(worker), busy: false, configuration: None }
    }

    /// True while a solve is running.
    pub fn is_busy(&self) -> bool {
        self.busy
    }
}

impl GuidancePlanner for AsyncGuidance {
    /// Blocking solve (for callers that want one); `plan` is the non-blocking path.
    fn solve(&mut self, current_position: [f64; 3], current_velocity: [f64; 3], target_position: [f64; 3], propellant_mass: f64) -> Option<rust_lossless::TrajectoryResult> {
        loop {
            match self.plan(current_position, current_velocity, target_position, propellant_mass, 0.0) {
                GuidanceOutcome::Ready { trajectory, .. } => return Some(trajectory),
                GuidanceOutcome::Failed => return None,
                GuidanceOutcome::Pending => std::thread::sleep(std::time::Duration::from_millis(1)),
            }
        }
    }

    fn configure(&mut self, max_velocity: f64, lower_thrust_bound: f64, dry_mass: f64) {
        self.configuration = Some((max_velocity, lower_thrust_bound, dry_mass));
    }

    fn plan(&mut self, current_position: [f64; 3], current_velocity: [f64; 3], target_position: [f64; 3], propellant_mass: f64, now: f64) -> GuidanceOutcome {
        if self.busy {
            return match self.results.try_recv() {
                Ok((trajectory, planned_at, target)) => {
                    self.busy = false;
                    match trajectory {
                        Some(trajectory) => GuidanceOutcome::Ready { trajectory, planned_at, target },
                        None => GuidanceOutcome::Failed,
                    }
                }
                Err(TryRecvError::Empty) => GuidanceOutcome::Pending,
                Err(TryRecvError::Disconnected) => {
                    self.busy = false;
                    GuidanceOutcome::Failed
                }
            };
        }
        let request = GuidanceRequest {
            position: current_position,
            velocity: current_velocity,
            target: target_position,
            propellant_mass,
            configuration: self.configuration,
            planned_at: now,
        };
        match self.requests.as_ref().map(|tx| tx.send(request)) {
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
    use std::time::{Duration, Instant};

    /// A planner that takes `delay` and returns a one-point trajectory at the requested position.
    struct Slow {
        delay: Duration,
    }

    impl GuidancePlanner for Slow {
        fn solve(&mut self, p: [f64; 3], _: [f64; 3], _: [f64; 3], _: f64) -> Option<rust_lossless::TrajectoryResult> {
            std::thread::sleep(self.delay);
            Some(rust_lossless::TrajectoryResult {
                positions: vec![p],
                velocities: vec![[0.0; 3]],
                masses: vec![1.0],
                thrusts: vec![[0.0, 0.0, 9.81]],
                sigmas: Vec::new(),
                time_of_flight_s: 1.0,
            })
        }
    }

    #[test]
    fn a_slow_solve_does_not_block_the_caller() {
        let mut guidance = AsyncGuidance::new(Slow { delay: Duration::from_millis(200) });
        let start = Instant::now();
        assert!(matches!(guidance.plan([1.0, 2.0, 3.0], [0.0; 3], [0.0; 3], 10.0, 5.0), GuidanceOutcome::Pending));
        assert!(matches!(guidance.plan([9.0; 3], [0.0; 3], [0.0; 3], 10.0, 5.1), GuidanceOutcome::Pending));
        assert!(start.elapsed() < Duration::from_millis(50), "plan() must return immediately");
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            match guidance.plan([9.0; 3], [0.0; 3], [0.0; 3], 10.0, 5.3) {
                GuidanceOutcome::Ready { trajectory, planned_at, .. } => {
                    assert_eq!(planned_at, 5.0, "the result is stamped with its request time");
                    assert_eq!(trajectory.positions[0], [1.0, 2.0, 3.0], "planned from the requested state");
                    break;
                }
                GuidanceOutcome::Pending => assert!(Instant::now() < deadline, "no result"),
                GuidanceOutcome::Failed => panic!("failed"),
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(!guidance.is_busy());
    }
}
