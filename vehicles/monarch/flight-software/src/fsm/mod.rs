use crate::state::{SensorData, VehicleState, FlightPhase, ControlLoopState, ControlMode, FlightLimits, JogSetpoint};
use crate::state::{JOG_TIMEOUT_S, IMU_TIMEOUT_S, STANDARD_GRAVITY_M_S2};
use crate::state::{PAD_COM_HEIGHT_M, PAD_HEIGHT_TOLERANCE_M, PAD_POSITION_TOLERANCE_M};
use crate::state::{POSITION_TIMEOUT_S, PREFLIGHT_SENSOR_MAX_AGE_S, PRESSURE_TIMEOUT_S};
use crate::state::PropulsionParameters;
use crate::vehicle::{Vehicle, VehicleParameters, VehicleModules, MassComponent, MassProperties, EngineModel, FeedThrottle};
use crate::algorithms::navigator::NavigatorConfig;
use crate::algorithms::{Navigator, GuidancePlanner, Controller, Planner};
use crate::algorithms::alignment::{AlignmentUpdate, PadAligner};
use crate::algorithms::landing::LANDING_REPLAN_RATE_HZ;
use crate::mcap_logger::McapLogger;
use ndarray::{Array1, Array2};

mod scheduler;
mod actuator;
mod autopilot;
mod touchdown;

pub use scheduler::Scheduler;
pub use actuator::ActuatorController;
pub use autopilot::Autopilot;
pub use touchdown::{TouchdownDetector, TouchdownInput};

/// How often the filter's biases and uncertainty are recorded.
const NAVIGATION_LOG_RATE_HZ: f64 = 50.0;

pub struct FlightStateMachine {
    autopilot: Autopilot,
    actuator_controller: ActuatorController,
    scheduler: Scheduler,
    state: ControlLoopState,
    aligner: PadAligner,
    touchdown: TouchdownDetector,
    /// The ground carries the vehicle (see `touchdown`). Only set in Descent.
    in_contact: bool,
    goal: [f64; 3],
    limits: FlightLimits,
    vehicle: Vehicle,
    use_vehicle_masses: bool,
    /// MCAP recording, if one was started with `start_recording`
    recorder: Option<McapLogger>,
    /// When the filter's internals were last recorded [s].
    last_navigation_log: f64,
    /// The last MPC solve gave no command.
    mpc_failing: bool,
}

impl FlightStateMachine {
    pub fn new() -> Self {
        Self {
            autopilot: Autopilot::new(),
            actuator_controller: ActuatorController::new(),
            scheduler: Scheduler::new(500.0, 1.0, 50.0),
            state: ControlLoopState::default(),
            aligner: PadAligner::default(),
            touchdown: TouchdownDetector::default(),
            in_contact: false,
            goal: [0.0, 0.0, 50.0], // The ascent target. The descent targets the pad at the origin, CoM at PAD_COM_HEIGHT_M.
            limits: FlightLimits::default(),
            vehicle: Vehicle::default(),
            use_vehicle_masses: false,
            recorder: None,
            last_navigation_log: f64::NEG_INFINITY,
            mpc_failing: false,
        }
    }
    
    pub fn new_with_algorithms(
        navigator: Box<dyn Navigator>,
        guidance: Box<dyn GuidancePlanner>,
        controller: Box<dyn Controller>,
    ) -> Self {
        let propulsion = PropulsionParameters::default();
        let mut autopilot = Autopilot::new_with_algorithms(navigator, guidance, controller);
        if let Some(lossless) = autopilot.lossless_mut() {
            lossless.alpha = propulsion.alpha();
        }
        Self {
            autopilot,
            actuator_controller: ActuatorController::new(),
            scheduler: Scheduler::new(500.0, 1.0, 50.0),
            state: ControlLoopState::default(),
            aligner: PadAligner::default(),
            touchdown: TouchdownDetector::default(),
            in_contact: false,
            goal: [0.0, 0.0, 50.0],
            limits: FlightLimits::default(),
            vehicle: Vehicle::default(),
            use_vehicle_masses: false,
            recorder: None,
            last_navigation_log: f64::NEG_INFINITY,
            mpc_failing: false,
        }
    }

    /// Create a vehicle using the default engine and TVC modules. Parameter component
    /// masses take precedence over `VehicleState.mass` and `dry_mass` during initialization.
    pub fn new_with_vehicle(parameters: VehicleParameters) -> Self {
        let mut fsm = Self::new();
        fsm.set_vehicle(parameters, VehicleModules::default());
        fsm
    }

    /// Install a vehicle before a run, including when using `new_with_algorithms`.
    /// Starts a fresh Standby run at the current pose and sensor timestamp.
    pub fn set_vehicle(&mut self, parameters: VehicleParameters, modules: VehicleModules) {
        let vehicle = Vehicle::new(parameters, modules.engine);
        self.autopilot.configure_vehicle(vehicle.parameters(), vehicle.guidance_alpha());
        self.actuator_controller.set_tvc(modules.tvc, vehicle.parameters().tvc);
        self.actuator_controller.set_thrust_limits(vehicle.parameters().min_thrust_n(), vehicle.parameters().max_thrust_n());
        self.vehicle = vehicle;
        self.use_vehicle_masses = true;
        let aligned = self.state.aligned;
        self.initialize_with_state(self.state.vehicle_state.clone(), self.state.last_sensor_update);
        self.state.aligned = aligned;
    }

    pub fn vehicle_parameters(&self) -> &VehicleParameters {
        self.vehicle.parameters()
    }

    /// Read the installed engine model's typed inputs, history or computed outputs.
    /// Returns None when T is not the installed model type.
    pub fn engine_model<T: EngineModel>(&self) -> Option<&T> {
        self.vehicle.engine_model()
    }

    /// Set vehicle-specific inputs (e.g. throttle channels or temperatures) before
    /// stepping the loop. The model retains these fields between dynamics updates.
    pub fn engine_model_mut<T: EngineModel>(&mut self) -> Option<&mut T> {
        self.vehicle.engine_model_mut()
    }

    /// Live command, opening and actuator model for an engine's feed (zero-based indices).
    pub fn feed_throttle(&self, engine_index: usize, feed_index: usize) -> Option<&FeedThrottle> {
        self.vehicle.feed_throttle(engine_index, feed_index)
    }

    /// Update a feed command or replace its actuator model. Initial settings remain
    /// in vehicle_parameters(); reinitialization restores those settings.
    pub fn feed_throttle_mut(&mut self, engine_index: usize, feed_index: usize) -> Option<&mut FeedThrottle> {
        self.vehicle.feed_throttle_mut(engine_index, feed_index)
    }

    /// Live masses; the original values remain in `vehicle_parameters()`.
    pub fn mass_components(&self) -> &[MassComponent] {
        self.vehicle.components()
    }

    /// Live CoM and full inertia about that CoM, in the configured body reference frame.
    /// Refreshed alongside mass estimates and used by the built-in MPC.
    pub fn mass_properties(&self) -> MassProperties {
        self.vehicle.mass_properties().clone()
    }

    pub fn set_component_mass(&mut self, name: &str, dry_mass_kg: f64, propellant_mass_kg: f64) {
        self.vehicle.set_component_mass(name, dry_mass_kg, propellant_mass_kg);
        self.sync_mass_properties();
    }

    /// Publish one consistent mass/geometry estimate to state and the controller.
    fn sync_mass_properties(&mut self) {
        let properties = self.vehicle.mass_properties();
        self.state.mass = properties.mass_kg;
        self.state.vehicle_state.mass = properties.mass_kg;
        self.state.vehicle_state.dry_mass = properties.dry_mass_kg;
        self.autopilot.update_mass_properties(properties);
    }

    pub fn propulsion_parameters(&self) -> PropulsionParameters {
        // Equivalent specific impulse for the bank's nominal thrust allocation.
        PropulsionParameters { specific_impulse_s: 1.0 / (self.vehicle.guidance_alpha() * STANDARD_GRAVITY_M_S2) }
    }

    /// Set the same specific impulse on every engine before starting a run. For different
    /// engine values, use `VehicleParameters.engines`. Updates built-in guidance as well.
    /// Custom guidance planners must be configured separately. Existing trajectories are retained.
    pub fn set_propulsion_parameters(&mut self, parameters: PropulsionParameters) {
        self.vehicle.set_propulsion_parameters(parameters);
        self.autopilot.configure_guidance(self.vehicle.parameters(), self.vehicle.guidance_alpha());
    }
    
    /// Start in Standby knowing nothing about the attitude or position. Arming is refused until the
    /// alignment on the pad has found them (`algorithms::alignment`).
    pub fn initialize(&mut self) {
        self.initialize_with_state(VehicleState::default(), 0.0);
        self.state.aligned = false;
        println!("Flight State Machine initialized");
    }

    /// Start a fresh run in Standby at `now` (in the same clock as sensor timestamps).
    /// Seeds navigation with default covariance/noise and zero biases, clears old trajectories,
    /// and resets control history. Algorithm tuning and flight limits are retained.
    /// Call `set_flight_phase` afterwards to start in flight; use `inject_state` afterwards
    /// for custom EKF biases/covariance/noise. Custom navigators must accept the 16D rocket state.
    /// The given state counts as an alignment, until the vehicle moves in Standby; `initialize` is
    /// the start without one.
    /// After `set_vehicle`/`new_with_vehicle`, masses come from the vehicle parameters;
    /// the supplied state still sets position, velocity, attitude and angular velocity.
    ///
    /// ```
    /// use Lander::{fsm::FlightStateMachine, state::VehicleState};
    /// let mut fsm = FlightStateMachine::new();
    /// let mut initial = VehicleState::default();
    /// initial.position.z = 30.0;
    /// fsm.initialize_with_state(initial, 0.0);
    /// if let Some(guidance) = fsm.autopilot_mut().lossless_mut() {
    ///     guidance.upper_thrust_bound = 1100.0;
    /// }
    /// fsm.rcs_mut().kp = 15.0;
    /// ```
    pub fn initialize_with_state(&mut self, mut vehicle_state: VehicleState, now: f64) {
        self.vehicle.reset();
        if self.use_vehicle_masses {
            vehicle_state.mass = self.vehicle.mass_kg();
            vehicle_state.dry_mass = self.vehicle.dry_mass_kg();
        } else {
            self.vehicle.initialize_legacy_mass(vehicle_state.mass, vehicle_state.dry_mass);
        }
        self.actuator_controller.reset_tvc(now);
        let mut navigator = crate::algorithms::navigator::Navigator::new();
        navigator.initialize(&vehicle_state);
        self.autopilot.navigator_mut().inject_state(
            navigator.state_vector(),
            navigator.covariance(),
            navigator.process_noise_density(),
        );
        let mass = vehicle_state.mass;
        self.state = ControlLoopState {
            vehicle_state,
            mass,
            sensor_fusion_state: self.autopilot.navigator_mut().get_state_vector(),
            start_time: now,
            last_sensor_update: now,
            last_navigation_update: now,
            last_mpc_update: now,
            last_state_time: now,
            last_position_update: now,
            last_pressure_time: now,
            last_valid_imu_time: now,
            trajectory_generation_time: now,
            last_thrust: mass * STANDARD_GRAVITY_M_S2,
            aligned: true,
            ..ControlLoopState::default()
        };
        self.aligner.restart();
        self.last_navigation_log = f64::NEG_INFINITY;
        self.mpc_failing = false;
        self.autopilot.set_flight_phase(FlightPhase::Standby);
        self.autopilot.reset_control([0.0, 0.0, mass * STANDARD_GRAVITY_M_S2], mass, now);
        self.sync_mass_properties();
        let (_, _, roll) = self.state.vehicle_state.attitude.euler_angles();
        let roll_rate = self.state.vehicle_state.angular_velocity.z;
        let rcs = self.actuator_controller.rcs_mut();
        rcs.initialize(roll, roll_rate, now);
        self.state.last_rcs_command = rcs.last_command;
    }
    
    /// Standby -> Armed. Refused while any preflight check fails (`preflight_faults`).
    pub fn arm(&mut self, now: f64) -> Result<(), String> {
        if self.state.flight_phase != FlightPhase::Standby {
            return Err(format!("Arm only allowed in Standby (currently {:?})", self.state.flight_phase));
        }
        self.require_preflight(now, "Arm")?;
        self.on_transition(FlightPhase::Standby, FlightPhase::Armed, now);
        println!("Command received: ARMED");
        Ok(())
    }

    pub fn disarm(&mut self, now: f64) {
        if self.state.flight_phase == FlightPhase::Armed {
            self.on_transition(FlightPhase::Armed, FlightPhase::Standby, now);
            println!("Command received: DISARMED");
        }
    }

    /// Armed -> Ascent. The preflight checks are repeated: time passes between arm and launch.
    pub fn launch(&mut self, now: f64) -> Result<(), String> {
        if self.state.flight_phase != FlightPhase::Armed {
            return Err(format!("Launch only allowed when Armed (currently {:?})", self.state.flight_phase));
        }
        self.require_preflight(now, "Launch")?;
        self.state.launch_heading_rad = self.state.vehicle_state.attitude.euler_angles().2;
        self.on_transition(FlightPhase::Armed, FlightPhase::Ascent, now);
        println!("Command received: LAUNCHED");
        Ok(())
    }

    fn require_preflight(&self, now: f64, what: &str) -> Result<(), String> {
        let faults = self.preflight_faults(now);
        if faults.is_empty() {
            Ok(())
        } else {
            Err(format!("{} refused: {}", what, faults.join("; ")))
        }
    }

    /// Everything that must be true on the pad before arming or launching. Empty means go.
    /// These never terminate the process: on the pad they only block arming (and disarm an
    /// Armed vehicle, see `step`).
    pub fn preflight_faults(&self, now: f64) -> Vec<String> {
        let s = &self.state;
        let mut faults = Vec::new();
        if s.flight_terminated {
            faults.push("flight terminated".to_string());
        }
        if s.control_mode != ControlMode::Auto {
            faults.push("control mode is Jog".to_string());
        }
        if s.last_valid_imu_sample.is_none() {
            faults.push("no valid IMU sample yet".to_string());
        } else if self.imu_age(now) > IMU_TIMEOUT_S {
            faults.push(format!("no valid IMU sample for {:.2}s", self.imu_age(now)));
        }
        if s.nav_degraded {
            faults.push("navigation degraded (no fresh IMU data)".to_string());
        }
        if !s.aligned {
            faults.push(format!("not aligned: {}", self.aligner.status()));
        } else {
            let p = s.vehicle_state.position;
            if (p.z - PAD_COM_HEIGHT_M).abs() > PAD_HEIGHT_TOLERANCE_M {
                faults.push(format!("the estimated height is not the pad's (over {PAD_HEIGHT_TOLERANCE_M} m off)"));
            }
            if p.x.hypot(p.y) > PAD_POSITION_TOLERANCE_M {
                faults.push(format!("the estimated position is not the pad's (over {PAD_POSITION_TOLERANCE_M} m off)"));
            }
        }
        if !s.position_seen {
            faults.push("no GPS or UWB fix yet".to_string());
        } else if now - s.last_position_update > PREFLIGHT_SENSOR_MAX_AGE_S {
            faults.push(format!("no GPS or UWB fix for {:.2}s", now - s.last_position_update));
        }
        if !s.pressure_seen {
            faults.push("no chamber and tank pressure yet".to_string());
        } else if now - s.last_pressure_time > PREFLIGHT_SENSOR_MAX_AGE_S {
            faults.push(format!("no chamber and tank pressure for {:.2}s", now - s.last_pressure_time));
        }
        faults.extend(s.output_faults.iter().cloned());
        let tilt = self.tilt_from_vertical();
        if tilt > self.limits.max_tilt_deg.to_radians() {
            faults.push(format!("tilt {:.1} deg exceeds {} deg", tilt.to_degrees(), self.limits.max_tilt_deg));
        }
        faults
    }

    pub fn set_flight_phase(&mut self, phase: FlightPhase, now: f64) {
        let from = self.state.flight_phase;
        self.on_transition(from, phase, now);
    }

    /// Operator abort from the ground station / console. Accepted in every phase.
    /// Same end state as an automatic flight termination: controls zeroed, `step()` returns None.
    /// In flight this cuts thrust and the vehicle falls; "land now" is `command_phase(Descent)`.
    pub fn abort(&mut self, now: f64) {
        if self.state.flight_terminated {
            return;
        }
        let reason = "Operator abort".to_string();
        self.state.flight_terminated = true;
        self.state.termination_reason = Some(reason.clone());
        self.state.last_gimbal_theta = 0.0;
        self.state.last_gimbal_phi = 0.0;
        self.state.last_thrust = 0.0;
        self.state.last_rcs_command = 0.0;
        self.state.jog_setpoint = None;
        let msg = format!("Flight terminated! Reason: {} (t = {:.2}s, phase {:?})", reason, now, self.state.flight_phase);
        println!("{}", msg);
        self.state.diagnostics_queue.push(msg);
    }

    /// Operator phase override. Only Hover and Descent can be commanded, and only while flying
    /// (Ascent / Hover / Descent). `set_flight_phase` stays unrestricted for the sim and tuner.
    ///
    /// Hover exits a fixed duration after it was entered (`last_state_time`), so commanding Hover
    /// (from Ascent, Descent, or again from Hover) simply re-enters Hover: the vehicle goes to /
    /// holds the hover goal (pad x/y, hover altitude) for one more hover duration, then descends
    /// as usual. It is not a "freeze where you are".
    pub fn command_phase(&mut self, phase: FlightPhase, now: f64) -> Result<(), String> {
        if phase != FlightPhase::Hover && phase != FlightPhase::Descent {
            return Err(format!("{:?} cannot be commanded (only Hover or Descent)", phase));
        }
        if self.state.flight_terminated {
            return Err("flight terminated".to_string());
        }
        let from = self.state.flight_phase;
        match from {
            FlightPhase::Ascent | FlightPhase::Hover | FlightPhase::Descent => {
                self.state.diagnostics_queue.push(format!("Operator phase override: {:?}", phase));
                self.on_transition(from, phase, now);
                // Replan on the next step instead of waiting out the 1 Hz guidance period
                // (a stale ascent trajectory must not be tracked during descent).
                self.state.last_navigation_update = now - 1.0;
                Ok(())
            }
            _ => Err(format!("phase override only allowed in flight (currently {:?})", from)),
        }
    }

    pub fn flight_limits(&self) -> FlightLimits {
        self.limits
    }

    /// Range-checked. The hover altitude is also the ascent target (`goal[2]`).
    pub fn set_flight_limits(&mut self, limits: FlightLimits) -> Result<(), String> {
        limits.validate()?;
        self.limits = limits;
        self.goal[2] = limits.hover_altitude_m;
        self.state.diagnostics_queue.push(format!(
            "Flight params set: hover {:.1} m for {:.1} s, max tilt {:.1} deg, max deviation {:.1} m",
            limits.hover_altitude_m, limits.hover_duration_s, limits.max_tilt_deg, limits.max_trajectory_deviation_m
        ));
        Ok(())
    }

    pub fn control_mode(&self) -> ControlMode {
        self.state.control_mode
    }

    /// Jog is only accepted in Standby. Any phase transition forces Auto (see `on_transition`).
    pub fn set_control_mode(&mut self, mode: ControlMode) -> Result<(), String> {
        if mode == ControlMode::Jog && self.state.flight_phase != FlightPhase::Standby {
            return Err(format!("Jog only allowed in Standby (currently {:?})", self.state.flight_phase));
        }
        if mode == ControlMode::Jog && self.state.flight_terminated {
            return Err("flight terminated".to_string());
        }
        if mode != self.state.control_mode {
            self.state.diagnostics_queue.push(format!("Control mode: {:?}", mode));
        }
        self.state.control_mode = mode;
        self.state.jog_setpoint = None;
        Ok(())
    }

    /// Jog setpoint from the ground. Clamped to the configured TVC limits and rcs -1/0/+1.
    /// Must be refreshed within `JOG_TIMEOUT_S` or `step()` outputs zeros again.
    pub fn set_jog(&mut self, gimbal_theta: f64, gimbal_phi: f64, thrust: f64, rcs: f64, now: f64) -> Result<(), String> {
        if self.state.control_mode != ControlMode::Jog || self.state.flight_phase != FlightPhase::Standby {
            return Err("not in Jog control mode".to_string());
        }
        if !(gimbal_theta.is_finite() && gimbal_phi.is_finite() && thrust.is_finite() && rcs.is_finite()) {
            return Err("jog setpoint is not finite".to_string());
        }
        let tvc = self.vehicle.parameters().tvc;
        self.state.jog_setpoint = Some(JogSetpoint {
            gimbal_theta: gimbal_theta.clamp(-tvc.max_angle_rad, tvc.max_angle_rad),
            gimbal_phi: gimbal_phi.clamp(-tvc.max_angle_rad, tvc.max_angle_rad),
            thrust: thrust.clamp(0.0, tvc.jog_max_thrust_n.min(self.vehicle.parameters().max_thrust_n())),
            rcs: if rcs > 0.5 { 1.0 } else if rcs < -0.5 { -1.0 } else { 0.0 },
            time: now,
        });
        Ok(())
    }

    /// Switch the MPC to operator weights given as the diagonals of Q (13), R (3) and QN (13).
    /// State order [x y z | qx qy qz qw | vx vy vz | wx wy wz], input order [theta phi thrust].
    pub fn set_mpc_weights(&mut self, q: &[f64; 13], r: &[f64; 3], qn: &[f64; 13]) -> Result<(), String> {
        if q.iter().chain(r.iter()).chain(qn.iter()).any(|w| !w.is_finite() || *w < 0.0) {
            return Err("MPC weights must be finite and non-negative".to_string());
        }
        let mpc = self.autopilot.mpc_mut().ok_or("controller is not the built-in MPC")?;
        mpc.set_manual_weights(
            true,
            Some(Array2::from_diag(&Array1::from(q.to_vec()))),
            Some(Array2::from_diag(&Array1::from(r.to_vec()))),
            Some(Array2::from_diag(&Array1::from(qn.to_vec()))),
        );
        self.state.diagnostics_queue.push("MPC weights: manual (set from ground)".to_string());
        Ok(())
    }

    /// Back to the built-in per-phase weights (re-applied for the current phase right away).
    pub fn clear_mpc_weights(&mut self) -> Result<(), String> {
        let phase = self.state.flight_phase;
        let mpc = self.autopilot.mpc_mut().ok_or("controller is not the built-in MPC")?;
        mpc.set_manual_weights(false, None, None, None);
        self.autopilot.reapply_phase_weights(phase);
        self.state.diagnostics_queue.push("MPC weights: built-in".to_string());
        Ok(())
    }

    /// Diagonals (Q, R, QN) while manual weights are active, None on the built-in ones.
    pub fn manual_mpc_weights(&mut self) -> Option<([f64; 13], [f64; 3], [f64; 13])> {
        let mpc = self.autopilot.mpc_mut()?;
        if !mpc.manual_weights || mpc.q.nrows() != 13 || mpc.r.nrows() != 3 || mpc.qn.nrows() != 13 {
            return None;
        }
        let mut q = [0.0; 13];
        let mut r = [0.0; 3];
        let mut qn = [0.0; 13];
        for i in 0..13 {
            q[i] = mpc.q[(i, i)];
            qn[i] = mpc.qn[(i, i)];
        }
        for i in 0..3 {
            r[i] = mpc.r[(i, i)];
        }
        Some((q, r, qn))
    }

    /// The angle the flight-termination tilt check compares against its limit [rad]: the true tilt,
    /// `tilt_from_vertical()` (it used to be the first Euler angle only, which missed pure pitch).
    pub fn termination_tilt_angle(&self) -> f64 {
        self.tilt_from_vertical()
    }

    /// True tilt: angle between body +Z (thrust axis) and world +Z [rad]. Used by the termination
    /// and preflight checks and by telemetry.
    pub fn tilt_from_vertical(&self) -> f64 {
        let body_z = self.state.vehicle_state.attitude * nalgebra::Vector3::z();
        body_z.z.clamp(-1.0, 1.0).acos()
    }

    /// Distance from the estimated position to the closest node of the active trajectory [m].
    /// None without a trajectory. Shared by the termination check and telemetry.
    pub fn trajectory_deviation(&self) -> Option<f64> {
        let trajectory = self.state.trajectory_state.as_ref()?;
        if trajectory.positions.is_empty() {
            return None;
        }
        let current_pos = &self.state.vehicle_state.position;
        let mut min_dist = f64::MAX;
        for pos in &trajectory.positions {
            let dist = ((current_pos.x - pos[0]).powi(2) + 
                        (current_pos.y - pos[1]).powi(2) + 
                        (current_pos.z - pos[2]).powi(2)).sqrt();
            if dist < min_dist {
                min_dist = dist;
            }
        }
        Some(min_dist)
    }

    /// Where Ascent / Hover are heading. `goal[2]` follows `FlightLimits::hover_altitude_m`.
    pub fn goal(&self) -> [f64; 3] {
        self.goal
    }

    pub fn get_state(&self) -> &ControlLoopState {
        &self.state
    }

    pub fn get_state_mut(&mut self) -> &mut ControlLoopState {
        &mut self.state
    }

    /// Start recording telemetry to an MCAP file. Every `step()` is logged until `stop_recording`.
    pub fn start_recording(&mut self, path: &str) -> Result<(), Box<dyn std::error::Error>> {
        self.recorder = Some(McapLogger::new(path)?);
        self.last_navigation_log = f64::NEG_INFINITY;
        // Start the recording with what is still queued from before it existed.
        let _ = self.state.diagnostics_queue.take_unrecorded();
        Ok(())
    }

    /// Finish the recording so the file is complete. Does nothing if no recording was started.
    pub fn stop_recording(&mut self) -> Result<(), Box<dyn std::error::Error>> {
        if let Some(recorder) = self.recorder.take() {
            recorder.finish()?;
        }
        Ok(())
    }

    /// Hand out the queued diagnostics and clear the queue. Draining `diagnostics_queue`
    /// directly is equivalent; the recording keeps its own copy either way.
    pub fn take_diagnostics(&mut self) -> Vec<String> {
        self.state.diagnostics_queue.drain(..).collect()
    }

    /// Write a diagnostic message straight to the recording (e.g. a caller's end-of-flight note).
    pub fn record_diagnostic(&mut self, now: f64, msg: &str) {
        if let Some(recorder) = self.recorder.as_mut() {
            let _ = recorder.log_diagnostics((now * 1e9).round() as u64, msg);
        }
    }

    fn next_phase(&self, goal_position: [f64; 3], now: f64) -> FlightPhase {
        let current_altitude = self.state.vehicle_state.position.z;
        let goal_altitude = goal_position[2];

        if self.state.flight_phase == FlightPhase::Ascent || self.state.flight_phase == FlightPhase::Hover {
            if self.state.last_position_update > 0.0 && now - self.state.last_position_update > 5.0 {
                return FlightPhase::Descent;
            }
        }

        match self.state.flight_phase {
            FlightPhase::Ascent => {
                if current_altitude >= goal_altitude {
                    FlightPhase::Hover
                } else {
                    FlightPhase::Ascent
                }
            },
            FlightPhase::Hover => {
                if now - self.state.last_state_time >= self.limits.hover_duration_s {
                    FlightPhase::Descent
                } else {
                    FlightPhase::Hover
                }
            },
            FlightPhase::Descent => {
                if self.in_contact {
                    FlightPhase::Landed
                } else {
                    FlightPhase::Descent
                }
            }
            FlightPhase::Standby => FlightPhase::Standby,
            FlightPhase::Armed => FlightPhase::Armed,
            FlightPhase::Landed => FlightPhase::Landed,
        }
    }

    fn on_transition(&mut self, from: FlightPhase, to: FlightPhase, now: f64) {
        self.state.flight_phase = to;
        self.state.last_state_time = now;
        // Jog is a Standby-only ground checkout mode: any phase change hands control back to the autopilot.
        self.state.control_mode = ControlMode::Auto;
        self.state.jog_setpoint = None;
        self.state.diagnostics_queue.push(format!("Flight phase transition: {:?} -> {:?}", from, to));
        self.autopilot.set_flight_phase(to);
        if from == FlightPhase::Standby && to != FlightPhase::Standby {
            // From here on the roll thrusters belong to the roll controller.
            self.state.valve_overrides.remove("RCS1");
            self.state.valve_overrides.remove("RCS2");
        }
        self.aligner.restart();
        // What the detector learned about the engine on the way up is kept for the descent.
        if to == FlightPhase::Ascent {
            self.touchdown.reset();
        }
        self.in_contact = false;
        // Plan for the new phase now instead of at the next 1 Hz guidance tick. Armed -> Ascent drops
        // the plan made on the pad, whose clock started when it was made, not at liftoff.
        if to == FlightPhase::Ascent || to == FlightPhase::Descent {
            self.state.trajectory_state = None;
        }
        self.state.last_navigation_update = now - 1.0e6;

        // Emergency landing contingency log if GPS/UWB denied
        if (from == FlightPhase::Ascent || from == FlightPhase::Hover) && to == FlightPhase::Descent {
            if self.state.last_position_update > 0.0 && now - self.state.last_position_update > 5.0 {
                let msg = format!(
                    "Emergency landing triggered: absolute position data (GPS/UWB) denied for {:.2}s",
                    now - self.state.last_position_update
                );
                self.state.diagnostics_queue.push(msg.clone());
                println!("{}", msg);
            }
        }
    }

    /// One flight software tick. Runs `step_inner` and, if a recording was started with
    /// `start_recording`, logs this tick's sensors, diagnostics, command, state estimate and phase, and the internals of
    /// navigation and the MPC.
    pub fn step(&mut self, sensor_data: &SensorData) -> Option<[f64; 4]> {
        let timestamp_ns = (sensor_data.timestamp * 1e9).round() as u64;
        if let Some(recorder) = self.recorder.as_mut() {
            let _ = recorder.log_sensor_data(timestamp_ns, sensor_data);
        }

        let output = self.step_inner(sensor_data);

        // Everything pushed since the last step, whether or not a consumer drained it already.
        let new_diagnostics = self.state.diagnostics_queue.take_unrecorded();
        if let Some(recorder) = self.recorder.as_mut() {
            for msg in &new_diagnostics {
                let _ = recorder.log_diagnostics(timestamp_ns, msg);
            }

            if let Some(out) = output {
                let _ = recorder.log_control_output(timestamp_ns, out[0], out[1], out[2]);
            }
            let _ = recorder.log_vehicle_state(timestamp_ns, &self.state.vehicle_state);
            let _ = recorder.log_flight_phase(timestamp_ns, self.state.flight_phase, sensor_data.timestamp);
        }

        output
    }
    
    fn step_inner(&mut self, sensor_data: &SensorData) -> Option<[f64; 4]> {
        if self.state.flight_terminated {
            return None;
        }
        
        let now = sensor_data.timestamp;

        // Everything below sees only validated IMU data (see `validate_imu`). The raw sample,
        // including any NaN/Inf, is still what main.rs logs.
        let validated = self.validate_imu(sensor_data, now);
        let sensor_data = &validated;
        self.note_sensor_arrivals(sensor_data, now);

        if self.state.flight_phase == FlightPhase::Standby {
            self.align_on_pad(sensor_data);
        }

        // Centralized scheduling for Sensor Fusion (500 Hz)
        let sensor_fusion_due = self.scheduler.is_sensor_fusion_due(self.state.last_sensor_update, now);
        let sensor_dt = self.scheduler.sensor_dt(self.state.last_sensor_update, now);

        if sensor_fusion_due {
            self.autopilot.update_navigator(&mut self.state, sensor_data, now, sensor_dt);
            self.record_navigation(now);
        }
        
        // Feed actuators, engine dynamics, then component callbacks run at the fusion rate.
        // Models choose their phase behavior; the default consumes only in flight.
        if sensor_fusion_due {
            if !self.use_vehicle_masses {
                self.vehicle.set_legacy_mass(self.state.mass, self.state.vehicle_state.dry_mass);
            }
            self.vehicle.update_dynamics(self.state.last_thrust, sensor_data, sensor_dt, self.state.flight_phase);
            self.sync_mass_properties();
        }
        self.state.vehicle_state.mass = self.state.mass;
        
        // Flight-termination checks only run in flight. On the pad the same conditions are
        // preflight faults: they block arming and disarm an Armed vehicle, but never terminate.
        let phase = self.state.flight_phase;
        if Self::is_flight_phase(phase) {
            if let Some(reason) = self.check_flight_termination(sensor_data, now) {
                self.terminate(reason);
                return None;
            }
        } else if matches!(phase, FlightPhase::Standby | FlightPhase::Armed) {
            let faults = self.preflight_faults(now);
            if phase == FlightPhase::Armed && !faults.is_empty() {
                let msg = format!("Disarmed: {}", faults.join("; "));
                println!("{}", msg);
                self.state.diagnostics_queue.push(msg);
                self.on_transition(FlightPhase::Armed, FlightPhase::Standby, now);
            }
            if faults != self.state.preflight_faults {
                if !faults.is_empty() {
                    self.state.diagnostics_queue.push(format!("Preflight: not ready: {}", faults.join("; ")));
                } else {
                    self.state.diagnostics_queue.push("Preflight: ready to arm".to_string());
                }
                self.state.preflight_faults = faults;
            }
        }

        self.watch_for_touchdown(sensor_data);
        let old_phase = self.state.flight_phase;
        let new_phase = self.next_phase(self.goal, now);
        if new_phase != old_phase {
            self.on_transition(old_phase, new_phase, now);
        }
        
        // Centralized scheduling for Guidance planner (1 Hz, or the landing planner's own rate)
        // While a phase that needs a trajectory has none (just after a phase change, or after a failed
        // solve), poll guidance at the MPC rate so an asynchronous plan is picked up as soon as it lands.
        // The same goes for a replan that is still being solved: the older it gets, the further the
        // vehicle is from where the plan starts.
        let awaiting_plan = self.autopilot.is_guidance_pending()
            || (self.state.trajectory_state.is_none()
                && matches!(self.state.flight_phase, FlightPhase::Ascent | FlightPhase::Descent));
        let replan_rate = match &self.state.trajectory_state {
            Some(t) if t.planner == Planner::CopSocp => Some(LANDING_REPLAN_RATE_HZ),
            _ => None,
        };
        if self.scheduler.is_guidance_due(self.state.last_navigation_update, now, replan_rate)
            || (awaiting_plan && self.scheduler.is_mpc_due(self.state.last_navigation_update, now))
        {
            self.autopilot.update_guidance(&mut self.state, self.goal, now);
        }
        
        // Centralized scheduling for MPC (50 Hz) and Actuator output
        let mut mpc_control_output = None;
        if self.state.flight_phase == FlightPhase::Standby || self.state.flight_phase == FlightPhase::Armed || self.state.flight_phase == FlightPhase::Landed {
            // Jog's TVC module needs the previous applied control. The jog block
            // below still zeros all outputs when the setpoint expires.
            if !(self.state.flight_phase == FlightPhase::Standby && self.state.control_mode == ControlMode::Jog) {
                self.state.last_gimbal_theta = 0.0;
                self.state.last_gimbal_phi = 0.0;
                self.state.last_thrust = 0.0;
            }
        } else if self.scheduler.is_mpc_due(self.state.last_mpc_update, now) {
            self.state.last_mpc_update = now;
            mpc_control_output = self.autopilot.update_mpc(&mut self.state, self.goal, now);
        }

        // Run actuator controller (gimbal step/clamping, roll control, thrust clamping)
        let mut control_signals = self.actuator_controller.update(&mut self.state, mpc_control_output, now);
        self.record_mpc(mpc_control_output, now);

        // Ground jog (Standby only): actuators follow the operator setpoint while it is fresh, zeros otherwise.
        if self.state.flight_phase == FlightPhase::Standby && self.state.control_mode == ControlMode::Jog {
            let (theta, phi, thrust, rcs) = match self.state.jog_setpoint {
                Some(jog) if now - jog.time <= JOG_TIMEOUT_S => {
                    let control = self.actuator_controller.jog(&self.state, [jog.gimbal_theta, jog.gimbal_phi, jog.thrust], now);
                    (control[0], control[1], control[2], jog.rcs)
                },
                _ => (0.0, 0.0, 0.0, 0.0),
            };
            self.state.last_gimbal_theta = theta;
            self.state.last_gimbal_phi = phi;
            self.state.last_thrust = thrust;
            self.state.last_rcs_command = rcs;
            control_signals = [theta, phi, thrust, rcs];
        }

        Some(control_signals)
    }
    
    /// Every measurement the filter was just offered, and its own state at `NAVIGATION_LOG_RATE_HZ`.
    fn record_navigation(&mut self, now: f64) {
        let Some(recorder) = self.recorder.as_mut() else { return };
        let timestamp_ns = (now * 1e9).round() as u64;
        let navigator = self.autopilot.navigator_mut();
        for measurement in navigator.take_measurements() {
            recorder.log_measurement(timestamp_ns, measurement);
        }
        if now - self.last_navigation_log >= 1.0 / NAVIGATION_LOG_RATE_HZ - 1e-6 {
            if let Some(log) = navigator.log() {
                self.last_navigation_log = now;
                recorder.log_navigation(timestamp_ns, log);
            }
        }
    }

    /// Record this tick's MPC solve, if there was one, next to what the actuators made of it, and tell
    /// the operator when solves start or stop failing.
    fn record_mpc(&mut self, requested: Option<[f64; 3]>, now: f64) {
        let Some(mut log) = self.autopilot.take_mpc_log() else { return };
        log.held_last_command = !requested.is_some_and(|u| u.iter().all(|v| v.is_finite()));
        log.applied = [self.state.last_gimbal_theta, self.state.last_gimbal_phi, self.state.last_thrust];
        if log.held_last_command != self.mpc_failing {
            self.mpc_failing = log.held_last_command;
            self.state.diagnostics_queue.push(if self.mpc_failing {
                format!("Warning: the MPC gave no command, holding the last one: {}", log.error.as_deref().unwrap_or("not a number"))
            } else {
                "MPC is giving commands again".to_string()
            });
        }
        if let Some(recorder) = self.recorder.as_mut() {
            recorder.log_mpc((now * 1e9).round() as u64, log);
        }
    }

    /// In Standby, keep navigation aligned with the averaged sensors. Arming freezes the alignment.
    fn align_on_pad(&mut self, sensor_data: &SensorData) {
        let site = match self.autopilot.ekf_mut() {
            Some(navigator) => navigator.config().clone(),
            None => NavigatorConfig::default(),
        };
        match self.aligner.update(sensor_data, &site) {
            AlignmentUpdate::Collecting => {}
            AlignmentUpdate::Aligned(alignment) => {
                let (nominal, covariance) = alignment.filter_state();
                self.autopilot.navigator_mut().align(nominal, covariance);
                if !self.state.aligned {
                    self.state.aligned = true;
                    let x = alignment.attitude * nalgebra::Vector3::x();
                    let up = alignment.attitude * nalgebra::Vector3::z();
                    let msg = format!(
                        "Aligned on the pad: body +x points {:.1} deg from true north, tilt {:.2} deg, gyro bias {:.3} deg/s",
                        x.x.atan2(x.y).to_degrees().rem_euclid(360.0),
                        up.z.clamp(-1.0, 1.0).acos().to_degrees(),
                        alignment.gyro_bias.norm().to_degrees()
                    );
                    println!("{}", msg);
                    self.state.diagnostics_queue.push(msg);
                }
            }
            AlignmentUpdate::Lost(reason) => {
                if self.state.aligned {
                    self.state.aligned = false;
                    self.state.diagnostics_queue.push(format!("Alignment withdrawn: {reason}"));
                }
            }
        }
    }

    /// In flight, feed the touchdown detector; only Descent can end in contact. `sensor_data` is validated.
    fn watch_for_touchdown(&mut self, sensor_data: &SensorData) {
        let Some(imu) = sensor_data.imu_data.as_ref().filter(|_| Self::is_flight_phase(self.state.flight_phase)) else {
            return;
        };
        self.in_contact = self.touchdown.update(&TouchdownInput {
            imu_time: imu.timestamp_s,
            accel: imu.accel.into(),
            gyro: imu.gyro.into(),
            thrust_n: self.state.last_thrust,
            mass_kg: self.state.mass,
            height_m: self.state.vehicle_state.position.z,
            speed_m_s: self.state.vehicle_state.velocity.norm(),
            descending: self.state.flight_phase == FlightPhase::Descent,
        });
        if self.in_contact {
            self.state.diagnostics_queue.push(format!(
                "Touchdown: the pad carries the vehicle (thrust command {:.0} N, estimated height {:.2} m). Engine cut.",
                self.state.last_thrust, self.state.vehicle_state.position.z
            ));
        }
    }

    fn is_flight_phase(phase: FlightPhase) -> bool {
        matches!(phase, FlightPhase::Ascent | FlightPhase::Hover | FlightPhase::Descent)
    }

    fn terminate(&mut self, reason: String) {
        self.state.flight_terminated = true;
        self.state.termination_reason = Some(reason.clone());
        // step() returns None from here on (callers zero the controls); make the reported
        // actuation state say the same, as `abort` does, so telemetry does not show stale thrust.
        self.state.last_gimbal_theta = 0.0;
        self.state.last_gimbal_phi = 0.0;
        self.state.last_thrust = 0.0;
        self.state.last_rcs_command = 0.0;
        self.state.diagnostics_queue.push(format!("Flight terminated! Reason: {}", reason));
        println!("Flight terminated! Reason: {}", reason);
    }

    /// Record which measurements arrived this tick (for the preflight and termination checks).
    fn note_sensor_arrivals(&mut self, sensor_data: &SensorData, now: f64) {
        // A fix the navigator will drop as too old must not hide that there is no position.
        let gps = sensor_data.gps_data.is_some()
            && sensor_data.gps_acquired_at.is_none_or(|t| now - t <= crate::state::MAX_POSITION_AGE_S);
        if sensor_data.uwb_data.is_some() || gps {
            self.state.last_position_update = now;
            self.state.position_seen = true;
        }
        let finite = |p: Option<f64>| p.is_some_and(f64::is_finite);
        if finite(sensor_data.chamber_pressure) && finite(sensor_data.tank_pressure) {
            self.state.last_pressure_time = now;
            self.state.pressure_seen = true;
        }
    }

    /// Returns a copy of `raw` whose `imu_data` is safe to hand to the algorithms:
    /// - A sample with any NaN/Inf value is rejected and never reaches navigation, whatever navigator is
    ///   plugged in. One diagnostic is queued when rejection starts and one when valid samples resume.
    /// - A valid sample becomes the new `last_valid_imu_sample`.
    /// - On ticks without a new valid sample (drivers return none when nothing new has arrived, or the
    ///   sample was rejected), the last valid sample is held for up to `IMU_TIMEOUT_S`. After that
    ///   `imu_data` is None and `check_flight_termination` ends the flight.
    fn validate_imu(&mut self, raw: &SensorData, now: f64) -> SensorData {
        match &raw.imu_data {
            Some(sample) if sample.is_finite() => {
                self.state.last_valid_imu_sample = Some(*sample);
                self.state.last_valid_imu_time = now;
                if self.state.imu_rejecting {
                    self.state.imu_rejecting = false;
                    self.state.diagnostics_queue.push("IMU samples valid again".to_string());
                }
            }
            Some(_) => {
                if !self.state.imu_rejecting {
                    self.state.imu_rejecting = true;
                    let msg = format!(
                        "Rejected non-finite IMU sample (NaN/Inf) at t = {:.3}s: logged, not passed to navigation",
                        now
                    );
                    println!("{}", msg);
                    self.state.diagnostics_queue.push(msg);
                }
            }
            None => {}
        }

        let imu_data = if self.imu_age(now) <= IMU_TIMEOUT_S { self.state.last_valid_imu_sample } else { None };
        SensorData { imu_data, ..raw.clone() }
    }

    /// Time since the last valid IMU sample [s]. Counts from mission start before the first sample.
    pub fn imu_age(&self, now: f64) -> f64 {
        now - self.state.last_valid_imu_time
    }

    /// Flight-termination conditions. Only evaluated in Ascent, Hover and Descent.
    fn check_flight_termination(&self, _sensor_data: &SensorData, now: f64) -> Option<String> {
        // IMU: flight critical, but brief gaps are normal (see `validate_imu`).
        let imu_age = self.imu_age(now);
        if imu_age > IMU_TIMEOUT_S {
            return Some(format!(
                "No valid IMU sample for {:.2}s (limit {:.1}s)",
                imu_age, IMU_TIMEOUT_S
            ));
        }

        let elapsed_since_pos = now - self.state.last_position_update;
        if elapsed_since_pos > POSITION_TIMEOUT_S {
            return Some(format!("No GPS or UWB position data for {:.2}s (exceeded dead-reckoning safety limit)", elapsed_since_pos));
        }

        let pressure_age = now - self.state.last_pressure_time;
        if pressure_age > PRESSURE_TIMEOUT_S {
            return Some(format!("Pressure data missing for {:.2}s (limit {:.1}s)", pressure_age, PRESSURE_TIMEOUT_S));
        }

        let tilt_angle = self.termination_tilt_angle();
        let max_tilt_deg = self.limits.max_tilt_deg;
        if tilt_angle > max_tilt_deg.to_radians() {
            return Some(format!("Tilt angle {:.2} deg exceeds maximum ({} deg)", tilt_angle.to_degrees(), max_tilt_deg));
        }

        if let Some(min_dist) = self.trajectory_deviation() {
            let max_deviation = self.limits.max_trajectory_deviation_m;
            if min_dist > max_deviation {
                return Some(format!("Deviation from trajectory {:.2}m exceeds {}m limit", min_dist, max_deviation));
            }
        }

        None
    }

    pub fn autopilot_mut(&mut self) -> &mut autopilot::Autopilot {
        &mut self.autopilot
    }

    /// For the surveyed heading (`PadAligner::known_heading_deg`).
    pub fn aligner_mut(&mut self) -> &mut PadAligner {
        &mut self.aligner
    }

    pub fn rcs_mut(&mut self) -> &mut crate::algorithms::rcs::RcsController {
        self.actuator_controller.rcs_mut()
    }
}
