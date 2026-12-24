use ndarray::Array1;
use crate::state::{SensorData, ControlLoopState, FlightPhase, STANDARD_GRAVITY_M_S2};
use crate::algorithms::{Navigator, GuidanceInput, GuidancePlanner, GuidanceOutcome, Controller, Planner, PoseNode, Trajectory};
use crate::algorithms::navigator;
use crate::algorithms::guidance::{FlightGuidance, Lossless};
use crate::algorithms::landing::CopLanding;
use crate::algorithms::control::MPC;
use crate::mcap_logger::{rows, MpcLog};
use crate::vehicle::{MassProperties, VehicleParameters};

/// `sequence` as seen `nodes` horizon steps later, interpolated between nodes and holding the last one.
fn advance_sequence(sequence: &[Array1<f64>], nodes: f64) -> Vec<Array1<f64>> {
    let nodes = if nodes.is_finite() { nodes.max(0.0) } else { 0.0 };
    let last = sequence.len().saturating_sub(1);
    let (whole, fraction) = (nodes.floor() as usize, nodes.fract());
    (0..sequence.len())
        .map(|i| {
            let from = i.saturating_add(whole).min(last);
            &sequence[from] * (1.0 - fraction) + &sequence[(from + 1).min(last)] * fraction
        })
        .collect()
}

/// Turns navigation axes about the vertical into the heading the vehicle had at launch. Guidance and
/// the MPC work in the turned axes, where "no twist" means "keep the launch heading": the vehicle
/// flies whichever way it was stood on the pad instead of rolling round to face east.
/// None for heading 0, where the axes are the same.
fn into_launch_heading(heading_rad: f64) -> Option<nalgebra::UnitQuaternion<f64>> {
    (heading_rad != 0.0).then(|| nalgebra::UnitQuaternion::from_axis_angle(&nalgebra::Vector3::z_axis(), -heading_rad))
}

/// Sink rate after a landing plan ends without a touchdown [m/s] (the paper's simulations use the same).
/// It carries on through the height navigation believes is the pad, so the vehicle always reaches the
/// real one, and unloads the engine once there, which is how touchdown is detected (`fsm::touchdown`).
const FINAL_SINK_M_S: f64 = 0.3;

/// Deceleration while there is no plan to follow [m/s^2]. Asking for an instant stop instead makes the
/// MPC tip the vehicle over: at minimum throttle, leaning is the only way left to lose climb rate.
const BRAKING_M_S2: f64 = 2.0;

/// Position, velocity and acceleration `t` seconds into braking to a stop at `BRAKING_M_S2`.
fn braking(p: nalgebra::Vector3<f64>, v: nalgebra::Vector3<f64>, t: f64) -> (nalgebra::Vector3<f64>, nalgebra::Vector3<f64>, nalgebra::Vector3<f64>) {
    let stop = v.norm() / BRAKING_M_S2;
    if !(stop > 1e-6) {
        return (p, nalgebra::Vector3::zeros(), nalgebra::Vector3::zeros());
    }
    let a = -v / stop;
    let moving = t.min(stop);
    let now = if t < stop { a } else { nalgebra::Vector3::zeros() };
    (p + v * moving + a * (0.5 * moving * moving), v + a * moving, now)
}

/// MPC attitude, body rate and [theta, phi, thrust] references
/// for a planned pose. No twist about the thrust axis, like `thrust_attitude`. None if degenerate.
fn pose_reference(pose: &PoseNode) -> Option<(nalgebra::Quaternion<f64>, nalgebra::Vector3<f64>, [f64; 3])> {
    let attitude = nalgebra::UnitQuaternion::rotation_between(&nalgebra::Vector3::z(), &pose.body_axis)?;
    let to_body = attitude.inverse();
    let thrust = to_body * pose.thrust_n;
    let magnitude = thrust.norm();
    if !(magnitude > 1.0 && magnitude.is_finite()) {
        return None;
    }
    let theta = thrust.x.atan2(thrust.z);
    let phi = (thrust.y / magnitude).clamp(-1.0, 1.0).asin();
    Some((attitude.into_inner(), to_body * pose.body_rate, [theta, phi, magnitude]))
}

pub struct Autopilot {
    navigator: Box<dyn Navigator>,
    guidance: Box<dyn GuidancePlanner>,
    controller: Box<dyn Controller>,
    /// Last accepted control sequence, one entry per horizon node, starting at `previous_control_time`.
    previous_control: Vec<Array1<f64>>,
    previous_control_time: Option<f64>,
    vehicle_parameters: VehicleParameters,
    /// Counts phase changes, so guidance can tell a new descent from the last one.
    phase_id: u32,
    guidance_pending: bool,
    /// The last MPC solve, until `take_mpc_log`. `applied` and `held_last_command` are the FSM's to fill in.
    mpc_log: Option<MpcLog>,
}

impl Autopilot {
    pub fn new() -> Self {
        let vehicle_parameters = VehicleParameters::default();
        let mpc = MPC::new();
        let previous_control = vec![Array1::from(vec![0.0, 0.0, vehicle_parameters.initial_mass_kg() * STANDARD_GRAVITY_M_S2]); mpc.n_steps];
        
        Self {
            navigator: Box::new(navigator::Navigator::new()),
            guidance: Box::new(FlightGuidance::new()),
            controller: Box::new(mpc),
            previous_control,
            previous_control_time: None,
            vehicle_parameters,
            phase_id: 0,
            guidance_pending: false,
            mpc_log: None,
        }
    }

    pub fn new_with_algorithms(
        navigator: Box<dyn Navigator>,
        guidance: Box<dyn GuidancePlanner>,
        controller: Box<dyn Controller>,
    ) -> Self {
        let vehicle_parameters = VehicleParameters::default();
        let previous_control = vec![Array1::from(vec![0.0, 0.0, vehicle_parameters.initial_mass_kg() * STANDARD_GRAVITY_M_S2]); controller.get_horizon_steps()];
        Self {
            navigator,
            guidance,
            controller,
            previous_control,
            previous_control_time: None,
            vehicle_parameters,
            phase_id: 0,
            guidance_pending: false,
            mpc_log: None,
        }
    }

    /// Apply vehicle limits to the built-in algorithms. Custom implementations remain
    /// caller-configured through `new_with_algorithms` and the mutable accessors.
    pub fn configure_vehicle(&mut self, parameters: &VehicleParameters, guidance_alpha: f64) {
        self.vehicle_parameters = parameters.clone();
        if let Some(mpc) = self.mpc_mut() {
            mpc.min_thrust = parameters.min_thrust_n();
            mpc.max_thrust = parameters.max_thrust_n();
            mpc.inertia_kg_m2 = parameters.mass_properties().inertia_kg_m2;
            mpc.gimbal_limit_rad = parameters.tvc.max_angle_rad;
            mpc.gimbal_lever_arm_m = parameters.tvc.lever_arm_m(1.0);
            mpc.dry_mass_kg = parameters.dry_mass_kg();
            mpc.mdot_per_newton = guidance_alpha;
        }
        self.configure_guidance(parameters, guidance_alpha);
    }

    /// Vehicle limits and mass flow for the built-in planners.
    pub fn configure_guidance(&mut self, parameters: &VehicleParameters, guidance_alpha: f64) {
        if let Some(landing) = self.landing_mut() {
            landing.set_vehicle(parameters, guidance_alpha);
        }
        if let Some(lossless) = self.lossless_mut() {
            lossless.dry_mass = parameters.dry_mass_kg();
            lossless.lower_thrust_bound = parameters.min_thrust_n();
            lossless.upper_thrust_bound = parameters.max_thrust_n();
            lossless.tvc_range_rad = parameters.tvc.max_angle_rad;
            lossless.alpha = guidance_alpha;
        }
    }

    pub fn set_flight_phase(&mut self, phase: FlightPhase) {
        self.phase_id = self.phase_id.wrapping_add(1);
        self.guidance_pending = false;
        self.controller.set_flight_phase(phase);
    }

    /// Put the controller back on its weights for `phase`. Unlike `set_flight_phase` this keeps the
    /// guidance plan: the phase did not change.
    pub fn reapply_phase_weights(&mut self, phase: FlightPhase) {
        self.controller.set_flight_phase(phase);
    }

    /// Synchronize the built-in controller with the same mass estimate as the FSM.
    pub fn update_mass_properties(&mut self, properties: &MassProperties) {
        let full_propellant = self.vehicle_parameters.initial_mass_kg() - self.vehicle_parameters.dry_mass_kg();
        let fraction = if full_propellant > 0.0 {
            (properties.mass_kg - properties.dry_mass_kg) / full_propellant
        } else {
            0.0
        };
        let lever_arm = self.vehicle_parameters.tvc.lever_arm_m(fraction);
        if let Some(mpc) = self.mpc_mut() {
            mpc.mass = properties.mass_kg;
            mpc.inertia_kg_m2 = properties.inertia_kg_m2;
            mpc.gimbal_lever_arm_m = lever_arm;
        }
    }

    pub fn get_horizon_steps(&self) -> usize {
        self.controller.get_horizon_steps()
    }

    pub fn get_time_step(&self) -> f64 {
        self.controller.get_time_step()
    }

    pub fn mpc_mut(&mut self) -> Option<&mut crate::algorithms::control::MPC> {
        self.controller.as_any_mut().downcast_mut::<crate::algorithms::control::MPC>()
    }

    pub fn navigator_mut(&mut self) -> &mut dyn crate::algorithms::Navigator {
        self.navigator.as_mut()
    }

    pub fn guidance_mut(&mut self) -> &mut dyn GuidancePlanner {
        self.guidance.as_mut()
    }

    pub fn controller_mut(&mut self) -> &mut dyn Controller {
        self.controller.as_mut()
    }

    pub fn ekf_mut(&mut self) -> Option<&mut navigator::Navigator> {
        (self.navigator.as_mut() as &mut dyn std::any::Any).downcast_mut()
    }

    pub fn lossless_mut(&mut self) -> Option<&mut Lossless> {
        let guidance = self.guidance.as_mut() as &mut dyn std::any::Any;
        if guidance.is::<FlightGuidance>() {
            return guidance.downcast_mut::<FlightGuidance>().map(|g| &mut g.lossless);
        }
        guidance.downcast_mut()
    }

    pub fn landing_mut(&mut self) -> Option<&mut CopLanding> {
        (self.guidance.as_mut() as &mut dyn std::any::Any).downcast_mut::<FlightGuidance>().map(|g| &mut g.landing)
    }

    /// A solve is running and its result has not been picked up.
    pub fn is_guidance_pending(&self) -> bool {
        self.guidance_pending
    }

    /// Seed the MPC warm start at the current horizon length and discard built-in solver history.
    /// Custom controllers can reset their internal history through `controller_mut`.
    pub fn reset_control(&mut self, control: [f64; 3], mass: f64, now: f64) {
        self.previous_control = vec![Array1::from(control.to_vec()); self.controller.get_horizon_steps()];
        self.previous_control_time = None;
        if let Some(mpc) = self.mpc_mut() {
            mpc.reset(mass, now);
        }
    }

    pub fn update_navigator(&mut self, state: &mut ControlLoopState, sensor_data: &SensorData, now: f64, dt: f64) -> bool {
        let in_prelaunch = state.flight_phase == FlightPhase::Standby || state.flight_phase == FlightPhase::Armed;
        if let Some(mut updated_state) = self.navigator.update(sensor_data, dt, in_prelaunch) {
            updated_state.mass = state.mass;
            updated_state.dry_mass = state.vehicle_state.dry_mass;
            state.sensor_fusion_state = self.navigator.get_state_vector();
            state.vehicle_state = updated_state;
        }
        let degraded = self.navigator.is_degraded();
        if degraded != state.nav_degraded {
            state.nav_degraded = degraded;
            state.diagnostics_queue.push(if degraded {
                format!("Navigation degraded: no new IMU sample (t = {:.3}s)", now)
            } else {
                "Navigation receiving IMU samples".to_string()
            });
        }
        
        state.last_sensor_update = now;
        true
    }

    pub fn update_guidance(&mut self, state: &mut ControlLoopState, goal: [f64; 3], now: f64) {
        match state.flight_phase {
            FlightPhase::Standby | FlightPhase::Armed => {
                if state.trajectory_state.is_none() {
                    self.generate_ascent_trajectory(state, goal, now);
                }
            }
            FlightPhase::Ascent => {
                self.generate_ascent_trajectory(state, goal, now);
            }
            FlightPhase::Hover => {
                state.trajectory_state = None;
            }
            FlightPhase::Descent => {
                self.generate_descent_trajectory(state, now);
            }
            FlightPhase::Landed => {
                state.trajectory_state = None;
            }
        }
        state.last_navigation_update = now;
    }

    pub fn update_mpc(&mut self, state: &mut ControlLoopState, goal: [f64; 3], now: f64) -> Option<[f64; 3]> {
        let turned = into_launch_heading(state.launch_heading_rad).map(|turn| {
            let mut state = state.clone();
            let vehicle = &mut state.vehicle_state;
            vehicle.position = turn * vehicle.position;
            vehicle.velocity = turn * vehicle.velocity;
            vehicle.attitude = turn * vehicle.attitude;
            state.trajectory_state = state.trajectory_state.map(|t| t.rotated(&turn));
            (state, (turn * nalgebra::Vector3::from(goal)).into())
        });
        let (state, goal) = turned.as_ref().map_or((&*state, goal), |(state, goal)| (state, *goal));
        let mpc_state = self.vehicle_state_to_mpc_state(state);

        let (xref_traj, uref_traj) = if let Some(trajectory) = &state.trajectory_state {
            self.generate_mpc_reference(state, trajectory, now)
        } else if matches!(state.flight_phase, FlightPhase::Hover | FlightPhase::Ascent | FlightPhase::Descent) {
            // Hover holds the goal. Ascent and Descent without a trajectory (waiting for the first plan
            // of the phase, or after a failed solve) brake to a stop, so the vehicle stays under
            // closed-loop attitude and position control instead of freezing its actuators.
            let hover = state.flight_phase == FlightPhase::Hover;
            let (start, velocity) = if hover {
                (nalgebra::Vector3::from(goal), nalgebra::Vector3::zeros())
            } else {
                (state.vehicle_state.position, state.vehicle_state.velocity)
            };
            let horizon_steps = self.controller.get_horizon_steps();
            let mut xrefs = Vec::new();
            let mut urefs = Vec::new();
            for i in 0..=horizon_steps {
                let (p, v, a) = braking(start, velocity, i as f64 * self.controller.get_time_step());
                let u = a + nalgebra::Vector3::new(0.0, 0.0, STANDARD_GRAVITY_M_S2);
                let q = self.thrust_attitude(u.into());
                xrefs.push(Array1::from(vec![
                    p.x, p.y, p.z,
                    q.i, q.j, q.k, q.w,
                    v.x, v.y, v.z,
                    0.0, 0.0, 0.0
                ]));
                urefs.push(Array1::from(vec![0.0, 0.0, state.mass * u.norm()]));
            }
            urefs.truncate(horizon_steps);
            (xrefs, urefs)
        } else {
            return None;
        };
        
        // The controller runs much faster than its horizon step (0.02 s against 0.2 s), so the last
        // plan is advanced by the time that actually passed, not by a whole node per call.
        let elapsed = self.previous_control_time.map_or(0.0, |t| now - t);
        let warm_start = advance_sequence(&self.previous_control, elapsed / self.controller.get_time_step());
        let result = self.controller.update(&mpc_state, &xref_traj, &uref_traj, &warm_start, state.mass);
        let mut log = MpcLog {
            launch_heading_rad: state.launch_heading_rad,
            step_s: self.controller.get_time_step(),
            mass_kg: state.mass,
            state: mpc_state.iter().map(|v| *v as f32).collect(),
            reference: rows(&xref_traj),
            reference_control: rows(&uref_traj),
            plan: result.as_ref().map_or(Vec::new(), |plan| rows(plan)),
            error: result.as_ref().err().cloned(),
            ..MpcLog::default()
        };
        self.controller.describe_solve(&mut log);
        self.mpc_log = Some(log);
        if let Ok(control_sequence) = result {
            if let Some(first_control) = control_sequence.first() {
                let out = [first_control[0], first_control[1], first_control[2]];
                self.previous_control = control_sequence;
                self.previous_control_time = Some(now);
                return Some(out);
            }
        }
        None
    }

    pub fn take_mpc_log(&mut self) -> Option<MpcLog> {
        self.mpc_log.take()
    }

    fn vehicle_state_to_mpc_state(&self, state: &ControlLoopState) -> Array1<f64> {
        let quat = state.vehicle_state.attitude.quaternion();
        
        Array1::from(vec![
            state.vehicle_state.position.x,
            state.vehicle_state.position.y,
            state.vehicle_state.position.z,
            quat.i, quat.j, quat.k, quat.w,
            state.vehicle_state.velocity.x,
            state.vehicle_state.velocity.y,
            state.vehicle_state.velocity.z,
            state.vehicle_state.angular_velocity.x,
            state.vehicle_state.angular_velocity.y,
            state.vehicle_state.angular_velocity.z
        ])
    }

    /// Attitude that points body +z along the guidance thrust vector `u` (navigation frame), with no
    /// twist about the thrust axis, tilted at most the vehicle's gimbal limit (the guidance pointing
    /// constraint uses the same limit). Upright for a zero or downward vector.
    fn thrust_attitude(&self, u: [f64; 3]) -> nalgebra::Quaternion<f64> {
        let direction = nalgebra::Vector3::new(u[0], u[1], u[2]);
        if !(direction.norm() > 1e-9) || !direction.iter().all(|v| v.is_finite()) || direction.z <= 0.0 {
            return nalgebra::Quaternion::identity();
        }
        let max_tilt = self.vehicle_parameters.tvc.max_angle_rad;
        let Some(rotation) = nalgebra::UnitQuaternion::rotation_between(&nalgebra::Vector3::z(), &direction) else {
            return nalgebra::Quaternion::identity();
        };
        let (axis, angle) = rotation.axis_angle().map_or((nalgebra::Vector3::x_axis(), 0.0), |(a, t)| (a, t));
        nalgebra::UnitQuaternion::from_axis_angle(&axis, angle.min(max_tilt)).into_inner()
    }

    fn generate_mpc_reference(&self, state: &ControlLoopState, trajectory: &Trajectory, now: f64) -> (Vec<Array1<f64>>, Vec<Array1<f64>>) {
        let mut xref_traj = Vec::new();
        let mut uref_traj = Vec::new();
        
        let time_since_trajectory = now - state.trajectory_generation_time;
        let horizon_steps = self.controller.get_horizon_steps();
        let controller_dt = self.controller.get_time_step();
        
        for i in 0..=horizon_steps {
            let t_target = time_since_trajectory + (i as f64) * controller_dt;
            
            let mut interp_p = [0.0; 3];
            let mut interp_v = [0.0; 3];
            let mut interp_u;
            let mut interp_q = nalgebra::Quaternion::identity();
            let mut interp_w = nalgebra::Vector3::zeros();
            
            if t_target >= trajectory.time_of_flight_s || trajectory.positions.is_empty() {
                if let Some(&last_pos) = trajectory.positions.last() {
                    interp_p = last_pos;
                    interp_v = [0.0, 0.0, 0.0];
                    if state.flight_phase == FlightPhase::Descent {
                        // The plan is over and the vehicle still flies: sink onto the pad instead of
                        // hovering at the height navigation believes is the pad.
                        interp_p[2] -= FINAL_SINK_M_S * (t_target - trajectory.time_of_flight_s);
                        interp_v[2] = -FINAL_SINK_M_S;
                    }
                    interp_u = [0.0, 0.0, state.mass * STANDARD_GRAVITY_M_S2];
                } else {
                    interp_p = [0.0, 0.0, 0.0];
                    interp_v = [0.0, 0.0, 0.0];
                    interp_u = [0.0, 0.0, state.mass * STANDARD_GRAVITY_M_S2];
                }
            } else {
                let traj_dt = if trajectory.positions.len() > 1 {
                    (trajectory.time_of_flight_s / (trajectory.positions.len() - 1) as f64).max(1e-4)
                } else {
                    0.1
                };
                let exact_idx = t_target / traj_dt;
                let base_idx = exact_idx.floor() as usize;
                
                if trajectory.positions.len() < 2 {
                    if let Some(&pos) = trajectory.positions.first() {
                        interp_p = pos;
                        interp_v = [0.0, 0.0, 0.0];
                    }
                } else {
                    let safe_idx = base_idx.min(trajectory.positions.len() - 2);
                    let clamped_frac = (exact_idx - safe_idx as f64).clamp(0.0, 1.0);
                    
                    let p0 = trajectory.positions[safe_idx];
                    let p1 = trajectory.positions[safe_idx + 1];
                    let v0 = if safe_idx < trajectory.velocities.len() { trajectory.velocities[safe_idx] } else { [0.0, 0.0, 0.0] };
                    let v1 = if safe_idx + 1 < trajectory.velocities.len() { trajectory.velocities[safe_idx + 1] } else { [0.0, 0.0, 0.0] };
                    
                    for j in 0..3 {
                        interp_p[j] = p0[j] + clamped_frac * (p1[j] - p0[j]);
                        interp_v[j] = v0[j] + clamped_frac * (v1[j] - v0[j]);
                    }
                }
                
                let thrust_idx = base_idx.min(trajectory.thrusts.len().saturating_sub(1));
                if thrust_idx < trajectory.thrusts.len() {
                    // Guidance thrust per unit mass, navigation frame.
                    let u = trajectory.thrusts[thrust_idx];
                    let m = if thrust_idx < trajectory.masses.len() { trajectory.masses[thrust_idx] } else { state.mass };
                    let thrust_n = (u[0].powi(2) + u[1].powi(2) + u[2].powi(2)).sqrt() * m;
                    interp_u = [0.0, 0.0, thrust_n];
                    interp_q = self.thrust_attitude(u);
                } else {
                    interp_u = [0.0, 0.0, state.mass * STANDARD_GRAVITY_M_S2];
                }

                if trajectory.poses.len() >= 2 {
                    let i = base_idx.min(trajectory.poses.len() - 2);
                    let f = (exact_idx - i as f64).clamp(0.0, 1.0);
                    if let Some((q, w, u)) = pose_reference(&trajectory.poses[i].lerp(&trajectory.poses[i + 1], f)) {
                        (interp_q, interp_w, interp_u) = (q, w, u);
                    }
                }
            }

            // LCvx plans a point mass: the guidance thrust direction is followed by tilting the vehicle (attitude reference),
            // with the gimbal at trim. CoP-SOCP plans the attitude, rates and gimbal itself (see above).
            let xref = Array1::from(vec![
                interp_p[0], interp_p[1], interp_p[2],
                interp_q.i, interp_q.j, interp_q.k, interp_q.w,
                interp_v[0], interp_v[1], interp_v[2],
                interp_w.x, interp_w.y, interp_w.z
            ]);
            
            let uref = Array1::from(vec![interp_u[0], interp_u[1], interp_u[2]]);
            
            xref_traj.push(xref);
            if i < horizon_steps {
                uref_traj.push(uref);
            }
        }
        
        (xref_traj, uref_traj)
    }

    fn generate_ascent_trajectory(&mut self, state: &mut ControlLoopState, goal: [f64; 3], now: f64) {
        let max_velocity = self.vehicle_parameters.ascent_max_velocity_m_s;
        self.generate_trajectory(state, goal, max_velocity, "Ascent", now);
    }

    fn generate_descent_trajectory(&mut self, state: &mut ControlLoopState, now: f64) {
        let landing_point = [0.0, 0.0, crate::state::PAD_COM_HEIGHT_M];
        let max_velocity = self.vehicle_parameters.descent_max_velocity_m_s;
        self.generate_trajectory(state, landing_point, max_velocity, "Descent", now);
    }

    fn generate_trajectory(&mut self, state: &mut ControlLoopState, target: [f64; 3], max_velocity: f64, name: &str, now: f64) {
        let vehicle = &state.vehicle_state;
        let turn = into_launch_heading(state.launch_heading_rad);
        let mut input = GuidanceInput {
            time: now,
            phase: state.flight_phase,
            phase_id: self.phase_id,
            position: vehicle.position.into(),
            velocity: vehicle.velocity.into(),
            attitude: vehicle.attitude,
            angular_velocity: vehicle.angular_velocity,
            mass_kg: state.mass,
            dry_mass_kg: vehicle.dry_mass,
            target,
            max_velocity_m_s: max_velocity,
        };
        if let Some(turn) = &turn {
            input.position = (turn * vehicle.position).into();
            input.velocity = (turn * vehicle.velocity).into();
            input.attitude = turn * vehicle.attitude;
            input.target = (turn * nalgebra::Vector3::from(target)).into();
        }
        let outcome = self.guidance.plan(&input);
        self.guidance_pending = matches!(outcome, GuidanceOutcome::Pending);

        match outcome {
            GuidanceOutcome::Ready { trajectory, planned_at } => {
                let backup = state.flight_phase == FlightPhase::Descent && trajectory.planner == Planner::Lcvx;
                let msg = format!(
                    "{}{} trajectory regenerated by {}: {:.2}s flight time",
                    if backup { "Warning: CoP-SOCP found no landing. " } else { "" },
                    name, trajectory.planner, trajectory.time_of_flight_s
                );
                state.trajectory_state = Some(match &turn {
                    Some(turn) => trajectory.rotated(&turn.inverse()),
                    None => trajectory,
                });
                // The reference starts where the plan started, which is earlier than now when the
                // planner runs on its own thread.
                state.trajectory_generation_time = planned_at;
                println!("{}", msg);
                state.diagnostics_queue.push(msg);
            }
            GuidanceOutcome::Unchanged => {}
            GuidanceOutcome::Pending => {}
            GuidanceOutcome::Failed => {
                let msg = format!("Warning: {} trajectory regeneration failed; keeping the last trajectory, or holding position if there is none.", name);
                println!("{}", msg);
                state.diagnostics_queue.push(msg);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn trajectory(thrust: [f64; 3]) -> Trajectory {
        Trajectory {
            positions: vec![[0.0, 0.0, 10.0], [1.0, 0.0, 10.0], [2.0, 0.0, 10.0]],
            velocities: vec![[1.0, 0.0, 0.0]; 3],
            masses: vec![70.0; 3],
            thrusts: vec![thrust; 3],
            time_of_flight_s: 10.0,
            ..Default::default()
        }
    }

    #[test]
    fn braking_comes_to_rest_and_stays_there() {
        let (p, v) = (nalgebra::Vector3::new(1.0, 2.0, 20.0), nalgebra::Vector3::new(0.0, 0.0, 8.0));
        assert_eq!(braking(p, v, 0.0), (p, v, nalgebra::Vector3::new(0.0, 0.0, -BRAKING_M_S2)));
        let top = 20.0 + 8.0 * 8.0 / (2.0 * BRAKING_M_S2);
        for t in [8.0 / BRAKING_M_S2, 100.0] {
            let (p, v, a) = braking(p, v, t);
            assert!((p - nalgebra::Vector3::new(1.0, 2.0, top)).norm() < 1e-9 && v.norm() < 1e-9 && a.norm() < 1e-9);
        }
        assert_eq!(braking(p, nalgebra::Vector3::zeros(), 1.0).0, p);
    }

    #[test]
    fn mpc_reference_follows_the_guidance_thrust_direction() {
        let autopilot = Autopilot::new();
        let state = ControlLoopState::default();
        // 1 m/s^2 east on top of hover: the vehicle should lean toward +x (rotation about +y).
        let u = [1.0, 0.0, 9.81];
        let (xref, uref) = autopilot.generate_mpc_reference(&state, &trajectory(u), 0.0);
        let q = nalgebra::UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(xref[0][6], xref[0][3], xref[0][4], xref[0][5]));
        let body_z = q * nalgebra::Vector3::z();
        let expected = nalgebra::Vector3::new(u[0], u[1], u[2]).normalize();
        assert!((body_z - expected).norm() < 1e-9, "body z {body_z:?} vs thrust direction {expected:?}");
        assert!(q.j > 0.0, "lean east is a positive rotation about +y");
        let magnitude = (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt() * 70.0;
        assert!((uref[0][2] - magnitude).abs() < 1e-9);
        assert_eq!((uref[0][0], uref[0][1]), (0.0, 0.0), "gimbal reference stays at trim");
    }

    /// Fed to the MPC's own model, a planned pose must give back the planned thrust vector.
    #[test]
    fn a_planned_pose_becomes_attitude_rate_and_gimbal_references() {
        let body_axis = nalgebra::Vector3::new(0.1, -0.05, 1.0).normalize();
        let pose = PoseNode {
            body_axis,
            body_rate: body_axis.cross(&nalgebra::Vector3::new(0.2, 0.1, 0.0)),
            thrust_n: nalgebra::Vector3::new(120.0, 30.0, 690.0),
        };
        let mut plan = trajectory([0.0, 0.0, 9.81]);
        plan.poses = vec![pose; 3];
        let (xref, uref) = Autopilot::new().generate_mpc_reference(&ControlLoopState::default(), &plan, 0.0);
        let q = nalgebra::UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(xref[0][6], xref[0][3], xref[0][4], xref[0][5]));
        assert!((q * nalgebra::Vector3::z() - body_axis).norm() < 1e-9);
        let rate = q * nalgebra::Vector3::new(xref[0][10], xref[0][11], xref[0][12]);
        assert!((rate - pose.body_rate).norm() < 1e-9);
        let (theta, phi, thrust) = (uref[0][0], uref[0][1], uref[0][2]);
        let body = nalgebra::Vector3::new(theta.sin() * phi.cos(), phi.sin(), theta.cos() * phi.cos());
        assert!((q * body * thrust - pose.thrust_n).norm() < 1e-9);
    }

    #[test]
    fn a_landing_plan_that_ran_out_sinks_onto_the_pad() {
        let mut plan = trajectory([0.0, 0.0, 9.81]);
        let mut state = ControlLoopState::default();
        for planner in [Planner::CopSocp, Planner::Lcvx] {
            plan.planner = planner;
            state.flight_phase = FlightPhase::Descent;
            let (xref, _) = Autopilot::new().generate_mpc_reference(&state, &plan, plan.time_of_flight_s + 1.0);
            assert!((xref[0][2] - (10.0 - FINAL_SINK_M_S)).abs() < 1e-9);
            assert_eq!(xref[0][9], -FINAL_SINK_M_S);
        }
        // An ascent plan that ran out holds its end point.
        state.flight_phase = FlightPhase::Ascent;
        let (xref, _) = Autopilot::new().generate_mpc_reference(&state, &plan, plan.time_of_flight_s + 1.0);
        assert_eq!((xref[0][2], xref[0][9]), (10.0, 0.0));
    }

    /// The whole problem turned about the vertical has the same solution in body axes.
    #[test]
    fn flying_at_another_heading_gives_the_same_commands() {
        let commands = |heading: f64| {
            let turn = nalgebra::UnitQuaternion::from_axis_angle(&nalgebra::Vector3::z_axis(), heading);
            let mut state = ControlLoopState::default();
            state.flight_phase = FlightPhase::Descent;
            state.launch_heading_rad = heading;
            state.vehicle_state.position = turn * nalgebra::Vector3::new(0.5, -0.8, 10.5);
            state.vehicle_state.velocity = turn * nalgebra::Vector3::new(0.3, 0.2, -1.0);
            state.vehicle_state.attitude = turn * nalgebra::UnitQuaternion::from_euler_angles(0.03, -0.05, 0.0);
            let mut plan = trajectory([0.4, 0.2, 9.81]);
            let axis = nalgebra::Vector3::new(0.05, 0.02, 1.0).normalize();
            plan.poses = vec![PoseNode { body_axis: axis, body_rate: nalgebra::Vector3::new(0.01, 0.02, 0.0), thrust_n: axis * 690.0 }; 3];
            state.trajectory_state = Some(plan.rotated(&turn));
            let mut autopilot = Autopilot::new();
            autopilot.set_flight_phase(FlightPhase::Descent);
            let command = autopilot.update_mpc(&mut state, [0.0, 0.0, 50.0], 0.5).unwrap();
            autopilot.update_guidance(&mut state, [0.0, 0.0, 50.0], 1.0);
            (command, state.trajectory_state.unwrap().rotated(&turn.inverse()))
        };
        let (reference, plan) = commands(0.0);
        for heading in [2.0, -3.0] {
            let (command, turned_plan) = commands(heading);
            for (a, b, tolerance) in [(command[0], reference[0], 1e-3), (command[1], reference[1], 1e-3), (command[2], reference[2], 1.0)] {
                assert!((a - b).abs() < tolerance, "heading {heading}: {command:?} vs {reference:?}");
            }
            assert_eq!(turned_plan.positions.len(), plan.positions.len());
            for (a, b) in turned_plan.positions.iter().zip(&plan.positions) {
                assert!((nalgebra::Vector3::from(*a) - nalgebra::Vector3::from(*b)).norm() < 0.02, "{a:?} vs {b:?}");
            }
        }
    }

    #[test]
    fn warm_start_advances_by_elapsed_time() {
        let plan: Vec<Array1<f64>> = (0..4).map(|i| Array1::from(vec![0.0, 0.0, 100.0 * i as f64])).collect();
        let thrust = |nodes: f64| advance_sequence(&plan, nodes).iter().map(|u| u[2]).collect::<Vec<_>>();
        assert_eq!(thrust(0.0), [0.0, 100.0, 200.0, 300.0]);
        // 0.05 s into a 0.2 s node is a quarter of a node, not a whole one.
        assert_eq!(thrust(0.25), [25.0, 125.0, 225.0, 300.0]);
        assert_eq!(thrust(1.0), [100.0, 200.0, 300.0, 300.0]);
        assert_eq!(thrust(50.0), [300.0; 4]);
        assert_eq!(thrust(f64::NAN), thrust(0.0));
    }

    #[test]
    fn configuring_a_vehicle_updates_the_mpc_mass_model() {
        let mut autopilot = Autopilot::new();
        let mut parameters = VehicleParameters::default();
        parameters.engines[0].propulsion.specific_impulse_s *= 0.5;
        let alpha = parameters.engines[0].propulsion.alpha();
        autopilot.configure_vehicle(&parameters, alpha);
        let mpc = autopilot.mpc_mut().unwrap();
        assert_eq!(mpc.mdot_per_newton, alpha);
        assert_eq!(mpc.dry_mass_kg, parameters.dry_mass_kg());
    }

    #[test]
    fn thrust_attitude_is_limited_and_upright_when_undefined() {
        let autopilot = Autopilot::new();
        let max_tilt = autopilot.vehicle_parameters.tvc.max_angle_rad;
        let q = nalgebra::UnitQuaternion::from_quaternion(autopilot.thrust_attitude([10.0, 0.0, 1.0]));
        let tilt = (q * nalgebra::Vector3::z()).z.acos();
        assert!((tilt - max_tilt).abs() < 1e-9, "tilt {tilt} vs limit {max_tilt}");
        for u in [[0.0; 3], [0.0, 0.0, -1.0], [f64::NAN, 0.0, 1.0]] {
            assert_eq!(autopilot.thrust_attitude(u), nalgebra::Quaternion::identity());
        }
    }
}
