use ndarray::Array1;
use crate::state::{SensorData, ControlLoopState, FlightPhase, STANDARD_GRAVITY_M_S2};
use crate::algorithms::{Navigator, GuidancePlanner, GuidanceOutcome, Controller};
use crate::algorithms::navigator;
use crate::algorithms::guidance::Lossless;
use crate::algorithms::control::MPC;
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

pub struct Autopilot {
    navigator: Box<dyn Navigator>,
    guidance: Box<dyn GuidancePlanner>,
    controller: Box<dyn Controller>,
    /// Last accepted control sequence, one entry per horizon node, starting at `previous_control_time`.
    previous_control: Vec<Array1<f64>>,
    previous_control_time: Option<f64>,
    vehicle_parameters: VehicleParameters,
}

impl Autopilot {
    pub fn new() -> Self {
        let vehicle_parameters = VehicleParameters::default();
        let mut lossless = Lossless::new();
        let mpc = MPC::new();
        
        // Configure default parameters
        lossless.max_velocity = vehicle_parameters.descent_max_velocity_m_s;
        
        let previous_control = vec![Array1::from(vec![0.0, 0.0, vehicle_parameters.initial_mass_kg() * STANDARD_GRAVITY_M_S2]); mpc.n_steps];
        
        Self {
            navigator: Box::new(navigator::Navigator::new()),
            guidance: Box::new(lossless),
            controller: Box::new(mpc),
            previous_control,
            previous_control_time: None,
            vehicle_parameters,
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
        if let Some(lossless) = self.lossless_mut() {
            lossless.dry_mass = parameters.dry_mass_kg();
            lossless.lower_thrust_bound = parameters.min_thrust_n();
            lossless.upper_thrust_bound = parameters.max_thrust_n();
            lossless.tvc_range_rad = parameters.tvc.max_angle_rad;
            lossless.alpha = guidance_alpha;
        }
    }

    pub fn set_flight_phase(&mut self, phase: FlightPhase) {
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
        (self.guidance.as_mut() as &mut dyn std::any::Any).downcast_mut()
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
        let mpc_state = self.vehicle_state_to_mpc_state(state);

        let (xref_traj, uref_traj) = if let Some(trajectory) = &state.trajectory_state {
            self.generate_mpc_reference(state, trajectory, now)
        } else if matches!(state.flight_phase, FlightPhase::Hover | FlightPhase::Ascent | FlightPhase::Descent) {
            // Hover holds the goal. Ascent and Descent without a trajectory (waiting for the first plan
            // of the phase, or after a failed solve) hold the current position, so the vehicle stays
            // under closed-loop attitude and position control instead of freezing its actuators.
            let goal = if state.flight_phase == FlightPhase::Hover {
                goal
            } else {
                let p = state.vehicle_state.position;
                [p.x, p.y, p.z]
            };
            let horizon_steps = self.controller.get_horizon_steps();
            let mut xrefs = Vec::new();
            let mut urefs = Vec::new();
            for _ in 0..=horizon_steps {
                xrefs.push(Array1::from(vec![
                    goal[0], goal[1], goal[2],
                    0.0, 0.0, 0.0, 1.0,
                    0.0, 0.0, 0.0,
                    0.0, 0.0, 0.0
                ]));
                urefs.push(Array1::from(vec![0.0, 0.0, state.mass * STANDARD_GRAVITY_M_S2]));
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
        if let Ok(control_sequence) = self.controller.update(&mpc_state, &xref_traj, &uref_traj, &warm_start, state.mass) {
            if let Some(first_control) = control_sequence.first() {
                let out = [first_control[0], first_control[1], first_control[2]];
                self.previous_control = control_sequence;
                self.previous_control_time = Some(now);
                return Some(out);
            }
        }
        None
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

    fn generate_mpc_reference(&self, state: &ControlLoopState, trajectory: &rust_lossless::TrajectoryResult, now: f64) -> (Vec<Array1<f64>>, Vec<Array1<f64>>) {
        let mut xref_traj = Vec::new();
        let mut uref_traj = Vec::new();
        
        let time_since_trajectory = now - state.trajectory_generation_time;
        let horizon_steps = self.controller.get_horizon_steps();
        let controller_dt = self.controller.get_time_step();
        
        for i in 0..=horizon_steps {
            let t_target = time_since_trajectory + (i as f64) * controller_dt;
            
            let mut interp_p = [0.0; 3];
            let mut interp_v = [0.0; 3];
            let interp_u;
            let mut interp_q = nalgebra::Quaternion::identity();
            
            if t_target >= trajectory.time_of_flight_s || trajectory.positions.is_empty() {
                if let Some(&last_pos) = trajectory.positions.last() {
                    interp_p = last_pos;
                    interp_v = [0.0, 0.0, 0.0];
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
            }

            // The guidance thrust direction is followed by tilting the vehicle (attitude reference),
            // with the gimbal at trim; it used to be discarded (attitude reference always upright).
            let xref = Array1::from(vec![
                interp_p[0], interp_p[1], interp_p[2],
                interp_q.i, interp_q.j, interp_q.k, interp_q.w,
                interp_v[0], interp_v[1], interp_v[2],
                0.0, 0.0, 0.0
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
        let current_pos = state.vehicle_state.position;
        let current_vel = state.vehicle_state.velocity;
        let propellant_mass = state.mass - state.vehicle_state.dry_mass;

        self.guidance.configure(max_velocity, self.vehicle_parameters.min_thrust_n(), state.vehicle_state.dry_mass);

        match self.guidance.plan(
            [current_pos.x, current_pos.y, current_pos.z],
            [current_vel.x, current_vel.y, current_vel.z],
            target,
            propellant_mass,
            now,
        ) {
            GuidanceOutcome::Ready { trajectory, planned_at, target: planned_target } if planned_target == target => {
                let msg = format!("{} trajectory regenerated: {:.2}s flight time", name, trajectory.time_of_flight_s);
                state.trajectory_state = Some(trajectory);
                // The reference starts where the plan started, which is earlier than now when the
                // planner runs on its own thread.
                state.trajectory_generation_time = planned_at;
                println!("{}", msg);
                state.diagnostics_queue.push(msg);
            }
            GuidanceOutcome::Ready { .. } => {
                // Planned for the previous phase's target (an asynchronous solve that finished
                // after a phase change): discard; the next guidance tick plans again.
            }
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

    fn trajectory(thrust: [f64; 3]) -> rust_lossless::TrajectoryResult {
        rust_lossless::TrajectoryResult {
            positions: vec![[0.0, 0.0, 10.0], [1.0, 0.0, 10.0], [2.0, 0.0, 10.0]],
            velocities: vec![[1.0, 0.0, 0.0]; 3],
            masses: vec![70.0; 3],
            thrusts: vec![thrust; 3],
            sigmas: Vec::new(),
            time_of_flight_s: 10.0,
        }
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
