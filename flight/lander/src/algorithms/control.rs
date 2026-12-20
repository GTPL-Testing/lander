use ndarray::{Array1, Array2};
use std::any::Any;
extern crate MPC as mpc_crate;
use super::Controller;
use crate::state::FlightPhase;

pub struct MPC {
    pub n: usize,
    pub m: usize,
    pub n_steps: usize,
    pub dt: f64,
    pub mass: f64,
    pub min_thrust: f64,
    pub max_thrust: f64,
    /// Live full tensor about vehicle CoM, in body axes.
    pub inertia_kg_m2: nalgebra::Matrix3<f64>,
    pub gimbal_limit_rad: f64,
    /// Gimbal point to CoM along the thrust axis [m], from the vehicle parameters, kept current
    /// with the remaining propellant by the autopilot. None if the vehicle file does not give it.
    pub gimbal_lever_arm_m: Option<f64>,
    /// Dry mass [kg]: the prediction model's mass depletion stops here.
    pub dry_mass_kg: f64,
    /// Propellant mass flow per newton of thrust, 1 / (Isp g0) [kg/(N s)].
    pub mdot_per_newton: f64,
    /// Outcome of the last solve.
    pub last_status: mpc_crate::MpcStatus,
    pub q: Array2<f64>,
    pub r: Array2<f64>,
    pub qn: Array2<f64>,
    pub smoothing_weight: f64,
    pub system_time: f64,
    pub update_rate: f64,
    pub last_solve_time: f64,
    pub flight_phase: FlightPhase,
    pub reset_warm_start: bool,
    pub manual_weights: bool,
    pub panoc_cache: optimization_engine::panoc::PANOCCache,
}

impl Clone for MPC {
    fn clone(&self) -> Self {
        let n_dim_u = self.m * self.n_steps;
        Self {
            n: self.n,
            m: self.m,
            n_steps: self.n_steps,
            dt: self.dt,
            mass: self.mass,
            min_thrust: self.min_thrust,
            max_thrust: self.max_thrust,
            inertia_kg_m2: self.inertia_kg_m2,
            gimbal_limit_rad: self.gimbal_limit_rad,
            gimbal_lever_arm_m: self.gimbal_lever_arm_m,
            dry_mass_kg: self.dry_mass_kg,
            mdot_per_newton: self.mdot_per_newton,
            last_status: self.last_status,
            q: self.q.clone(),
            r: self.r.clone(),
            qn: self.qn.clone(),
            smoothing_weight: self.smoothing_weight,
            system_time: self.system_time,
            update_rate: self.update_rate,
            last_solve_time: self.last_solve_time,
            flight_phase: self.flight_phase,
            reset_warm_start: self.reset_warm_start,
            manual_weights: self.manual_weights,
            panoc_cache: optimization_engine::panoc::PANOCCache::new(n_dim_u, 1e-4, 20),
        }
    }
}

impl std::fmt::Debug for MPC {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MPC")
            .field("n", &self.n)
            .field("m", &self.m)
            .field("n_steps", &self.n_steps)
            .field("dt", &self.dt)
            .field("mass", &self.mass)
            .field("min_thrust", &self.min_thrust)
            .field("max_thrust", &self.max_thrust)
            .finish()
    }
}

impl MPC {
    pub fn new() -> Self {
        let vehicle = crate::vehicle::VehicleParameters::default();
        let n = 13;
        let m = 3;
        let n_steps = 10;
        let dt = 0.2;
        
        let q_vec = vec![
            20.0, 20.0, 70.0,   // position x, y, z
            6000.0, 6000.0, 6000.0, 0.0, // quaternion qx, qy, qz, qw
            30.0, 30.0, 50.0,        // linear velocities x_dot, y_dot, z_dot
            100.0, 100.0, 100.0          // angular velocities wx, wy, wz
        ];
        let q = Array2::<f64>::from_diag(&Array1::from(q_vec));
        
        let r = Array2::<f64>::from_diag(&Array1::from(vec![50.0, 50.0, 1.0]));
        
        let qn_vec = vec![
            40.0, 40.0, 80.0,   // position x, y, z
            10000.0, 10000.0, 10000.0, 0.0, // quaternion qx, qy, qz, qw
            20.0, 20.0, 100.0,        // linear velocities x_dot, y_dot, z_dot
            50.0, 50.0, 50.0          // angular velocities wx, wy, wz
        ];
        let qn = Array2::<f64>::from_diag(&Array1::from(qn_vec));
        
        let panoc_cache = optimization_engine::panoc::PANOCCache::new(m * n_steps, 1e-4, 20);
        
        Self {
            n,
            m,
            n_steps,
            dt,
            mass: vehicle.initial_mass_kg(),
            min_thrust: vehicle.min_thrust_n(),
            max_thrust: vehicle.max_thrust_n(),
            inertia_kg_m2: vehicle.mass_properties().inertia_kg_m2,
            gimbal_limit_rad: vehicle.tvc.max_angle_rad,
            gimbal_lever_arm_m: vehicle.tvc.lever_arm_m(1.0),
            dry_mass_kg: vehicle.dry_mass_kg(),
            mdot_per_newton: vehicle.engines[0].propulsion.alpha(),
            last_status: mpc_crate::MpcStatus::Converged,
            q,
            r,
            qn,
            smoothing_weight: 0.01,
            system_time: 0.0,
            update_rate: 50.0,
            last_solve_time: 0.0,
            flight_phase: FlightPhase::Standby,
            reset_warm_start: false,
            manual_weights: false,
            panoc_cache,
        }
    }

    /// The MPC's prediction model: the current mass, the vehicle's dry mass, inertia (updated with
    /// the remaining propellant), gimbal lever arm and mass flow.
    pub fn plant_model(&self) -> Result<mpc_crate::PlantModel, String> {
        let lever_arm = self.gimbal_lever_arm_m.ok_or("vehicle parameters give no gimbal lever arm")?;
        Ok(mpc_crate::PlantModel {
            mass_kg: self.mass,
            dry_mass_kg: self.dry_mass_kg,
            moi: Array2::from_shape_fn((3, 3), |(r, c)| self.inertia_kg_m2[(r, c)]),
            thrust_arm_m: lever_arm,
            mdot_per_newton: self.mdot_per_newton,
            gravity: mpc_crate::GRAVITY,
        })
    }

    /// Clear solver history after changing the starting state or horizon, preserving tuning.
    pub fn reset(&mut self, mass: f64, now: f64) {
        self.mass = mass;
        self.system_time = now;
        self.last_solve_time = now;
        self.reset_warm_start = true;
        self.panoc_cache = optimization_engine::panoc::PANOCCache::new(self.m * self.n_steps, 1e-4, 20);
    }

    pub fn set_manual_weights(
        &mut self,
        use_manual: bool,
        q: Option<Array2<f64>>,
        r: Option<Array2<f64>>,
        qn: Option<Array2<f64>>,
    ) {
        self.manual_weights = use_manual;
        if use_manual {
            if let Some(q_mat) = q {
                self.q = q_mat;
            }
            if let Some(r_mat) = r {
                self.r = r_mat;
            }
            if let Some(qn_mat) = qn {
                self.qn = qn_mat;
            }
        }
    }
    
    pub fn update(&mut self, current_state: &Array1<f64>, reference_trajectory: &Vec<Array1<f64>>, 
                  uref_trajectory: &Vec<Array1<f64>>, warm_start: &Vec<Array1<f64>>, mass: f64) -> Result<Vec<Array1<f64>>, String> {
        self.mass = mass;
        
        let mut u_warm = warm_start.clone();
        if self.reset_warm_start {
            self.reset_warm_start = false;
            for i in 0..self.n_steps.min(uref_trajectory.len()) {
                u_warm[i] = uref_trajectory[i].clone();
            }
        } else {
            for i in 0..self.n_steps.min(uref_trajectory.len()) {
                if u_warm[i][2].abs() < 1e-3 {
                    u_warm[i] = uref_trajectory[i].clone();
                }
            }
        }
        
        let plant = self.plant_model()?;
        let u_min = Array1::from(vec![-self.gimbal_limit_rad, -self.gimbal_limit_rad, self.min_thrust]);
        let u_max = Array1::from(vec![self.gimbal_limit_rad, self.gimbal_limit_rad, self.max_thrust]);

        let trace = std::env::var_os("GTPL_NOV17_TRACE").is_some();
        let warm_start_for_trace = if trace { u_warm.clone() } else { Vec::new() };
        let (u_warm_seq, _, u_apply, info) = mpc_crate::mpc_step(
            current_state,
            &mut u_warm,
            reference_trajectory,
            &self.q,
            &self.r,
            &self.qn,
            &u_min,
            &u_max,
            3,
            &plant,
            self.dt,
        );
        self.last_status = info.status;
        match info.status {
            // An accepted step, or (line search failed) the bound-projected warm start, which is
            // the previous plan shifted by one step: both are flyable.
            mpc_crate::MpcStatus::Converged
            | mpc_crate::MpcStatus::MaxIterations
            | mpc_crate::MpcStatus::LineSearchFailed => {}
            // The caller holds the last command (see Autopilot::update_mpc).
            status => {
                return Err(format!("MPC {:?}: {}", status, info.message.unwrap_or_default()));
            }
        }
        if u_warm_seq.len() < self.n_steps.saturating_sub(1) || !u_apply.iter().all(|v| v.is_finite()) {
            return Err("MPC returned an incomplete or non-finite sequence".to_string());
        }

        let mut U_optimal = vec![u_apply];
        U_optimal.extend(u_warm_seq[0..self.n_steps - 1].to_vec());
        
        if trace {
            let mut violation = [0.0_f64; 3];
            let mut warm_violation = [0.0_f64; 3];
            let mut nonfinite = 0;
            for (sequence, maxima) in [(&U_optimal, &mut violation), (&warm_start_for_trace, &mut warm_violation)] {
                for u in sequence {
                    for axis in 0..3 {
                        if u[axis].is_finite() {
                            maxima[axis] = maxima[axis].max((u_min[axis] - u[axis]).max(u[axis] - u_max[axis]));
                        } else {
                            nonfinite += 1;
                        }
                    }
                }
            }
            eprintln!("NOV17_BOX final={violation:?} warm={warm_violation:?} nonfinite={nonfinite}");
        }
        Ok(U_optimal)
    }
}

impl Controller for MPC {
    fn update(
        &mut self,
        current_state: &Array1<f64>,
        reference_trajectory: &[Array1<f64>],
        uref_trajectory: &[Array1<f64>],
        warm_start: &[Array1<f64>],
        mass: f64,
    ) -> Result<Vec<Array1<f64>>, String> {
        self.update(
            current_state,
            &reference_trajectory.to_vec(),
            &uref_trajectory.to_vec(),
            &warm_start.to_vec(),
            mass,
        )
    }
    
    fn get_horizon_steps(&self) -> usize {
        self.n_steps
    }
    
    fn get_time_step(&self) -> f64 {
        self.dt
    }

    fn set_flight_phase(&mut self, phase: FlightPhase) {
        self.flight_phase = phase;
        self.reset_warm_start = true;
        if !self.manual_weights {
            match phase {
                FlightPhase::Ascent => {
                    self.q = Array2::<f64>::from_diag(&Array1::from(vec![
                        150.0, 150.0, 600.0,
                        40000.0, 40000.0, 0.0, 0.0,
                        100.0, 100.0, 2000.0,
                        500.0, 500.0, 500.0
                    ]));
                    self.r = Array2::<f64>::from_diag(&Array1::from(vec![50.0, 50.0, 0.005]));
                    self.qn = Array2::<f64>::from_diag(&Array1::from(vec![
                        150.0, 150.0, 600.0,
                        50000.0, 50000.0, 0.0, 0.0,
                        100.0, 100.0, 200.0,
                        1000.0, 1000.0, 1000.0
                    ]));
                }
                FlightPhase::Hover => {
                    self.q = Array2::<f64>::from_diag(&Array1::from(vec![
                        200.0, 200.0, 800.0,
                        60000.0, 60000.0, 0.0, 0.0,
                        100.0, 100.0, 250.0,
                        500.0, 500.0, 500.0
                    ]));
                    self.r = Array2::<f64>::from_diag(&Array1::from(vec![50.0, 50.0, 1.0]));
                    self.qn = Array2::<f64>::from_diag(&Array1::from(vec![
                        200.0, 200.0, 1000.0,
                        100000.0, 100000.0, 0.0, 0.0,
                        100.0, 100.0, 300.0,
                        1000.0, 1000.0, 1000.0
                    ]));
                }
                // FlightPhase::Descent => {
                //     self.q = Array2::<f64>::from_diag(&Array1::from(vec![
                //         300.0, 300.0, 800.0,
                //         100000.0, 100000.0, 0.0, 0.0,
                //         100.0, 100.0, 6000.0,
                //         500.0, 500.0, 500.0
                //     ]));
                //     self.r = Array2::<f64>::from_diag(&Array1::from(vec![50.0, 50.0, 0.005]));
                //     self.qn = Array2::<f64>::from_diag(&Array1::from(vec![
                //         150.0, 150.0, 50000.0,
                //         120000.0, 120000.0, 0.0, 0.0,
                //         100.0, 100.0, 200.0,
                //         1000.0, 1000.0, 1000.0
                //     ]));
                // }
                FlightPhase::Descent => {
                    self.q = Array2::<f64>::from_diag(&Array1::from(vec![
                        63.50988949825596, 63.50988949825596, 946.260417689045,
                        742900.8388804018, 742900.8388804018, 0.0, 0.0,
                        603.5557178399907, 603.5557178399907, 29000.196886678063,
                        11491.26826743796, 11491.26826743796, 622.1444989888226
                    ]));
                    self.r = Array2::<f64>::from_diag(&Array1::from(vec![36.07731488312801, 36.07731488312801, 0.01225425568348351]));
                    self.qn = Array2::<f64>::from_diag(&Array1::from(vec![
                        37.098008383796135, 37.098008383796135, 2900.6586839033803,
                        2146796.4902601726, 2146796.4902601726, 0.0, 0.0,
                        266.4773620259802, 266.4773620259802, 21339.235884421676,
                        10928.714433495239, 10928.714433495239, 16158.617448578461
                    ]));
                }
                _ => {}
            }
        }
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

#[cfg(test)]
mod hover_tests {
    use super::*;
    use crate::algorithms::Controller;

    fn hover_state(z: f64) -> Array1<f64> {
        Array1::from(vec![0.0, 0.0, z, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    }

    #[test]
    fn hover_at_the_goal_commands_hover_thrust() {
        let mut mpc = MPC::new();
        Controller::set_flight_phase(&mut mpc, FlightPhase::Hover);
        let mass = mpc.mass;
        let weight = mass * crate::state::STANDARD_GRAVITY_M_S2;
        let xref = vec![hover_state(50.0); mpc.n_steps + 1];
        let uref = vec![Array1::from(vec![0.0, 0.0, weight]); mpc.n_steps];
        let mut warm = uref.clone();
        // Several solves with the warm start shifted, as in flight.
        let mut thrust = 0.0;
        for _ in 0..5 {
            let u = mpc.update(&hover_state(50.0), &xref, &uref, &warm, mass).unwrap();
            thrust = u[0][2];
            warm = u;
        }
        assert!(
            (thrust - weight).abs() < 0.05 * weight,
            "hover thrust {thrust:.1} N vs weight {weight:.1} N (min thrust {:.1} N)",
            mpc.min_thrust
        );
    }

    #[test]
    fn plant_model_comes_from_the_vehicle_parameters() {
        let source = vehicle::full_scale();
        let mpc = MPC::new();
        let plant = mpc.plant_model().unwrap();
        assert_eq!(plant.thrust_arm_m, source.tvc.lever_arm_wet_m.unwrap());
        assert_eq!(plant.dry_mass_kg, source.mass.dry_kg);
        assert_eq!(plant.moi[(1, 1)], source.mass.inertia_wet_kg_m2.unwrap()[1]);
        // Same Isp; Lander's mass model rounds g0 to 9.81.
        let alpha = source.propulsion.alpha().unwrap();
        assert!((plant.mdot_per_newton - alpha).abs() < 1e-3 * alpha);
    }

    #[test]
    fn invalid_input_is_an_error_not_a_command() {
        let mut mpc = MPC::new();
        let mass = mpc.mass;
        let mut bad = hover_state(50.0);
        bad[2] = f64::NAN;
        let xref = vec![hover_state(50.0); mpc.n_steps + 1];
        let uref = vec![Array1::from(vec![0.0, 0.0, mass * 9.81]); mpc.n_steps];
        assert!(mpc.update(&bad, &xref, &uref, &uref, mass).is_err());
        assert_eq!(mpc.last_status, mpc_crate::MpcStatus::InvalidInput);
    }
}
