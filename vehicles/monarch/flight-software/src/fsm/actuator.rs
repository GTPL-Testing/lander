use crate::state::{ControlLoopState, FlightPhase};
use crate::vehicle::{TvcModel, TvcParameters, VehicleParameters, SlewLimitedTvc};

/// Turns controller requests into actuator commands: TVC model (slew limiting), then absolute
/// limits (gimbal to the vehicle's gimbal limit, thrust to the engine's range in flight), and the
/// RCS roll controller, which only runs in flight.
pub struct ActuatorController {
    rcs_controller: crate::algorithms::rcs::RcsController,
    tvc: Box<dyn TvcModel>,
    tvc_parameters: TvcParameters,
    /// Engine throttle range [N]; thrust commands in flight are clamped to it.
    min_thrust_n: f64,
    max_thrust_n: f64,
}

impl ActuatorController {
    pub fn rcs_mut(&mut self) -> &mut crate::algorithms::rcs::RcsController {
        &mut self.rcs_controller
    }

    pub fn new() -> Self {
        let vehicle = VehicleParameters::default();
        Self {
            rcs_controller: crate::algorithms::rcs::RcsController::new(),
            tvc: Box::new(SlewLimitedTvc),
            tvc_parameters: vehicle.tvc,
            min_thrust_n: vehicle.min_thrust_n(),
            max_thrust_n: vehicle.max_thrust_n(),
        }
    }

    pub fn set_thrust_limits(&mut self, min_thrust_n: f64, max_thrust_n: f64) {
        self.min_thrust_n = min_thrust_n;
        self.max_thrust_n = max_thrust_n;
    }

    pub fn thrust_limits(&self) -> (f64, f64) {
        (self.min_thrust_n, self.max_thrust_n)
    }

    /// Absolute limits, applied after the TVC model: gimbal within the vehicle's gimbal limit;
    /// thrust within the engine's range in flight and zero elsewhere.
    fn limit(&self, control: [f64; 3], phase: FlightPhase) -> [f64; 3] {
        let gimbal = self.tvc_parameters.max_angle_rad;
        let thrust = if in_flight(phase) {
            control[2].clamp(self.min_thrust_n, self.max_thrust_n)
        } else {
            0.0
        };
        [control[0].clamp(-gimbal, gimbal), control[1].clamp(-gimbal, gimbal), thrust]
    }

    pub fn set_tvc(&mut self, model: Box<dyn TvcModel>, parameters: TvcParameters) {
        self.tvc = model;
        self.tvc_parameters = parameters;
    }

    pub fn reset_tvc(&mut self, now: f64) {
        self.tvc.reset(now);
    }

    pub fn jog(&mut self, state: &ControlLoopState, requested: [f64; 3], now: f64) -> [f64; 3] {
        let previous = [state.last_gimbal_theta, state.last_gimbal_phi, state.last_thrust];
        self.tvc.jog(requested, previous, &state.vehicle_state, &self.tvc_parameters, now)
    }

    pub fn update(
        &mut self,
        state: &mut ControlLoopState,
        mpc_control_output: Option<[f64; 3]>,
        now: f64,
    ) -> [f64; 4] {
        let phase = state.flight_phase;
        if let Some(first_control) = mpc_control_output {
            let previous = [state.last_gimbal_theta, state.last_gimbal_phi, state.last_thrust];
            let applied = if first_control.iter().all(|v| v.is_finite()) {
                self.tvc.update(first_control, previous, &state.vehicle_state, &self.tvc_parameters, now)
            } else {
                previous
            };
            let applied = self.limit(applied, phase);
            state.last_gimbal_theta = applied[0];
            state.last_gimbal_phi = applied[1];
            state.last_thrust = applied[2];
        } else if in_flight(phase) {
            // Held command between controller updates: still inside the limits.
            let held = self.limit([state.last_gimbal_theta, state.last_gimbal_phi, state.last_thrust], phase);
            state.last_gimbal_theta = held[0];
            state.last_gimbal_phi = held[1];
            state.last_thrust = held[2];
        }

        // Roll control by RCS only in flight. On the pad (Standby, Armed) and after landing the
        // thrusters stay closed; ground checkout uses Jog, which the FSM applies separately.
        let rcs_command = if in_flight(phase) {
            let (_, _, roll) = state.vehicle_state.attitude.euler_angles();
            let roll_rate = state.vehicle_state.angular_velocity.z;
            // Hold the heading the vehicle had at launch, the short way round.
            let error = Estimation::wrap_angle(roll - state.launch_heading_rad);
            self.rcs_controller.update(error, roll_rate, now)
        } else {
            0.0
        };
        state.last_rcs_command = rcs_command;

        [
            state.last_gimbal_theta,
            state.last_gimbal_phi,
            state.last_thrust,
            rcs_command,
        ]
    }
}

fn in_flight(phase: FlightPhase) -> bool {
    matches!(phase, FlightPhase::Ascent | FlightPhase::Hover | FlightPhase::Descent)
}

#[cfg(test)]
mod constraint_tests {
 use super::*;
 #[test]
 fn bounded_request_is_slew_limited_without_overshoot() {
  let mut a=ActuatorController::new(); let mut s=ControlLoopState::default();
  s.flight_phase=FlightPhase::Ascent;
  s.last_gimbal_theta=0.0; s.last_gimbal_phi=0.0;
  let limit=15_f64.to_radians();
  let first=a.update(&mut s,Some([limit,-limit,800.0]),1.0);
  assert!((first[0]-2_f64.to_radians()).abs()<1e-12);
  assert!((first[1]+2_f64.to_radians()).abs()<1e-12);
  for k in 0..20 { let o=a.update(&mut s,Some([limit,-limit,800.0]),1.0+k as f64*0.02); assert!(o[0]<=limit && o[1]>=-limit); }
 }
}

#[cfg(test)]
mod limit_tests {
    use super::*;
    use crate::vehicle::TvcModel;
    use crate::state::VehicleState;

    /// A TVC model that passes requests straight through, as a custom vehicle module might.
    struct Passthrough;
    impl TvcModel for Passthrough {
        fn reset(&mut self, _now: f64) {}
        fn update(&mut self, requested: [f64; 3], _: [f64; 3], _: &VehicleState, _: &TvcParameters, _: f64) -> [f64; 3] {
            requested
        }
    }

    fn flying(phase: FlightPhase) -> ControlLoopState {
        let mut s = ControlLoopState::default();
        s.flight_phase = phase;
        s
    }

    #[test]
    fn gimbal_and_thrust_are_clamped_after_the_tvc_model() {
        let source = vehicle::full_scale();
        let mut a = ActuatorController::new();
        let tvc = VehicleParameters::default().tvc;
        a.set_tvc(Box::new(Passthrough), tvc);
        let limit = source.tvc.max_gimbal_rad();
        let mut s = flying(FlightPhase::Hover);
        let out = a.update(&mut s, Some([1.0, -1.0, 5000.0]), 1.0);
        assert!((out[0] - limit).abs() < 1e-12 && (out[1] + limit).abs() < 1e-12, "{out:?}");
        assert_eq!(out[2], source.propulsion.max_thrust_n);
        let out = a.update(&mut s, Some([0.0, 0.0, 10.0]), 1.02);
        assert_eq!(out[2], source.propulsion.min_thrust_n);
        assert_eq!(s.last_thrust, source.propulsion.min_thrust_n, "state holds the clamped value");
    }

    #[test]
    fn slew_limited_thrust_is_also_clamped() {
        let source = vehicle::full_scale();
        let mut a = ActuatorController::new();
        let mut s = flying(FlightPhase::Descent);
        // A held value below the range (e.g. after a hand-off) is brought inside it.
        s.last_thrust = 50.0;
        let out = a.update(&mut s, Some([0.0, 0.0, 60.0]), 1.0);
        assert_eq!(out[2], source.propulsion.min_thrust_n);
        let out = a.update(&mut s, None, 1.01);
        assert_eq!(out[2], source.propulsion.min_thrust_n);
    }

    #[test]
    fn no_thrust_and_no_rcs_on_the_pad() {
        for phase in [FlightPhase::Standby, FlightPhase::Armed, FlightPhase::Landed] {
            let mut a = ActuatorController::new();
            let mut s = flying(phase);
            // A large roll error that would fire the RCS in flight.
            s.vehicle_state.attitude = nalgebra::UnitQuaternion::from_euler_angles(0.0, 0.0, 0.5);
            s.vehicle_state.angular_velocity = nalgebra::Vector3::new(0.0, 0.0, 1.0);
            let out = a.update(&mut s, Some([0.1, 0.1, 800.0]), 1.0);
            assert_eq!(out[2], 0.0, "{phase:?}");
            assert_eq!(out[3], 0.0, "{phase:?}");
            assert_eq!(s.last_rcs_command, 0.0);
        }
        let mut a = ActuatorController::new();
        let mut s = flying(FlightPhase::Hover);
        s.vehicle_state.attitude = nalgebra::UnitQuaternion::from_euler_angles(0.0, 0.0, 0.5);
        s.vehicle_state.angular_velocity = nalgebra::Vector3::new(0.0, 0.0, 1.0);
        assert_ne!(a.update(&mut s, None, 1.0)[3], 0.0, "the same roll error fires the RCS in flight");
    }
}
