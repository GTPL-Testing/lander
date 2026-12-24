use ndarray::Array1;
use nalgebra::{Vector3, UnitQuaternion};
use std::collections::BTreeMap;
use std::ops::{Deref, RangeBounds};

/// IMU data in SI units and the Z-up body frame, from any IMU driver (see the `imu` crate).
pub use imu::ImuSample;
pub use sensors::{GnssFix, LidarSample, UwbFix};

#[derive(Debug, Clone, serde::Serialize)]
pub struct SensorData {
    pub timestamp: f64,
    pub imu_data: Option<ImuSample>,
    pub gps_data: Option<[f64; 3]>,
    /// When `gps_data` was measured, on the same monotonic clock as timestamp. A source that holds
    /// its last fix between updates must set it, so the navigator fuses each fix once; None means
    /// "new this tick" and the fix is fused every time it is passed.
    pub gps_acquired_at: Option<f64>,
    /// Successful acquisition time on the same monotonic clock as timestamp.
    pub uwb_acquired_at: Option<f64>,
    pub uwb_data: Option<[f64; 3]>,
    /// A held reading may be passed again: its own time tells the navigator that it is not new.
    pub lidar: Option<LidarSample>,
    pub chamber_pressure: Option<f64>,
    pub tank_pressure: Option<f64>,
}

impl SensorData {
    pub fn set_uwb(&mut self, fix: &UwbFix) {
        self.uwb_data = Some(fix.position_m);
        self.uwb_acquired_at = Some(fix.measured_s);
    }
}

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize)]
pub enum FlightPhase {
    Standby,
    Armed,
    Ascent,
    Hover,
    Descent,
    Landed,
}

/// Who drives the actuators. `Jog` (ground checkout of gimbal / throttle / RCS from the
/// ground station) is only reachable in `Standby`; any phase transition forces `Auto`.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize)]
pub enum ControlMode {
    Auto,
    Jog,
}

/// Operator-tunable flight parameters. Defaults are the values that used to be hardcoded in the FSM.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlightLimits {
    pub hover_altitude_m: f64,
    pub hover_duration_s: f64,
    pub max_tilt_deg: f64,
    pub max_trajectory_deviation_m: f64,
}

impl Default for FlightLimits {
    fn default() -> Self {
        Self {
            hover_altitude_m: 50.0,
            hover_duration_s: 10.0,
            max_tilt_deg: 30.0,
            max_trajectory_deviation_m: 10.0,
        }
    }
}

impl FlightLimits {
    pub fn validate(&self) -> Result<(), String> {
        fn check(name: &str, value: f64, min: f64, max: f64) -> Result<(), String> {
            if value.is_finite() && value >= min && value <= max {
                Ok(())
            } else {
                Err(format!("{} {} out of range ({} to {})", name, value, min, max))
            }
        }
        check("hover altitude [m]", self.hover_altitude_m, 1.0, 200.0)?;
        check("hover duration [s]", self.hover_duration_s, 0.0, 120.0)?;
        check("max tilt [deg]", self.max_tilt_deg, 5.0, 60.0)?;
        check("max trajectory deviation [m]", self.max_trajectory_deviation_m, 1.0, 50.0)?;
        Ok(())
    }
}

/// Ground jog setpoint, already clamped. `time` is the mission time it was received at;
/// it is ignored once older than `JOG_TIMEOUT_S` (deadman).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JogSetpoint {
    pub gimbal_theta: f64,
    pub gimbal_phi: f64,
    pub thrust: f64,
    pub rcs: f64,
    pub time: f64,
}

pub const JOG_TIMEOUT_S: f64 = 0.5;
/// Height of the centre of mass above the pad with the vehicle standing on its legs [m]. Navigation
/// positions are of the CoM, so this is the descent target and the middle of the height band in which
/// touchdown is looked for (`fsm::touchdown`).
/// TODO: measure on the real vehicle (the simulator uses 1.5 m).
pub const PAD_COM_HEIGHT_M: f64 = 1.5;
/// How long the FSM tolerates having no valid IMU sample [s]. The IMU is flight
/// critical, but drivers return no sample on ticks where nothing new has arrived, so a single empty
/// tick must not end the flight. Within this window the last valid sample is held.
pub const IMU_TIMEOUT_S: f64 = 1.0;
/// In flight: how long chamber and tank pressure may both be missing before the flight is
/// terminated [s]. Drivers return nothing on ticks without a new reading.
pub const PRESSURE_TIMEOUT_S: f64 = 0.5;
/// In flight: dead-reckoning limit without a GPS or UWB fix before termination [s].
pub const POSITION_TIMEOUT_S: f64 = 15.0;
/// On the pad: arming needs a position fix and pressure readings at least this recent [s].
pub const PREFLIGHT_SENSOR_MAX_AGE_S: f64 = 1.0;
/// On the pad the CoM is `PAD_COM_HEIGHT_M` up. If GPS or UWB says otherwise by more than this [m],
/// arming is refused: the descent would aim that far above or below the real pad. In the simulator
/// 0.5 m still lands softly and 1 m does not.
pub const PAD_HEIGHT_TOLERANCE_M: f64 = 0.5;
/// The same, horizontally [m]: the flight climbs over and lands at the origin.
pub const PAD_POSITION_TOLERANCE_M: f64 = 3.0;

/// Standard gravity: the reference for specific impulse and the hover thrust. Same value everywhere
/// (`vehicle::G0`).
pub const STANDARD_GRAVITY_M_S2: f64 = vehicle::G0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PropulsionParameters {
    /// Engine specific impulse [s].
    pub specific_impulse_s: f64,
}

/// The full-scale vehicle's Isp from the `vehicle` crate.
impl Default for PropulsionParameters {
    fn default() -> Self {
        Self { specific_impulse_s: vehicle::full_scale().propulsion.isp_s.unwrap_or(f64::INFINITY) }
    }
}

impl PropulsionParameters {
    /// Propellant consumption per unit impulse [kg / (N s)].
    pub fn alpha(&self) -> f64 {
        1.0 / (self.specific_impulse_s * STANDARD_GRAVITY_M_S2)
    }

    /// Propellant consumption rate [kg/s] for a non-negative thrust magnitude [N].
    pub fn mass_flow_rate(&self, thrust_n: f64) -> f64 {
        // Keep the original division order for the compatibility profile.
        thrust_n / (self.specific_impulse_s * STANDARD_GRAVITY_M_S2)
    }
}

#[derive(Debug, Clone, serde::Serialize)]
pub struct VehicleState {
    pub position: Vector3<f64>,
    pub velocity: Vector3<f64>,
    pub attitude: UnitQuaternion<f64>,
    pub angular_velocity: Vector3<f64>,
    pub mass: f64,
    pub dry_mass: f64,
}

impl Default for VehicleState {
    fn default() -> Self {
        let vehicle = crate::vehicle::VehicleParameters::default();
        Self {
            position: Vector3::zeros(),
            velocity: Vector3::zeros(),
            attitude: UnitQuaternion::identity(),
            angular_velocity: Vector3::zeros(),
            mass: vehicle.initial_mass_kg(),
            dry_mass: vehicle.dry_mass_kg(),
        }
    }
}

/// FSM diagnostic messages.
///
/// Consumers (the flight loop, the ground link, the simulator) read and `drain(..)` the queue as
/// before. The MCAP recorder keeps its own copy of every pushed message, so a caller draining the
/// queue directly can no longer hide messages from the recording.
#[derive(Debug, Clone, Default)]
pub struct DiagnosticsQueue {
    pending: Vec<String>,
    unrecorded: Vec<String>,
}

impl DiagnosticsQueue {
    pub fn push(&mut self, msg: String) {
        self.unrecorded.push(msg.clone());
        self.pending.push(msg);
    }

    /// Remove messages for a consumer. Does not affect what the recorder still has to write.
    pub fn drain<R: RangeBounds<usize>>(&mut self, range: R) -> std::vec::Drain<'_, String> {
        self.pending.drain(range)
    }

    /// Messages pushed since the last call, for the recorder only.
    pub fn take_unrecorded(&mut self) -> Vec<String> {
        std::mem::take(&mut self.unrecorded)
    }
}

impl Deref for DiagnosticsQueue {
    type Target = [String];
    fn deref(&self) -> &[String] {
        &self.pending
    }
}

#[derive(Debug, Clone)]
pub struct ControlLoopState {
    pub sensor_fusion_state: Option<Array1<f64>>,
    pub trajectory_state: Option<crate::algorithms::Trajectory>,
    pub last_sensor_update: f64,
    pub last_navigation_update: f64,
    pub last_mpc_update: f64,
    pub last_position_update: f64,
    pub last_valid_imu_sample: Option<ImuSample>,
    pub last_valid_imu_time: f64,
    pub imu_rejecting: bool,
    /// The navigator reports it is not propagating with fresh IMU data (see Navigator::is_degraded).
    pub nav_degraded: bool,
    /// Last time both chamber and tank pressure were present, and whether that ever happened.
    pub last_pressure_time: f64,
    pub pressure_seen: bool,
    /// Whether a GPS or UWB fix has ever been received (`last_position_update` holds the time).
    pub position_seen: bool,
    /// Reasons the vehicle cannot arm right now, refreshed every step on the pad (Standby/Armed).
    pub preflight_faults: Vec<String>,
    /// The pad alignment holds (see `algorithms::alignment`): the attitude, position and gyro bias
    /// navigation started from were measured, or handed over by the caller.
    pub aligned: bool,
    /// Heading (yaw, counter-clockwise from navigation +x) at launch [rad]. The flight keeps it.
    pub launch_heading_rad: f64,
    pub start_time: f64,
    pub vehicle_state: VehicleState,
    pub flight_terminated: bool,
    pub flight_phase: FlightPhase,
    pub last_state_time: f64,
    pub trajectory_generation_time: f64,
    pub last_gimbal_theta: f64,
    pub last_gimbal_phi: f64,
    pub last_thrust: f64,
    /// Last roll command sent to the RCS valves: +1 = CW thruster, -1 = CCW, 0 = both closed.
    pub last_rcs_command: f64,
    pub mass: f64,
    pub termination_reason: Option<String>,
    pub diagnostics_queue: DiagnosticsQueue,
    pub control_mode: ControlMode,
    pub jog_setpoint: Option<JogSetpoint>,
    /// Operator valve commands from the ground station, keyed by P&ID tag ("OMV", "O-ISO", ...).
    /// They only change in Standby and hold through the flight, except RCS1 and RCS2, which belong to
    /// the roll controller from arming on.
    pub valve_overrides: BTreeMap<&'static str, bool>,
    /// The valves that have an output on this computer. None when nobody says (the simulator).
    pub connected_valves: Option<Vec<String>>,
    /// Faults of the outputs, set by the flight loop. They block arming and launch.
    pub output_faults: Vec<String>,
}

impl Default for ControlLoopState {
    fn default() -> Self {
        let vehicle_state = VehicleState::default();
        let mass = vehicle_state.mass;
        Self {
            sensor_fusion_state: None,
            trajectory_state: None,
            last_sensor_update: 0.0,
            last_navigation_update: 0.0,
            last_mpc_update: 0.0,
            last_position_update: 0.0,
            last_valid_imu_sample: None,
            last_valid_imu_time: 0.0,
            imu_rejecting: false,
            nav_degraded: true,
            last_pressure_time: 0.0,
            pressure_seen: false,
            position_seen: false,
            preflight_faults: Vec::new(),
            aligned: false,
            launch_heading_rad: 0.0,
            start_time: 0.0,
            vehicle_state,
            flight_terminated: false,
            flight_phase: FlightPhase::Standby,
            last_state_time: 0.0,
            trajectory_generation_time: 0.0,
            last_gimbal_theta: 0.0,
            last_gimbal_phi: 0.0,
            last_thrust: mass * STANDARD_GRAVITY_M_S2,
            last_rcs_command: 0.0,
            mass,
            termination_reason: None,
            diagnostics_queue: DiagnosticsQueue::default(),
            control_mode: ControlMode::Auto,
            jog_setpoint: None,
            valve_overrides: BTreeMap::new(),
            connected_valves: None,
            output_faults: Vec::new(),
        }
    }
}

#[cfg(test)]
mod gravity_tests {
    /// The estimator is `no_std` and keeps its own copy of g; it must match the one the rest of the
    /// stack (simulator, MPC, guidance, mass model) takes from the vehicle crate.
    #[test]
    fn one_value_of_gravity() {
        assert_eq!(Estimation::GRAVITY, vehicle::G0);
        assert_eq!(super::STANDARD_GRAVITY_M_S2, vehicle::G0);
    }
}

/// A position measured longer ago than this is not used, and does not count as having a position [s].
pub const MAX_POSITION_AGE_S: f64 = 0.5;
