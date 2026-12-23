//! Phase-gated flight termination, preflight interlocks and the true-tilt check.

use nalgebra::{UnitQuaternion, Vector3};
use ndarray::{Array1, Array2};

use crate::fsm::FlightStateMachine;
use crate::state::{FlightPhase, ImuSample, SensorData};

const DT: f64 = 0.002;

fn sensors(t: f64, attitude: UnitQuaternion<f64>) -> SensorData {
    let accel = attitude.inverse() * Vector3::new(0.0, 0.0, 9.81);
    SensorData {
        timestamp: t,
        imu_data: Some(ImuSample::new(t, [accel.x, accel.y, accel.z], [0.0; 3])),
        gps_data: Some([0.0, 0.0, 0.0]),
        gps_acquired_at: None,
        uwb_acquired_at: None,
        uwb_data: None,
        chamber_pressure: Some(15.0),
        tank_pressure: Some(300.0),
    }
}

fn level(t: f64) -> SensorData {
    sensors(t, UnitQuaternion::identity())
}

/// Step from `from` (exclusive) to `to` (inclusive) with sensor data from `make`.
fn run(fsm: &mut FlightStateMachine, from: f64, to: f64, make: impl Fn(f64) -> SensorData) {
    let mut k = (from / DT).round() as i64 + 1;
    while k as f64 * DT <= to + 1e-9 {
        fsm.step(&make(k as f64 * DT));
        k += 1;
    }
}

fn ready_fsm() -> FlightStateMachine {
    let mut fsm = FlightStateMachine::new();
    fsm.initialize();
    run(&mut fsm, 0.0, 0.02, level);
    assert!(fsm.preflight_faults(0.02).is_empty(), "{:?}", fsm.preflight_faults(0.02));
    fsm
}

#[test]
fn pad_faults_block_arming_but_never_terminate() {
    let mut fsm = FlightStateMachine::new();
    fsm.initialize();
    // Two seconds on the pad without pressure data and, later, without any IMU sample.
    let no_pressure = |t| SensorData { chamber_pressure: None, tank_pressure: None, ..level(t) };
    run(&mut fsm, 0.0, 1.0, no_pressure);
    run(&mut fsm, 1.0, 2.5, |t| SensorData { imu_data: None, ..no_pressure(t) });
    let state = fsm.get_state();
    assert!(!state.flight_terminated, "terminated on the pad: {:?}", state.termination_reason);
    assert_eq!(state.flight_phase, FlightPhase::Standby);
    assert!(!state.preflight_faults.is_empty());

    let refused = fsm.arm(2.5).unwrap_err();
    assert!(refused.contains("pressure"), "{refused}");
    assert!(refused.contains("IMU"), "{refused}");
    assert_eq!(fsm.get_state().flight_phase, FlightPhase::Standby);

    // Once the data is back, arming works.
    run(&mut fsm, 2.5, 2.6, level);
    assert!(fsm.arm(2.6).is_ok(), "{:?}", fsm.preflight_faults(2.6));
}

#[test]
fn armed_vehicle_disarms_on_a_pad_fault() {
    let mut fsm = ready_fsm();
    fsm.arm(0.02).unwrap();
    // Pressure transducers drop out while Armed.
    run(&mut fsm, 0.02, 1.2, |t| SensorData { chamber_pressure: None, tank_pressure: None, ..level(t) });
    let state = fsm.get_state();
    assert_eq!(state.flight_phase, FlightPhase::Standby);
    assert!(!state.flight_terminated);
    assert!(state.diagnostics_queue.iter().any(|m| m.starts_with("Disarmed:")));
    assert!(fsm.launch(1.2).is_err());
}

#[test]
fn launch_rechecks_preflight() {
    let mut fsm = ready_fsm();
    fsm.arm(0.02).unwrap();
    // Two seconds later with no data at all in between: launch must be refused.
    assert!(fsm.launch(2.02).is_err());
    assert_eq!(fsm.get_state().flight_phase, FlightPhase::Armed);
}

#[test]
fn missing_pressure_terminates_only_in_flight() {
    let mut fsm = ready_fsm();
    fsm.set_flight_phase(FlightPhase::Hover, 0.02);
    run(&mut fsm, 0.02, 0.7, |t| SensorData { chamber_pressure: None, tank_pressure: None, ..level(t) });
    let state = fsm.get_state();
    assert!(state.flight_terminated);
    let reason = state.termination_reason.as_deref().unwrap();
    assert!(reason.contains("Pressure"), "{reason}");
}

fn pitched(angle_deg: f64) -> UnitQuaternion<f64> {
    UnitQuaternion::from_axis_angle(&Vector3::y_axis(), angle_deg.to_radians())
}

fn inject_attitude(fsm: &mut FlightStateMachine, q: UnitQuaternion<f64>) {
    let q = q.quaternion();
    let mut nominal = Array1::zeros(16);
    nominal[6] = q.w;
    nominal[7] = q.i;
    nominal[8] = q.j;
    nominal[9] = q.k;
    fsm.autopilot_mut().navigator_mut().inject_state(nominal, Array2::eye(15) * 1e-6, Array2::eye(15) * 1e-9);
}

#[test]
fn pure_pitch_beyond_the_limit_terminates_in_flight() {
    let mut fsm = ready_fsm();
    let attitude = pitched(40.0);
    fsm.set_flight_phase(FlightPhase::Hover, 0.02);
    inject_attitude(&mut fsm, attitude);
    run(&mut fsm, 0.02, 0.03, |t| sensors(t, attitude));
    let state = fsm.get_state();
    assert!(state.flight_terminated, "a 40 deg pitch must trip the 30 deg tilt limit");
    let reason = state.termination_reason.as_deref().unwrap();
    assert!(reason.contains("Tilt"), "{reason}");
}

#[test]
fn pure_pitch_on_the_pad_blocks_arming_without_terminating() {
    let mut fsm = ready_fsm();
    let attitude = pitched(40.0);
    inject_attitude(&mut fsm, attitude);
    run(&mut fsm, 0.02, 0.04, |t| sensors(t, attitude));
    assert!(!fsm.get_state().flight_terminated);
    let refused = fsm.arm(0.04).unwrap_err();
    assert!(refused.contains("tilt"), "{refused}");
}

#[test]
fn small_pitch_does_not_terminate() {
    let mut fsm = ready_fsm();
    let attitude = pitched(10.0);
    fsm.set_flight_phase(FlightPhase::Hover, 0.02);
    inject_attitude(&mut fsm, attitude);
    run(&mut fsm, 0.02, 0.03, |t| sensors(t, attitude));
    assert!(!fsm.get_state().flight_terminated, "{:?}", fsm.get_state().termination_reason);
}

#[test]
fn the_engine_is_cut_by_contact_and_not_by_height() {
    let mut fsm = ready_fsm();
    let mut start = Array1::zeros(16);
    (start[2], start[6]) = (crate::state::PAD_COM_HEIGHT_M + 0.05, 1.0);
    fsm.autopilot_mut().navigator_mut().inject_state(start, Array2::eye(15) * 1e-6, Array2::eye(15) * 1e-9);
    fsm.set_flight_phase(FlightPhase::Descent, 0.02);
    // Still flying: the accelerometer reads what the engine gives, a little under the weight. Slow and
    // 5 cm above the pad, where the engine used to be cut.
    let mut t = 0.02;
    while t < 0.6 {
        t += DT;
        let thrust = fsm.get_state().last_thrust / fsm.get_state().mass;
        fsm.step(&SensorData { gps_data: None, imu_data: Some(ImuSample::new(t, [0.0, 0.0, thrust], [0.0; 3])), ..level(t) });
        assert!(!fsm.get_state().flight_terminated, "{:?}", fsm.get_state().termination_reason);
        assert_eq!(fsm.get_state().flight_phase, FlightPhase::Descent, "t = {t}");
    }
    // On the pad: 1 g whatever the engine does, and the engine is told to give less than the weight.
    while t < 3.0 && fsm.get_state().flight_phase == FlightPhase::Descent {
        t += DT;
        fsm.get_state_mut().last_thrust = 450.0;
        fsm.step(&SensorData { gps_data: None, ..level(t) });
    }
    assert_eq!(fsm.get_state().flight_phase, FlightPhase::Landed);
    let out = fsm.step(&SensorData { gps_data: None, ..level(t + DT) }).unwrap();
    assert_eq!(out[2], 0.0);
}
