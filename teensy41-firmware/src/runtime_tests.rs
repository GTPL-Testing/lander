use super::*;
use crate::link::{CommandParser, TelemetryFormat, encode_telemetry};
use monoprop_common::{FlightError, ImuData, LegacyDroneTelemetry, TerminationReason};

fn sensor(t_us: u64) -> SensorData {
    SensorData {
        timestamp_us: t_us,
        imu_data: Some(ImuData {
            accel_mps2: [0.0, 0.0, 9.80665],
            ..ImuData::default()
        }),
        lidar_range_m: Some(0.3),
        ..SensorData::default()
    }
}

fn pad(runtime: &mut Runtime) {
    for tick in 1..=CONFIG.align_window_samples as u64 {
        let step = runtime.step(sensor(tick * 10_000));
        assert_eq!(step.actuator_command.thrust_norm, 0.0);
    }
    assert!(runtime.core().navigator().is_aligned());
}

fn send_control(runtime: &mut Runtime, phase: FlightPhase, now_s: f32) {
    let mut buffer = [0u8; 256];
    let encoded = postcard::to_slice_cobs(
        &ControlCommand {
            sequence: 1,
            target_phase: phase,
            actuator_command: ActuatorCommand {
                thrust_norm: 0.4,
                ..ActuatorCommand::default()
            },
        },
        &mut buffer,
    )
    .unwrap();
    let mut parser = CommandParser::<256>::new();
    let mut received = false;
    for &byte in encoded.iter() {
        if let Some(command) = parser.ingest(byte) {
            runtime.handle_link_command(command, now_s);
            received = true;
        }
    }
    assert!(received);
}

#[test]
fn binary_and_text_launches_share_alignment_and_arming_gate() {
    let mut runtime = Runtime::new();
    send_control(&mut runtime, FlightPhase::Hover, 0.01);
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Standby);
    runtime.apply_text_command(TextCommand::Ready, 0.02);
    runtime.apply_text_command(TextCommand::Arm, 0.03);
    send_control(&mut runtime, FlightPhase::Ascent, 0.04);
    runtime.apply_text_command(TextCommand::Launch, 0.04);
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Armed);
    assert_eq!(
        runtime.core_mut().launch(0.04),
        Err(FlightError::NavigationNotReady)
    );
    pad(&mut runtime);
    send_control(&mut runtime, FlightPhase::Ascent, 2.001);
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Ascent);
    assert!(runtime.step(sensor(2_010_000)).actuator_command.thrust_norm > 0.0);

    let mut text_runtime = Runtime::new();
    pad(&mut text_runtime);
    text_runtime.apply_text_command(TextCommand::Ready, 2.001);
    text_runtime.apply_text_command(TextCommand::Arm, 2.002);
    text_runtime.apply_text_command(TextCommand::Launch, 2.003);
    assert_eq!(
        text_runtime.core().state().flight_phase,
        FlightPhase::Ascent
    );
}

#[test]
fn stale_imu_prevents_launch_and_terminates_active_flight() {
    let mut runtime = Runtime::new();
    pad(&mut runtime);
    runtime.apply_text_command(TextCommand::Ready, 2.001);
    runtime.apply_text_command(TextCommand::Arm, 2.002);
    send_control(&mut runtime, FlightPhase::Ascent, 2.10);
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Armed);
    runtime.step(sensor(2_110_000));
    send_control(&mut runtime, FlightPhase::Ascent, 2.111);
    let out = runtime.step(SensorData {
        timestamp_us: 2_161_000,
        ..SensorData::default()
    });
    assert_eq!(out.termination_reason, Some(TerminationReason::MissingImu));
    assert_eq!(out.actuator_command.thrust_norm, 0.0);
}

#[test]
fn aligned_navigation_reaches_ground_in_legacy_cobs_format() {
    let mut runtime = Runtime::new();
    assert!(
        runtime
            .telemetry(0, sensor(0), ActuatorCommand::default())
            .is_none()
    );
    pad(&mut runtime);
    // Timestamp of the estimate remains the last actual IMU acquisition time.
    let frame = runtime
        .telemetry(7, sensor(2_010_000), ActuatorCommand::default())
        .unwrap();
    let mut packet = [0u8; 192];
    let len = encode_telemetry(&frame, TelemetryFormat::Legacy, &mut packet).unwrap();
    assert_eq!(packet[len - 1], 0);
    assert!(packet[..len - 1].iter().all(|b| *b != 0));
    let ground: LegacyDroneTelemetry = postcard::from_bytes_cobs(&mut packet[..len]).unwrap();
    assert_eq!(ground.timestamp_us, 2_000_000);
    assert_eq!(ground.orientation, [0.0, 0.0, 0.0, 1.0]);
    assert_eq!(ground.position, frame.vehicle_state.position_m);
    assert!(ground.position[2].abs() < 0.01); // home-relative, not raw 0.3 m
    assert_eq!(ground.velocity, frame.vehicle_state.velocity_mps);
    assert_eq!(ground.angular_vel, frame.vehicle_state.angular_velocity_rps);
}
