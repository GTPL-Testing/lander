use super::*;
use crate::link::{CommandParser, TelemetryFormat, encode_telemetry, encode_uplink};
use monoprop_common::{FlightError, ImuData, LegacyDroneTelemetry, TerminationReason};

fn us(seconds: f32) -> u64 {
    (seconds as f64 * 1.0e6).round() as u64
}

fn sensor(t_us: u64) -> SensorData {
    SensorData {
        timestamp_us: t_us,
        imu_data: Some(ImuData {
            accel_mps2: [0.0, 0.0, 9.80665],
            ..ImuData::default()
        }),
        lidar_range_m: CONFIG.lidar_enabled.then_some(0.3),
        ..SensorData::default()
    }
}

fn pad(runtime: &mut Runtime) {
    for tick in 1..=CONFIG.align_window_samples as u64 {
        let mut data = sensor(tick * 10_000);
        // These protocol/state-machine tests supply an already-local GPS fix.
        data.gps_data = Some([0.0; 3]);
        data.gps_velocity_mps = Some([0.0; 3]);
        let step = runtime.step(data);
        assert_eq!(step.actuator_command.thrust_norm, 0.0);
    }
    assert!(runtime.core().navigator().is_aligned());
}

#[test]
fn geodetic_gps_origin_velocity_and_telemetry_work_together() {
    let mut runtime = Runtime::new();
    // GPS origin is established on the pad; launch readiness depends on alignment/IMU.
    for tick in 1..=CONFIG.align_window_samples as u64 {
        runtime.step_with_gps(&mut sensor(tick * 10_000), None);
    }
    runtime.apply_text_command(TextCommand::Ready, us(2.001));
    runtime.apply_text_command(TextCommand::Arm, us(2.002));
    assert!(runtime.core().navigator().is_aligned());
    let mut fix = monoprop_flight_core::gps::GpsFix {
        received_us: 2_005_000,
        time_of_week_ms: 577_217_400,
        latitude_deg: 33.8388043,
        longitude_deg: -84.7396833,
        ellipsoid_height_m: 263.383,
        velocity_ned_mps: [0.009, 0.012, -0.008],
        horizontal_accuracy_m: 0.561,
        vertical_accuracy_m: 0.575,
        speed_accuracy_mps: 0.124,
    };
    // The complete hardware path now waits for the configured stable GPS window.
    let end_tick = 201 + CONFIG.gps_origin_window_us / 10_000;
    for tick in 201..end_tick {
        let mut data = sensor(tick * 10_000);
        let fix = (tick % 20 == 1).then_some(monoprop_flight_core::gps::GpsFix {
            received_us: tick * 10_000 - 5_000,
            time_of_week_ms: 577_217_400 + ((tick - 201) * 10) as u32,
            ..fix
        });
        runtime.step_with_gps(&mut data, fix);
        assert!(!runtime.core().navigator().status().gps_origin_set);
    }
    let final_time = end_tick * 10_000;
    fix.received_us = final_time - 5_000;
    fix.time_of_week_ms += ((end_tick - 201) * 10) as u32;
    let mut data = sensor(final_time);
    let step = runtime.step_with_gps(&mut data, Some(fix));
    assert!(data.gps_data.unwrap().iter().all(|x| x.abs() < 0.05));
    let velocity = data.gps_velocity_mps.unwrap();
    assert!((velocity[0] - 0.009).abs() < 1e-6);
    assert!((velocity[1] + 0.012).abs() < 1e-6);
    assert!((velocity[2] - 0.008).abs() < 1e-6);
    let status = runtime.core().navigator().status();
    assert!(status.gps_origin_set);
    assert_eq!(status.gps_position_updates, 1);
    assert_eq!(status.gps_velocity_updates, 1);
    assert!(runtime.core().navigator().esekf().unwrap().x.v.y < 0.0);
    assert!(step.state.position_m[2].abs() < 0.01); // no absolute 263 m altitude jump
    let frame = runtime.telemetry(1, data, step.actuator_command).unwrap();
    let mut bytes = [0; crate::config::TELEMETRY_BUFFER_BYTES];
    let len = encode_telemetry(&frame, TelemetryFormat::Modern, &mut bytes).unwrap();
    let decoded: monoprop_common::TelemetryFrame =
        monoprop_common::wire::decode_frame(&mut bytes[..len]).unwrap();
    assert_eq!(decoded.sensor_data.gps_data, data.gps_data);
    assert!(
        runtime
            .core_mut()
            .launch(final_time + 1000)
            .is_ok()
    );
    let mut duplicate_data = sensor(final_time + 10_000);
    runtime.step_with_gps(
        &mut duplicate_data,
        Some(monoprop_flight_core::gps::GpsFix {
            received_us: final_time + 5_000,
            ..fix
        }),
    );
    assert!(duplicate_data.gps_data.is_none());
    assert_eq!(runtime.core().navigator().status().gps_position_updates, 1);
    assert_eq!(
        runtime.core().navigator().status().last_gps_fused_us,
        Some(fix.received_us)
    );
}

fn send_control(runtime: &mut Runtime, phase: FlightPhase, now_us: u64) {
    let mut buffer = [0u8; 256];
    let len = encode_uplink(
        &ControlCommand {
            sequence: 1,
            target_phase: phase,
            actuator_command: ActuatorCommand {
                thrust_norm: 0.4,
                gimbal_rad: [0.1, -0.1],
                ..ActuatorCommand::default()
            },
        },
        &mut buffer,
    )
    .unwrap();
    let mut parser = CommandParser::<256>::new();
    let mut received = false;
    for &byte in buffer[..len].iter() {
        if let Some(command) = parser.ingest(byte) {
            runtime.handle_link_command(command, now_us);
            received = true;
        }
    }
    assert!(received);
}

#[test]
fn ready_checkout_packets_move_only_tvc_and_expire_without_refresh() {
    for legacy in [false, true] {
        let mut runtime = Runtime::new();
        send_control(&mut runtime, FlightPhase::Standby, us(0.01));
        assert_eq!(
            runtime.step(sensor(20_000)).actuator_command,
            ActuatorCommand::default()
        );
        runtime.apply_text_command(TextCommand::Ready, us(0.03));
        if legacy {
            let command = LegacyGroundCommand {
                thrust_seq: [1.0; MPC_HORIZON_STEPS],
                gimbal_theta_seq: [0.1; MPC_HORIZON_STEPS],
                gimbal_phi_seq: [-0.1; MPC_HORIZON_STEPS],
                ..LegacyGroundCommand::default()
            };
            let mut buffer = [0; 256];
            let len = encode_uplink(&command, &mut buffer).unwrap();
            let bytes = &buffer[..len];
            let mut parser = CommandParser::<256>::new();
            let mut received = false;
            for &byte in bytes.iter() {
                if let Some(command) = parser.ingest(byte) {
                    runtime.handle_link_command(command, us(0.09));
                    received = true;
                }
            }
            assert!(received);
        } else {
            send_control(&mut runtime, FlightPhase::Ready, us(0.09));
        }
        let ready = runtime.step(sensor(100_000));
        assert_eq!(ready.phase, FlightPhase::Ready);
        assert_eq!(ready.actuator_command.thrust_norm, 0.0);
        assert_eq!(ready.actuator_command.body_rate_cmd_rps, [0.0; 3]);
        assert_eq!(ready.actuator_command.gimbal_rad, [0.1, -0.1]);
        // Text traffic must not refresh the age of an old TVC setpoint.
        runtime.apply_text_command(TextCommand::Ready, us(0.59));
        assert_eq!(
            runtime.step(sensor(610_000)).actuator_command,
            ActuatorCommand::default()
        );
        runtime.apply_text_command(TextCommand::Arm, us(0.62));
        assert_eq!(
            runtime.step(sensor(630_000)).actuator_command,
            ActuatorCommand::default()
        );
    }
}

#[test]
fn binary_and_text_launches_share_alignment_and_arming_gate() {
    let mut runtime = Runtime::new();
    send_control(&mut runtime, FlightPhase::Hover, us(0.01));
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Standby);
    runtime.apply_text_command(TextCommand::Ready, us(0.02));
    runtime.apply_text_command(TextCommand::Arm, us(0.03));
    send_control(&mut runtime, FlightPhase::Ascent, us(0.04));
    runtime.apply_text_command(TextCommand::Launch, us(0.04));
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Armed);
    assert_eq!(
        runtime.core_mut().launch(us(0.04)),
        Err(FlightError::NavigationNotReady)
    );
    pad(&mut runtime);
    send_control(&mut runtime, FlightPhase::Ascent, us(2.001));
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Ascent);
    assert!(runtime.step(sensor(2_010_000)).actuator_command.thrust_norm > 0.0);

    let mut text_runtime = Runtime::new();
    pad(&mut text_runtime);
    text_runtime.apply_text_command(TextCommand::Ready, us(2.001));
    text_runtime.apply_text_command(TextCommand::Arm, us(2.002));
    text_runtime.apply_text_command(TextCommand::Launch, us(2.003));
    assert_eq!(
        text_runtime.core().state().flight_phase,
        FlightPhase::Ascent
    );
}

#[test]
fn stale_imu_prevents_launch_and_terminates_active_flight() {
    let mut runtime = Runtime::new();
    pad(&mut runtime);
    runtime.apply_text_command(TextCommand::Ready, us(2.001));
    runtime.apply_text_command(TextCommand::Arm, us(2.002));
    send_control(&mut runtime, FlightPhase::Ascent, us(2.10));
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Armed);
    runtime.step(sensor(2_110_000));
    send_control(&mut runtime, FlightPhase::Ascent, us(2.111));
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
    let mut packet = [0u8; crate::config::TELEMETRY_BUFFER_BYTES];
    let len = encode_telemetry(&frame, TelemetryFormat::Legacy, &mut packet).unwrap();
    assert_eq!(packet[len - 1], 0);
    assert!(packet[..len - 1].iter().all(|b| *b != 0));
    let ground: LegacyDroneTelemetry =
        monoprop_common::wire::decode_frame(&mut packet[..len]).unwrap();
    assert_eq!(ground.timestamp_us, 2_000_000);
    assert_eq!(ground.orientation, [0.0, 0.0, 0.0, 1.0]);
    assert_eq!(ground.position, frame.vehicle_state.position_m);
    assert!(ground.position[2].abs() < 0.01); // home-relative, not raw 0.3 m
    assert_eq!(ground.velocity, frame.vehicle_state.velocity_mps);
    assert_eq!(ground.angular_vel, frame.vehicle_state.angular_velocity_rps);
}

#[test]
fn aligned_navigation_can_launch_without_gps_and_accept_descent_throttle() {
    let mut runtime = Runtime::new();
    for tick in 1..=CONFIG.align_window_samples as u64 {
        runtime.step_with_gps(&mut sensor(tick * 10_000), None);
    }
    let us = CONFIG.align_window_samples as u64 * 10_000;
    let now = us;
    assert!(!runtime.core().navigator().status().gps_origin_set);
    runtime.apply_text_command(TextCommand::MissionTetheredHover, now);
    runtime.apply_text_command(TextCommand::Ready, now);
    runtime.apply_text_command(TextCommand::Arm, now);
    runtime.apply_text_command(TextCommand::Launch, now);
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Hover);
    runtime.apply_text_command(TextCommand::Land, now);
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Descent);
    runtime.apply_command(
        ControlCommand {
            sequence: 10,
            target_phase: FlightPhase::Descent,
            actuator_command: ActuatorCommand {
                thrust_norm: 0.4,
                gimbal_rad: [0.01, -0.01],
                ..ActuatorCommand::default()
            },
        },
        now,
    );
    let out = runtime.step_with_gps(&mut sensor(us + 20_000), None);
    assert_eq!(out.phase, FlightPhase::Descent);
    assert!(out.actuator_command.thrust_norm > 0.0);
    assert!(!out.terminated);
}

#[test]
fn gps_fix_between_telemetry_ticks_is_sent_once_and_never_replayed_into_navigation() {
    use monoprop_flight_core::{
        gps::LocalGps,
        nav_inputs::{GpsSample, GpsVelocitySample},
    };
    let mut runtime = Runtime::new();
    pad(&mut runtime);
    let start = CONFIG.align_window_samples as u64 * 10_000;
    let gps = LocalGps {
        position: GpsSample {
            t_us: start,
            position: [1., 2., 3.],
            sigma: [0.5; 3],
        },
        velocity: GpsVelocitySample {
            t_us: start,
            velocity: [0.1, 0.2, 0.3],
            sigma: 0.1,
        },
    };
    runtime.pending_gps = Some(gps);
    let mut data = sensor(start + 10_000);
    runtime.step_with_gps(&mut data, None);
    assert!(data.gps_data.is_none()); // The cached event is not injected into fusion.
    let fused = runtime.core().navigator().status().gps_position_updates;
    let frame = runtime
        .telemetry(1, data, ActuatorCommand::default())
        .unwrap();
    assert_eq!(frame.sensor_data.gps_data, Some([1., 2., 3.]));
    // A failed serialization/queue attempt must retain the event.
    assert!(
        runtime
            .telemetry(2, data, ActuatorCommand::default())
            .unwrap()
            .sensor_data
            .gps_data
            .is_some()
    );
    runtime.telemetry_queued();
    assert!(
        runtime
            .telemetry(3, data, ActuatorCommand::default())
            .unwrap()
            .sensor_data
            .gps_data
            .is_none()
    );
    assert_eq!(
        runtime.core().navigator().status().gps_position_updates,
        fused
    );
    runtime.pending_gps = Some(gps);
    data.timestamp_us = start + GPS_TELEMETRY_MAX_AGE_US + 1;
    assert!(
        runtime
            .telemetry(4, data, ActuatorCommand::default())
            .unwrap()
            .sensor_data
            .gps_data
            .is_none()
    );
    data.timestamp_us = start - 1; // Future-dated event is not fresh.
    assert!(
        runtime
            .telemetry(5, data, ActuatorCommand::default())
            .unwrap()
            .sensor_data
            .gps_data
            .is_none()
    );
    runtime.apply_text_command(TextCommand::ResetEkf, start + 20_000);
    assert!(runtime.pending_gps.is_none());
}

#[test]
fn excessive_tilt_keeps_navigation_telemetry_live_and_actuators_cut_off() {
    let mut runtime = Runtime::new();
    pad(&mut runtime);
    let mut us = CONFIG.align_window_samples as u64 * 10_000;
    let now = us;
    for command in [
        TextCommand::MissionTetheredHover,
        TextCommand::Ready,
        TextCommand::Arm,
        TextCommand::Launch,
    ] {
        runtime.apply_text_command(command, now);
    }
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Hover);
    // Real fresh gyro samples tilt the estimator through the actual flight limit.
    for _ in 0..100 {
        us += 10_000;
        let mut data = sensor(us);
        data.imu_data.as_mut().unwrap().gyro_rps = [2.0, 0.0, 0.0];
        if runtime.step_with_gps(&mut data, None).terminated {
            break;
        }
    }
    assert_eq!(
        runtime.core().state().termination_reason,
        Some(TerminationReason::ExcessiveTilt)
    );
    let previous = runtime
        .telemetry(1, sensor(us), ActuatorCommand::default())
        .unwrap();
    // Even further control packets cannot clear the latch or reactivate motors.
    runtime.apply_command(
        ControlCommand {
            target_phase: FlightPhase::Hover,
            actuator_command: ActuatorCommand {
                thrust_norm: 0.5,
                gimbal_rad: [0.1; 2],
                ..ActuatorCommand::default()
            },
            ..ControlCommand::default()
        },
        us,
    );
    let mut stamp = previous.sensor_data.timestamp_us;
    for sequence in 2..=6 {
        us += 10_000;
        let mut data = sensor(us);
        data.imu_data.as_mut().unwrap().gyro_rps = [0.4, 0.0, 0.0];
        let out = runtime.step_with_gps(&mut data, None);
        assert!(out.terminated);
        assert_eq!(
            out.termination_reason,
            Some(TerminationReason::ExcessiveTilt)
        );
        assert_eq!(out.actuator_command, ActuatorCommand::default());
        let frame = runtime
            .telemetry(sequence, data, out.actuator_command)
            .unwrap();
        assert!(frame.sensor_data.timestamp_us > stamp);
        assert_ne!(
            frame.vehicle_state.attitude_quat,
            previous.vehicle_state.attitude_quat
        );
        assert_eq!(frame.actuator_command, ActuatorCommand::default());
        stamp = frame.sensor_data.timestamp_us;
    }
    // Missing samples must still not acquire fabricated fresh state timestamps.
    let mut absent = sensor(us + 10_000);
    absent.imu_data = None;
    let out = runtime.step_with_gps(&mut absent, None);
    assert!(out.terminated);
    assert_eq!(
        runtime
            .telemetry(7, absent, out.actuator_command)
            .unwrap()
            .sensor_data
            .timestamp_us,
        stamp
    );
}
