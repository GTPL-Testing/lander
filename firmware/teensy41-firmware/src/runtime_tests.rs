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
    // No lidar: the Standard mission is refused, so this uses tethered hover.
    runtime.apply_text_command(TextCommand::MissionTetheredHover, 0);
    // GPS origin is established on the pad; launch also needs a fresh fused fix.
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

/// Test sequence numbers just follow the clock, so they always increase.
fn sequence_at(now_us: u64) -> u32 {
    (now_us / 1_000) as u32 + 1
}

fn send_control(runtime: &mut Runtime, phase: FlightPhase, now_us: u64) {
    let mut buffer = [0u8; 256];
    let len = encode_uplink(
        &ControlCommand {
            sequence: sequence_at(now_us),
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
                seq_id: sequence_at(us(0.09)),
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
        // The TVC slews to the setpoint at the configured rate.
        let mut ready = runtime.step(sensor(100_000));
        for tick in 1..=10 {
            ready = runtime.step(sensor(100_000 + tick * 20_000));
        }
        assert_eq!(ready.phase, FlightPhase::Ready);
        assert_eq!(ready.actuator_command.thrust_norm, 0.0);
        assert_eq!(ready.actuator_command.body_rate_cmd_rps, [0.0; 3]);
        assert_eq!(ready.actuator_command.gimbal_rad, [0.1, -0.1]);
        // Text traffic must not refresh the age of an old TVC setpoint.
        runtime.apply_text_command(TextCommand::Ready, us(0.59));
        let expired = runtime.step(sensor(610_000)).actuator_command;
        assert_eq!(expired.thrust_norm, 0.0);
        assert!(expired.gimbal_rad[0] < 0.1, "slewing back to center");
        runtime.apply_text_command(TextCommand::Arm, us(0.62));
        assert_eq!(
            runtime.step(sensor(630_000)).actuator_command,
            ActuatorCommand::default()
        );
    }
}

#[test]
fn binary_control_frames_never_change_phase_only_text_launches() {
    let mut runtime = Runtime::new();
    send_control(&mut runtime, FlightPhase::Hover, us(0.01));
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Standby);
    assert_eq!(runtime.command_stats().phase_mismatch, 1);
    runtime.apply_text_command(TextCommand::MissionTetheredHover, us(0.015));
    runtime.apply_text_command(TextCommand::Ready, us(0.02));
    runtime.apply_text_command(TextCommand::Arm, us(0.03));
    runtime.apply_text_command(TextCommand::Launch, us(0.04));
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Armed);
    assert_eq!(
        runtime.core_mut().launch(us(0.04)),
        Err(FlightError::NavigationNotReady)
    );
    pad(&mut runtime);
    // A control frame naming a flight phase is dropped, not obeyed.
    send_control(&mut runtime, FlightPhase::Hover, us(2.001));
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Armed);
    runtime.apply_text_command(TextCommand::Launch, us(2.003));
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Hover);
    send_control(&mut runtime, FlightPhase::Hover, us(2.005));
    assert!(runtime.step(sensor(2_010_000)).actuator_command.thrust_norm > 0.0);
}

#[test]
fn standard_mission_needs_a_height_source() {
    let mut runtime = Runtime::new();
    pad(&mut runtime);
    runtime.apply_text_command(TextCommand::Ready, us(2.001));
    runtime.apply_text_command(TextCommand::Arm, us(2.002));
    let expected = if CONFIG.lidar_enabled {
        Ok(())
    } else {
        Err(FlightError::NoHeightSource)
    };
    assert_eq!(runtime.core_mut().launch(us(2.003)), expected);
}

#[test]
fn stale_imu_prevents_launch_and_terminates_active_flight() {
    let mut runtime = launched(None);
    let t = runtime.core().state().last_state_time_us;
    send_control(&mut runtime, FlightPhase::Hover, t + 1_000);
    runtime.step(sensor(t + 10_000));
    send_control(&mut runtime, FlightPhase::Hover, t + 11_000);
    let out = runtime.step(SensorData {
        timestamp_us: t + 61_000,
        ..SensorData::default()
    });
    assert_eq!(out.termination_reason, Some(TerminationReason::MissingImu));
    assert_eq!(out.actuator_command.thrust_norm, 0.0);
}

/// Aligned on the pad with GPS, tethered hover mission, launched at the end of
/// the pad window. Returns with the vehicle in Hover.
fn launched(grace_us: Option<u64>) -> Runtime {
    let mut runtime = Runtime::new();
    if let Some(grace) = grace_us {
        runtime.core_mut().set_launch_link_grace_us(grace);
    }
    pad(&mut runtime);
    let t = CONFIG.align_window_samples as u64 * 10_000;
    for command in [
        TextCommand::MissionTetheredHover,
        TextCommand::Ready,
        TextCommand::Arm,
        TextCommand::Launch,
    ] {
        runtime.apply_text_command(command, t);
    }
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Hover);
    runtime
}

fn control(sequence: u32, phase: FlightPhase, thrust_norm: f32) -> ControlCommand {
    ControlCommand {
        sequence,
        target_phase: phase,
        actuator_command: ActuatorCommand {
            thrust_norm,
            gimbal_rad: [0.05, 0.0],
            ..ActuatorCommand::default()
        },
    }
}

#[test]
fn replayed_or_reordered_sequences_are_dropped() {
    let mut runtime = launched(None);
    let t = runtime.core().state().last_state_time_us;
    assert_eq!(runtime.apply_command(control(10, FlightPhase::Hover, 0.5), t), Ok(()));
    assert_eq!(
        runtime.apply_command(control(10, FlightPhase::Hover, 0.9), t + 10_000),
        Err(CommandRejection::StaleSequence)
    );
    assert_eq!(
        runtime.apply_command(control(9, FlightPhase::Hover, 0.9), t + 20_000),
        Err(CommandRejection::StaleSequence)
    );
    // Legacy MPC frames share the counter.
    let legacy = LegacyGroundCommand {
        seq_id: 10,
        thrust_seq: [0.9; MPC_HORIZON_STEPS],
        ..LegacyGroundCommand::default()
    };
    assert_eq!(
        runtime.apply_legacy_command(legacy, t + 30_000),
        Err(CommandRejection::StaleSequence)
    );
    // Even after a long silence, in flight a sequence restart is refused.
    assert_eq!(
        runtime.apply_command(control(1, FlightPhase::Hover, 0.9), t + 5_000_000),
        Err(CommandRejection::StaleSequence)
    );
    assert_eq!(runtime.apply_command(control(11, FlightPhase::Hover, 0.5), t + 40_000), Ok(()));
    assert_eq!(runtime.command_stats().stale_sequence, 4);
}

#[test]
fn restarted_ground_station_is_accepted_on_the_ground_after_silence() {
    let mut runtime = Runtime::new();
    assert_eq!(runtime.apply_command(control(500, FlightPhase::Standby, 0.0), 0), Ok(()));
    assert_eq!(
        runtime.apply_command(control(1, FlightPhase::Standby, 0.0), SEQUENCE_RESET_US / 2),
        Err(CommandRejection::StaleSequence)
    );
    assert_eq!(
        runtime.apply_command(control(1, FlightPhase::Standby, 0.0), SEQUENCE_RESET_US + 1),
        Ok(())
    );
}

#[test]
fn only_valid_binary_frames_refresh_link_freshness() {
    let mut runtime = launched(Some(0));
    let t = runtime.core().state().last_state_time_us;
    runtime
        .apply_command(control(1, FlightPhase::Hover, 0.5), t + 1_000)
        .unwrap();
    assert!(runtime.step(sensor(t + 10_000)).state.position_m[0].is_finite());
    assert!(runtime.core().state().link_ok);
    // Text, invalid and stale frames keep arriving; none of them count.
    let mut now = t + 10_000;
    for k in 0..40u32 {
        now += 10_000;
        runtime.apply_text_command(TextCommand::MissionTetheredHover, now);
        let _ = runtime.apply_command(control(1, FlightPhase::Hover, 0.5), now);
        let _ = runtime.apply_command(control(100 + k, FlightPhase::Hover, f32::NAN), now);
        runtime.step(sensor(now));
    }
    assert!(!runtime.core().state().link_ok);
    assert!(runtime.core().link_loss().is_some());
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Descent);
}

#[test]
fn thrust_must_be_normalized() {
    let mut runtime = launched(None);
    let t = runtime.core().state().last_state_time_us;
    // Newtons (what ground-control used to send) and negative values are refused.
    for (k, thrust) in [9.81_f32, 1.01, -0.1, f32::INFINITY].into_iter().enumerate() {
        assert_eq!(
            runtime.apply_command(control(k as u32 + 1, FlightPhase::Hover, thrust), t),
            Err(CommandRejection::Invalid)
        );
    }
    let mut legacy = LegacyGroundCommand {
        seq_id: 50,
        thrust_seq: [0.5; MPC_HORIZON_STEPS],
        ..LegacyGroundCommand::default()
    };
    legacy.thrust_seq[3] = 14.7;
    assert_eq!(
        runtime.apply_legacy_command(legacy, t),
        Err(CommandRejection::Invalid)
    );
    assert_eq!(runtime.command_stats().invalid, 5);
    for thrust in [0.0, 1.0] {
        assert!(control(1, FlightPhase::Hover, thrust).is_valid());
    }
}

#[test]
fn link_loss_centers_tvc_ramps_throttle_then_terminates() {
    let mut runtime = launched(Some(0));
    let t0 = runtime.core().state().last_state_time_us;
    let mut now = t0;
    // Fly at 0.6 throttle long enough for the slew limit to settle.
    for k in 1..=50u32 {
        now += 10_000;
        runtime
            .apply_command(control(k, FlightPhase::Hover, 0.6), now)
            .unwrap();
        runtime.step(sensor(now));
    }
    let flying = runtime.core().state().last_command;
    assert!((flying.thrust_norm - 0.6).abs() < 1e-4);
    assert!(flying.gimbal_rad[0] > 0.04);
    // Ground goes silent.
    let silent_from = now;
    let mut fallback = None;
    let mut throttle_min = 1.0_f32;
    let limits = runtime.core().flight_limits();
    while now < silent_from + 10_000_000 {
        now += 10_000;
        let out = runtime.step(sensor(now));
        if let Some(loss) = runtime.core().link_loss() {
            fallback.get_or_insert(loss);
        }
        if out.terminated {
            assert_eq!(out.termination_reason, Some(TerminationReason::LinkTimeout));
            assert_eq!(out.actuator_command, ActuatorCommand::default());
            break;
        }
        if fallback.is_some() {
            assert_eq!(out.phase, FlightPhase::Descent);
            throttle_min = throttle_min.min(out.actuator_command.thrust_norm);
            // A ground packet during the fallback is refused.
            assert_eq!(
                runtime.apply_command(control(1_000 + (now / 1_000) as u32, FlightPhase::Descent, 0.9), now),
                Err(CommandRejection::LinkLossActive)
            );
        }
    }
    let loss = fallback.expect("fallback engaged");
    // Engaged once the held command expired (command timeout).
    assert!(loss.since_us - silent_from <= DEFAULT_SINGLE_COMMAND_TIMEOUT_US + 20_000);
    assert!((loss.throttle_at_loss - 0.6).abs() < 1e-4);
    let expected = 0.6 * limits.link_loss_descent_throttle_fraction;
    assert!((throttle_min - expected).abs() < 1e-3, "{throttle_min} vs {expected}");
    assert_eq!(runtime.core().state().last_command.gimbal_rad, [0.0, 0.0]);
    let terminate_us = monoprop_flight_core::state::seconds_to_us(limits.link_loss_terminate_s);
    assert!(now - loss.since_us >= terminate_us && now - loss.since_us < terminate_us + 20_000);
    assert_eq!(
        runtime.core().state().termination_reason,
        Some(TerminationReason::LinkTimeout)
    );
}

#[test]
fn launch_grace_waits_for_the_first_ground_command() {
    let mut runtime = launched(None);
    let t = runtime.core().state().last_state_time_us;
    let out = runtime.step(sensor(t + LAUNCH_LINK_GRACE_US / 2));
    assert_eq!(out.phase, FlightPhase::Hover);
    assert_eq!(out.actuator_command.thrust_norm, 0.0);
    runtime.step(sensor(t + LAUNCH_LINK_GRACE_US / 2 + 10_000));
    let out = runtime.step(sensor(t + LAUNCH_LINK_GRACE_US + 20_000));
    assert!(runtime.core().link_loss().is_some());
    assert_eq!(out.phase, FlightPhase::Descent);
}

#[test]
fn descent_is_one_way() {
    let mut runtime = launched(None);
    let t = runtime.core().state().last_state_time_us;
    runtime.apply_text_command(TextCommand::Land, t + 1_000);
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Descent);
    runtime.apply_text_command(TextCommand::Hover, t + 2_000);
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Descent);
    // A control frame that still says Hover is accepted for its actuators only.
    runtime
        .apply_command(control(1, FlightPhase::Hover, 0.4), t + 3_000)
        .unwrap();
    let out = runtime.step(sensor(t + 10_000));
    assert_eq!(out.phase, FlightPhase::Descent);
    // With no accurate height source Descent never declares Landed itself.
    let mut now = t + 10_000;
    for k in 0..300u32 {
        now += 10_000;
        runtime
            .apply_command(control(2 + k, FlightPhase::Descent, 0.3), now)
            .unwrap();
        let out = runtime.step(sensor(now));
        if !CONFIG.lidar_enabled {
            assert_eq!(out.phase, FlightPhase::Descent);
        }
    }
}

#[test]
fn kill_latches_until_explicit_reset() {
    let mut runtime = launched(None);
    let t = runtime.core().state().last_state_time_us;
    runtime.apply_command(control(1, FlightPhase::Hover, 0.5), t).unwrap();
    runtime.step(sensor(t + 10_000));
    runtime.apply_text_command(TextCommand::Kill, t + 15_000);
    let out = runtime.step(sensor(t + 20_000));
    assert!(out.terminated);
    assert_eq!(out.termination_reason, Some(TerminationReason::OperatorKill));
    assert_eq!(out.actuator_command, ActuatorCommand::default());
    // A second kill, ground commands and the arming sequence all leave it latched.
    runtime.apply_text_command(TextCommand::Kill, t + 30_000);
    for command in [TextCommand::Disarm, TextCommand::Ready, TextCommand::Arm, TextCommand::Launch] {
        runtime.apply_text_command(command, t + 40_000);
    }
    assert_eq!(
        runtime.apply_command(control(2, FlightPhase::Hover, 0.5), t + 50_000),
        Err(CommandRejection::Terminated)
    );
    let out = runtime.step(sensor(t + 60_000));
    assert!(out.terminated);
    assert_eq!(out.actuator_command, ActuatorCommand::default());

    runtime.apply_text_command(TextCommand::ResetTermination, t + 70_000);
    assert!(!runtime.core().state().flight_terminated);
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Standby);
    // After the reset a fresh ground session (new numbering) is accepted.
    assert_eq!(runtime.apply_command(control(1, FlightPhase::Standby, 0.0), t + 80_000), Ok(()));
    assert_eq!(
        runtime.step(sensor(t + 90_000)).actuator_command,
        ActuatorCommand::default()
    );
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
fn launch_without_a_gps_fix_is_refused_by_default() {
    let mut runtime = Runtime::new();
    for tick in 1..=CONFIG.align_window_samples as u64 {
        runtime.step_with_gps(&mut sensor(tick * 10_000), None);
    }
    let now = CONFIG.align_window_samples as u64 * 10_000;
    assert!(runtime.core().navigator().is_aligned());
    runtime.apply_text_command(TextCommand::MissionTetheredHover, now);
    runtime.apply_text_command(TextCommand::Ready, now);
    runtime.apply_text_command(TextCommand::Arm, now);
    let expected = if CONFIG.launch_allow_imu_only {
        Ok(())
    } else {
        Err(FlightError::NavigationNotReady)
    };
    assert_eq!(runtime.core_mut().launch(now), expected);
}

#[test]
fn descent_accepts_ground_throttle() {
    let mut runtime = launched(None);
    let us = runtime.core().state().last_state_time_us;
    let now = us;
    runtime.apply_text_command(TextCommand::Land, now);
    assert_eq!(runtime.core().state().flight_phase, FlightPhase::Descent);
    let _ = runtime.apply_command(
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
    let _ = runtime.apply_command(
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
