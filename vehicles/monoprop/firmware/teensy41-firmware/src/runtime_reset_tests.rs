use super::*;
use monoprop_common::{ControlMode, ImuData, TerminationReason};
use monoprop_flight_core::{gps::GpsFix, traits::Navigator};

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

fn aligned_runtime() -> Runtime {
    let mut runtime = Runtime::new();
    for tick in 1..=u64::from(CONFIG.align_window_samples) {
        runtime.step_with_gps(&mut sensor(tick * 10_000), None);
    }
    assert!(runtime.core.navigator().is_aligned());
    runtime
}

#[test]
fn ekf_reset_clears_origin_and_control_then_realigns_on_the_existing_clock() {
    let mut runtime = Runtime::new();
    runtime.apply_text_command(TextCommand::MissionTetheredHover, us(0.0));
    let end_tick =
        u64::from(CONFIG.align_window_samples) + CONFIG.gps_origin_window_us / 10_000 + 200;
    for tick in 1..=end_tick {
        let fix = (tick % 20 == 0).then_some(GpsFix {
            received_us: tick * 10_000 - 1_000,
            time_of_week_ms: (tick * 10) as u32,
            latitude_deg: 33.8,
            longitude_deg: -84.7,
            ellipsoid_height_m: 260.0,
            velocity_ned_mps: [0.0; 3],
            horizontal_accuracy_m: 0.4,
            vertical_accuracy_m: 0.7,
            speed_accuracy_mps: 0.1,
        });
        runtime.step_with_gps(&mut sensor(tick * 10_000), fix);
    }
    let before = runtime.core.navigator().status();
    assert!(before.gps_origin_set);
    assert!(before.gps_position_updates > 0 && before.gps_velocity_updates > 0);
    let command = LegacyGroundCommand {
        seq_id: 99,
        thrust_seq: [0.5; MPC_HORIZON_STEPS],
        ..LegacyGroundCommand::default()
    };
    let reset_us = (end_tick + 1) * 10_000;
    runtime
        .core
        .set_mpc_sequence(command.to_default_mpc_sequence(1_000_000))
        .unwrap();
    // Also leave a pending command in Runtime.
    runtime.apply_legacy_command(command, reset_us).unwrap();
    runtime.active_is_mpc_horizon = true;
    runtime.core.state_mut().vehicle_state.position_m = [100.0; 3];
    runtime.apply_text_command(TextCommand::ResetEkf, reset_us);

    let nav = runtime.core.navigator();
    assert!(!nav.is_aligned() && !nav.is_ready());
    assert!(!nav.status().gps_origin_set);
    assert_eq!(nav.status().gps_position_updates, 0);
    assert_eq!(nav.status().gps_velocity_updates, 0);
    assert_eq!(nav.status().alignment_samples, 0);
    assert!(nav.diagnostics().learned_noise.is_none());
    assert_eq!(nav.config().pad_gyro_max, CONFIG.pad_gyro_max);
    assert!(runtime.core.state().sensor_fusion_state.is_none());
    assert_eq!(runtime.core.state().vehicle_state.position_m, [0.0; 3]);
    assert_eq!(runtime.core.state().flight_phase, FlightPhase::Standby);
    assert_eq!(runtime.core.mission_mode(), MissionMode::TetheredHover);
    assert!(runtime.pending_command.is_none() && runtime.core.mpc_sequence().is_none());
    assert!(runtime.last_command_sequence.is_none() && runtime.last_valid_command_us.is_none());
    assert!(!runtime.active_is_mpc_horizon);
    assert!(
        runtime
            .telemetry(1, sensor(reset_us), ActuatorCommand::default())
            .is_none()
    );

    for tick in 1..=u64::from(CONFIG.align_window_samples) {
        let mut data = sensor(reset_us + tick * 10_000);
        let step = runtime.step_with_gps(&mut data, None);
        assert_eq!(step.actuator_command, ActuatorCommand::default());
    }
    assert!(runtime.core.navigator().is_aligned());
    assert!(!runtime.core.navigator().status().gps_origin_set);
    let stamp = runtime.core.navigator().estimate_timestamp_us().unwrap();
    assert!(stamp > reset_us);
    let telemetry = runtime
        .telemetry(2, sensor(stamp), ActuatorCommand::default())
        .unwrap();
    assert_eq!(telemetry.sensor_data.timestamp_us, stamp);
    assert!(
        telemetry
            .vehicle_state
            .position_m
            .iter()
            .all(|x| x.abs() < 0.01)
    );
    assert!(runtime.core.navigator().esekf().unwrap().x.ab.norm() < 1e-6);
    assert!(runtime.core.navigator().esekf().unwrap().x.wb.norm() < 1e-6);
}

#[test]
fn ekf_reset_rejection_does_not_touch_navigation_or_commands() {
    for phase in [
        FlightPhase::Ready,
        FlightPhase::Armed,
        FlightPhase::Ascent,
        FlightPhase::Hover,
        FlightPhase::Descent,
        FlightPhase::Landed,
    ] {
        let mut runtime = aligned_runtime();
        runtime.core.state_mut().flight_phase = phase;
        runtime.core.state_mut().last_command_update_us = 1_250_000;
        runtime
            .apply_legacy_command(LegacyGroundCommand::default(), us(2.9))
            .unwrap();
        let before = runtime.core.navigator().status();
        runtime.apply_text_command(TextCommand::ResetEkf, us(3.0));
        assert_eq!(runtime.core.navigator().status(), before);
        assert_eq!(runtime.core.state().flight_phase, phase);
        assert_eq!(runtime.core.state().last_command_update_us, 1_250_000);
        assert!(runtime.pending_command.is_some());
        assert_eq!(runtime.last_command_sequence, Some(0));
    }
}

#[test]
fn ekf_reset_does_not_clear_abort_or_override_jog() {
    for terminated in [false, true] {
        let mut runtime = aligned_runtime();
        if terminated {
            runtime.core.abort(us(2.1));
        } else {
            runtime.core.state_mut().control_mode = ControlMode::Jog;
        }
        let before = runtime.core.navigator().status();
        runtime.apply_text_command(TextCommand::ResetEkf, us(3.0));
        assert_eq!(runtime.core.navigator().status(), before);
        if terminated {
            assert!(runtime.core.state().flight_terminated);
            assert_eq!(
                runtime.core.state().termination_reason,
                Some(TerminationReason::OperatorAbort)
            );
        } else {
            assert_eq!(runtime.core.state().control_mode, ControlMode::Jog);
        }
    }
}
