use super::*;
use crate::state::ImuData;

fn config() -> Config {
    Config {
        align_window_samples: 5,
        pad_ground_samples: 3,
        lidar_enabled: true,
        pad_zupt_enabled: false,
        imu_learn_noise: false,
        gps_enabled: false,
        // Filter tests; the GPS launch gate has its own tests below.
        launch_allow_imu_only: true,
        ..CONFIG
    }
}

fn stationary_config() -> Config {
    Config {
        lidar_enabled: false,
        pad_zupt_enabled: true,
        imu_learn_noise: true,
        ..config()
    }
}

fn pad_input(tick: u64, z_bias: f64, scatter: f64) -> nav_inputs::SensorData {
    let sign = if tick % 2 == 0 { 1.0 } else { -1.0 };
    nav_inputs::SensorData {
        imu_a: Some(ImuSample {
            t_us: tick * 10_000,
            accel: [0.0, 0.0, GRAVITY + z_bias + sign * scatter],
            gyro: [0.002, -0.003, 0.004],
        }),
        ..nav_inputs::SensorData::default()
    }
}

#[test]
fn stationary_updates_estimate_residual_bias_without_hard_zeroing_state() {
    let mut nav = MonopropNavigator::new(stationary_config());
    for tick in 1..=3_000 {
        nav.update_inputs(&pad_input(tick, 0.25, 0.08), tick * 10_000, true);
    }
    let f = nav.esekf().unwrap();
    assert!(nav.status().zupt_updates > 100);
    assert_eq!(nav.status().zupt_rejected, 0);
    assert!((f.x.ab.z - 0.25).abs() < 0.025, "bias={:?}", f.x.ab);
    assert!(f.x.v.norm() < 0.01, "velocity={:?}", f.x.v);
    assert!(f.x.p.norm() < 0.15, "position={:?}", f.x.p);
    assert_ne!(f.x.v, V3::zeros());
    // Position is not a pseudo-measurement: adding a translation must survive a ZUPT.
    nav.filter.as_mut().unwrap().x.p = V3::new(2.0, -3.0, 4.0);
    let before = nav.esekf().unwrap().x.p;
    let updates = nav.status().zupt_updates;
    for tick in 3_001..=3_021 {
        nav.update_inputs(&pad_input(tick, 0.25, 0.08), tick * 10_000, true);
    }
    assert!(nav.status().zupt_updates > updates);
    assert!((nav.esekf().unwrap().x.p - before).norm() < 0.01);
}

#[test]
fn pad_corrections_require_fresh_still_samples_and_stop_outside_prelaunch() {
    let mut nav = MonopropNavigator::new(stationary_config());
    for tick in 1..=200 {
        nav.update_inputs(&pad_input(tick, 0.0, 0.0), tick * 10_000, true);
    }
    assert!(nav.status().stationary);
    assert_eq!(nav.status().zupt_updates, 1);
    for _ in 0..20 {
        nav.update_inputs(&pad_input(200, 0.0, 0.0), 2_000_000, true);
    }
    assert_eq!(nav.status().stationary_samples, 200);
    assert_eq!(nav.status().zupt_updates, 1);
    nav.update_inputs(&nav_inputs::SensorData::default(), 2_050_000, true);
    assert!(!nav.status().stationary);
    assert_eq!(nav.status().stationary_samples, 0);
    for tick in 206..=404 {
        nav.update_inputs(&pad_input(tick, 0.0, 0.0), tick * 10_000, true);
    }
    assert_eq!(nav.status().zupt_updates, 1);
    nav.update_inputs(&pad_input(405, 0.0, 0.0), 4_050_000, true);
    assert_eq!(nav.status().zupt_updates, 2);
    let mut moving = pad_input(406, 0.0, 0.0);
    moving.imu_a.as_mut().unwrap().gyro[0] = 0.2;
    nav.update_inputs(&moving, 4_060_000, true);
    assert_eq!(nav.status().stationary_samples, 0);
    for tick in 407..=606 {
        nav.update_inputs(&pad_input(tick, 0.0, 0.0), tick * 10_000, true);
    }
    assert_eq!(nav.status().zupt_updates, 3);
    nav.update_inputs(&pad_input(607, 0.7, 0.0), 6_070_000, true);
    assert!(!nav.status().stationary); // acceleration changed even though |a|-g is allowed
    for tick in 608..=900 {
        nav.update_inputs(&pad_input(tick, 0.0, 0.0), tick * 10_000, false);
    }
    assert_eq!(nav.status().zupt_updates, 3);
    assert_eq!(nav.status().stationary_samples, 0);
    assert!(!nav.status().noise_learned);
}

#[test]
fn learned_noise_uses_stationary_scatter_once_and_preserves_datasheet_floors() {
    for scatter in [0.0, 0.08] {
        let cfg = stationary_config();
        let mut nav = MonopropNavigator::new(cfg);
        for tick in 1..=999 {
            nav.update_inputs(&pad_input(tick, 0.2, scatter), tick * 10_000, true);
        }
        assert!(!nav.status().noise_learned);
        nav.update_inputs(&pad_input(1000, 0.2, scatter), 10_000_000, true);
        let learned = nav.diagnostics().learned_noise.unwrap();
        let expected_std = scatter * (1000.0_f64 / 999.0).sqrt();
        assert!((learned.accel_std[2] - expected_std).abs() < 1e-10);
        assert_eq!(learned.samples, 1000);
        assert_eq!(
            learned.sigma_g,
            cfg.imu_gyro_noise_density * cfg.imu_rate_hz.sqrt()
        );
        assert_eq!(
            learned.sigma_a,
            expected_std.max(cfg.imu_accel_noise_density * cfg.imu_rate_hz.sqrt())
        );
        for tick in 1001..=2010 {
            // Continued pad noise and then flight must not retune the frozen estimate.
            nav.update_inputs(&pad_input(tick, 0.2, 0.1), tick * 10_000, tick < 1500);
        }
        assert_eq!(nav.diagnostics().learned_noise, Some(learned));
        assert_eq!(nav.esekf().unwrap().spec.sigma_a, learned.sigma_a);
        assert_eq!(nav.esekf().unwrap().spec.sigma_g, learned.sigma_g);
    }
}

#[test]
fn gps_motion_and_outage_veto_pad_updates_and_gps_ticks_defer_zupt() {
    let mut nav = MonopropNavigator::new(Config {
        gps_enabled: true,
        ..stationary_config()
    });
    for tick in 1..=200 {
        nav.update_inputs(&pad_input(tick, 0.0, 0.0), tick * 10_000, true);
    }
    let updates = nav.status().zupt_updates;
    let fix = |tick: u64, speed| GpsFix {
        received_us: tick * 10_000,
        time_of_week_ms: (tick * 10) as u32,
        latitude_deg: 33.8,
        longitude_deg: -84.7,
        ellipsoid_height_m: 260.0,
        velocity_ned_mps: [speed, 0.0, 0.0],
        horizontal_accuracy_m: 0.5,
        vertical_accuracy_m: 0.6,
        speed_accuracy_mps: 0.1,
    };
    nav.prepare_gps_fix(fix(201, 0.5), 2_010_000, true);
    nav.update_inputs(&pad_input(201, 0.0, 0.0), 2_010_000, true);
    assert!(!nav.status().stationary);
    for tick in 202..=401 {
        nav.prepare_gps_fix(fix(tick, 0.0), tick * 10_000, true);
        nav.update_inputs(&pad_input(tick, 0.0, 0.0), tick * 10_000, true);
    }
    assert_eq!(nav.status().zupt_updates, updates + 1);
    for tick in 402..=420 {
        nav.update_inputs(&pad_input(tick, 0.0, 0.0), tick * 10_000, true);
    }
    let mut input = pad_input(421, 0.0, 0.0);
    input.gps = Some(nav_inputs::GpsSample {
        t_us: 4_210_000,
        position: [0.0; 3],
        sigma: [0.5; 3],
    });
    nav.update_inputs(&input, 4_210_000, true);
    assert_eq!(nav.status().gps_position_updates, 1);
    assert_eq!(nav.status().zupt_updates, updates + 1); // due but GPS already did matrix work
    nav.update_inputs(&pad_input(422, 0.0, 0.0), 4_220_000, true);
    assert_eq!(nav.status().zupt_updates, updates + 2);
    for tick in 423..=552 {
        nav.update_inputs(&pad_input(tick, 0.0, 0.0), tick * 10_000, true);
    }
    assert!(!nav.status().stationary);
    assert_eq!(nav.status().stationary_samples, 0);
    assert_eq!(nav.status().gps_origin_samples, 0);
}

fn sample(t_us: u64) -> SensorData {
    SensorData {
        timestamp_us: t_us,
        imu_data: Some(ImuData {
            accel_mps2: [0.0, 0.0, GRAVITY as f32],
            gyro_rps: [0.002, -0.003, 0.004],
            mag_ut: [0.0; 3],
        }),
        lidar_range_m: Some(0.3),
        ..SensorData::default()
    }
}

fn align_on_pad(nav: &mut MonopropNavigator) {
    for tick in 1..=5 {
        let state = nav.update(&sample(tick * 10_000), 0.01, true);
        assert_eq!(state.is_some(), tick == 5);
    }
    assert!(nav.is_aligned());
    assert!(nav.is_ready());
    assert!(nav.status().ground_measured);
}

#[test]
fn real_pad_window_sets_origin_and_gyro_bias_without_magnetometer() {
    let mut nav = MonopropNavigator::new(config());
    assert!(nav.get_state_vector().is_none());
    align_on_pad(&mut nav);
    let f = nav.esekf().unwrap();
    assert_eq!(f.x.p, V3::zeros());
    assert_eq!(f.x.v, V3::zeros());
    assert!((f.x.wb - V3::new(0.002, -0.003, 0.004)).norm() < 1e-8);
    assert_eq!(nav.estimate_timestamp_us(), Some(50_000));
    assert!(
        nav.vehicle_state()
            .unwrap()
            .angular_velocity_rps
            .iter()
            .all(|v| v.abs() < 1e-7)
    );
}

#[test]
fn gravity_alignment_respects_tilt_and_chosen_heading() {
    let mut cfg = config();
    cfg.align_launch_yaw_rad = 0.4;
    let expected = Quat::from_euler_angles(0.12, -0.15, cfg.align_launch_yaw_rad);
    let accel = expected.inverse() * V3::new(0.0, 0.0, GRAVITY);
    let mut nav = MonopropNavigator::new(cfg);
    for tick in 1..=5 {
        let mut s = sample(tick * 10_000);
        s.imu_data.as_mut().unwrap().accel_mps2 = accel.map(|v| v as f32).into();
        nav.update(&s, 0.01, true);
    }
    assert!(nav.esekf().unwrap().x.q.angle_to(&expected) < 1e-6);
}

#[test]
fn disabled_gps_cannot_change_state_or_covariance_through_either_input_api() {
    let mut nav = MonopropNavigator::new(config());
    assert!(!nav.config().gps_enabled);
    align_on_pad(&mut nav);
    let nominal = nav.esekf().unwrap().x;
    let covariance = nav.esekf().unwrap().p;
    nav.update(
        &SensorData {
            timestamp_us: 60_000,
            gps_data: Some([0.02, -0.01, 0.01]),
            gps_velocity_mps: Some([1.0, 2.0, 3.0]),
            ..SensorData::default()
        },
        0.01,
        false,
    );
    assert_eq!(nav.esekf().unwrap().x, nominal);
    assert_eq!(nav.esekf().unwrap().p, covariance);
    nav.update_inputs(
        &nav_inputs::SensorData {
            gps: Some(nav_inputs::GpsSample {
                t_us: 70_000,
                position: [0.02, -0.01, 0.01],
                sigma: [0.05; 3],
            }),
            ..nav_inputs::SensorData::default()
        },
        70_000,
        false,
    );
    assert_eq!(nav.esekf().unwrap().x, nominal);
    assert_eq!(nav.esekf().unwrap().p, covariance);
}

#[test]
fn explicitly_enabled_gps_can_still_fuse_valid_fixes() {
    let mut nav = MonopropNavigator::new(Config {
        gps_enabled: true,
        ..config()
    });
    align_on_pad(&mut nav);
    nav.cfg.launch_allow_imu_only = false;
    assert!(!nav.is_ready(), "no GPS fused yet");
    let variance = nav.esekf().unwrap().p[(0, 0)];
    nav.update_inputs(
        &nav_inputs::SensorData {
            gps: Some(nav_inputs::GpsSample {
                t_us: 60_000,
                position: [0.02, -0.01, 0.01],
                sigma: [0.05; 3],
            }),
            ..nav_inputs::SensorData::default()
        },
        60_000,
        false,
    );
    let filter = nav.esekf().unwrap();
    assert!(filter.x.p.x > 0.0 && filter.x.p.x < 0.02);
    assert!(filter.p[(0, 0)] < variance);
    assert!(nav.is_ready());
    nav.update_inputs(
        &nav_inputs::SensorData::default(),
        60_001 + nav.config().gps_max_age_us,
        true,
    );
    // A stale fix no longer satisfies the launch gate.
    assert!(!nav.is_ready());
}

#[test]
fn gps_velocity_is_fused_once_and_outliers_are_gated() {
    let mut nav = MonopropNavigator::new(Config {
        gps_enabled: true,
        ..config()
    });
    align_on_pad(&mut nav);
    let input = nav_inputs::SensorData {
        gps_velocity: Some(nav_inputs::GpsVelocitySample {
            t_us: 60_000,
            velocity: [0.05, -0.03, 0.01],
            sigma: 0.1,
        }),
        ..nav_inputs::SensorData::default()
    };
    let variance = nav.esekf().unwrap().p[(3, 3)];
    nav.update_inputs(&input, 60_000, false);
    assert!(nav.esekf().unwrap().x.v.x > 0.0);
    assert!(nav.esekf().unwrap().x.v.y < 0.0);
    assert!(nav.esekf().unwrap().p[(3, 3)] < variance);
    assert_eq!(nav.status().gps_velocity_updates, 1);
    let covariance = nav.esekf().unwrap().p;
    let state = nav.esekf().unwrap().x;
    nav.update_inputs(&input, 70_000, false);
    assert_eq!(nav.esekf().unwrap().p, covariance);
    nav.update_inputs(
        &nav_inputs::SensorData {
            gps_velocity: Some(nav_inputs::GpsVelocitySample {
                t_us: 80_000,
                velocity: [1000.0, 0.0, 0.0],
                sigma: 0.1,
            }),
            ..nav_inputs::SensorData::default()
        },
        80_000,
        false,
    );
    assert_eq!(nav.esekf().unwrap().x, state);
    assert_eq!(nav.status().gps_velocity_updates, 1);
}

#[test]
fn diagnostics_distinguish_gps_acceptance_rejection_and_duplicate_samples() {
    let mut nav = MonopropNavigator::new(Config {
        gps_enabled: true,
        ..config()
    });
    align_on_pad(&mut nav);
    let input = |t_us, value| nav_inputs::SensorData {
        gps: Some(nav_inputs::GpsSample {
            t_us,
            position: [value, 0.0, 0.0],
            sigma: [0.5; 3],
        }),
        gps_velocity: Some(nav_inputs::GpsVelocitySample {
            t_us,
            velocity: [value, 0.0, 0.0],
            sigma: 0.1,
        }),
        ..nav_inputs::SensorData::default()
    };
    nav.update_inputs(&input(60_000, 0.01), 60_000, true);
    let accepted = nav.diagnostics();
    assert!(accepted.gps_position.unwrap().accepted);
    assert!(accepted.gps_velocity.unwrap().accepted);
    assert_eq!(accepted.gps_position.unwrap().innovation, [0.01, 0.0, 0.0]);
    assert_eq!(accepted.gps_velocity.unwrap().innovation, [0.01, 0.0, 0.0]);
    let before = nav.esekf().unwrap().x;
    let covariance = nav.esekf().unwrap().p;
    nav.update_inputs(&input(70_000, 1000.0), 70_000, true);
    let rejected = nav.diagnostics();
    assert!(!rejected.gps_position.unwrap().accepted);
    assert!(!rejected.gps_velocity.unwrap().accepted);
    assert!((rejected.gps_position.unwrap().innovation[0] - (1000.0 - before.p.x)).abs() < 1e-9);
    assert!((rejected.gps_velocity.unwrap().innovation[0] - (1000.0 - before.v.x)).abs() < 1e-9);
    let status = nav.status();
    assert_eq!(
        (status.gps_position_updates, status.gps_velocity_updates),
        (1, 1)
    );
    assert_eq!(
        (status.gps_position_rejected, status.gps_velocity_rejected),
        (1, 1)
    );
    assert_eq!(status.last_gps_fused_us, Some(60_000));
    assert_eq!(status.last_gps_velocity_fused_us, Some(60_000));
    nav.update_inputs(&input(70_000, 1000.0), 80_000, true);
    assert_eq!(nav.diagnostics(), rejected);
    assert_eq!(nav.status(), status);
    assert_eq!(nav.esekf().unwrap().x, before);
    assert_eq!(nav.esekf().unwrap().p, covariance);
}

#[test]
fn acceleration_diagnostics_use_mount_frame_attitude_and_bias_without_changing_filter() {
    let cfg = Config {
        lidar_enabled: false,
        align_launch_yaw_rad: 0.4,
        ..config()
    };
    let mut nav = MonopropNavigator::new(cfg);
    let q = Quat::from_euler_angles(0.15, -0.1, cfg.align_launch_yaw_rad);
    let body_accel = q.inverse() * V3::new(0.0, 0.0, GRAVITY + 0.2);
    for tick in 1..=5 {
        nav.update_inputs(
            &nav_inputs::SensorData {
                imu_a: Some(ImuSample {
                    t_us: tick * 10_000,
                    accel: body_accel.into(),
                    gyro: [0.0; 3],
                }),
                ..nav_inputs::SensorData::default()
            },
            tick * 10_000,
            true,
        );
    }
    assert!(nav.is_aligned());
    let d = nav.diagnostics();
    assert!((d.accel_norm_minus_g.unwrap() - 0.2).abs() < 1e-9);
    assert!((v3(d.acceleration_nav.unwrap()) - V3::new(0.0, 0.0, 0.2)).norm() < 1e-9);
    nav.filter.as_mut().unwrap().x.ab = q.inverse() * V3::new(0.0, 0.0, 0.2);
    let before = nav.esekf().unwrap().x;
    let covariance = nav.esekf().unwrap().p;
    assert!(v3(nav.diagnostics().acceleration_nav.unwrap()).norm() < 1e-9);
    nav.update_inputs(&nav_inputs::SensorData::default(), 60_000, true);
    assert_eq!(nav.diagnostics().imu.unwrap().t_us, 50_000);
    assert_eq!(nav.esekf().unwrap().x, before);
    assert_eq!(nav.esekf().unwrap().p, covariance);
}

#[test]
fn antenna_rotation_does_not_appear_as_translation() {
    let mut nav = MonopropNavigator::new(config());
    align_on_pad(&mut nav);
    let filter = nav.filter.as_mut().unwrap();
    let offset = V3::new(0.4, -0.2, 0.1);
    let gyro = filter.x.wb + V3::new(0.2, -0.3, 0.4);
    let measured = filter.x.q * (gyro - filter.x.wb).cross(&offset);
    let before = filter.x;
    assert!(update_gps_velocity(filter, &gyro, &offset, &measured, 0.1));
    assert!((filter.x.v - before.v).norm() < 1e-12);
    assert!(filter.x.q.angle_to(&before.q) < 1e-12);
}

#[test]
fn motion_gaps_duplicates_and_flight_do_not_fake_alignment() {
    let mut nav = MonopropNavigator::new(config());
    for tick in 1..=3 {
        nav.update(&sample(tick * 10_000), 0.01, true);
    }
    for _ in 0..10 {
        nav.update(&sample(30_000), 0.01, true);
    }
    assert_eq!(nav.status().alignment_samples, 3);
    let mut moving = sample(40_000);
    moving.imu_data.as_mut().unwrap().gyro_rps[0] = 0.5;
    nav.update(&moving, 0.01, true);
    assert_eq!(nav.status().alignment_samples, 0);
    nav.update(&sample(50_000), 0.01, true);
    nav.update(
        &SensorData {
            timestamp_us: 100_000,
            ..SensorData::default()
        },
        0.05,
        true,
    );
    assert_eq!(nav.status().alignment_samples, 0);
    for tick in 11..=20 {
        assert!(nav.update(&sample(tick * 10_000), 0.01, false).is_none());
    }
    assert!(!nav.is_aligned());
    assert_eq!(nav.status().alignment_samples, 0);
}

#[test]
fn missing_lidar_or_required_magnetic_field_blocks_alignment() {
    let mut nav = MonopropNavigator::new(config());
    for tick in 1..=10 {
        let mut s = sample(tick * 10_000);
        s.lidar_range_m = None;
        assert!(nav.update(&s, 0.01, true).is_none());
    }
    let mut nav = MonopropNavigator::new(Config {
        mag_enabled: true,
        ..config()
    });
    for tick in 1..=10 {
        assert!(nav.update(&sample(tick * 10_000), 0.01, true).is_none());
    }
    for tick in 11..=12 {
        let mut s = sample(tick * 10_000);
        s.imu_data.as_mut().unwrap().mag_ut = mag_reference().map(|v| v as f32).into();
        nav.update(&s, 0.01, true);
    }
    assert!(nav.is_aligned());
}

#[test]
fn disabled_lidar_allows_alignment_without_gps_and_ignores_ranges() {
    let mut nav = MonopropNavigator::new(Config {
        lidar_enabled: false,
        gps_enabled: true,
        pad_imu_height_above_pad: 0.0,
        ..config()
    });
    for tick in 1..=5 {
        let mut s = sample(tick * 10_000);
        s.lidar_range_m = None;
        assert_eq!(nav.update(&s, 0.01, true).is_some(), tick == 5);
    }
    assert!(nav.is_aligned());
    assert!(!nav.status().ground_measured);
    nav.cfg.launch_allow_imu_only = false;
    assert!(!nav.is_ready(), "aligned but never had a GPS fix");

    // Even an accidentally supplied range must not change the estimate/covariance.
    let before = nav.esekf().unwrap().x;
    let covariance = nav.esekf().unwrap().p;
    nav.update(
        &SensorData {
            timestamp_us: 60_000,
            lidar_range_m: Some(0.3),
            ..SensorData::default()
        },
        0.01,
        true,
    );
    assert_eq!(nav.esekf().unwrap().x.p, before.p);
    assert_eq!(nav.esekf().unwrap().x.v, before.v);
    assert_eq!(nav.esekf().unwrap().p, covariance);
    assert_eq!(nav.last_lidar, None);

    let mut s = sample(70_000);
    s.lidar_range_m = None;
    s.gps_data = Some([0.0; 3]);
    nav.update(&s, 0.01, true);
    assert!(nav.is_ready());
    nav.update(
        &SensorData {
            timestamp_us: 70_001 + CONFIG.gps_max_age_us,
            ..SensorData::default()
        },
        0.01,
        true,
    );
    assert!(!nav.is_ready());
    nav.cfg.launch_allow_imu_only = true;
    assert!(nav.is_ready(), "explicit IMU-only option");
}

#[test]
fn imu_gap_is_bridged_with_inflated_covariance_and_flags_degraded() {
    let mut nav = MonopropNavigator::new(config());
    align_on_pad(&mut nav);
    // Constant upward specific force above gravity: the vehicle accelerates.
    let push = |t_us: u64| SensorData {
        timestamp_us: t_us,
        imu_data: Some(ImuData {
            accel_mps2: [0.0, 0.0, GRAVITY as f32 + 1.0],
            gyro_rps: [0.002, -0.003, 0.004],
            mag_ut: [0.0; 3],
        }),
        ..SensorData::default()
    };
    nav.update(&push(60_000), 0.01, false);
    let v_before = nav.esekf().unwrap().x.v.z;
    let p_before = nav.esekf().unwrap().p;
    // 200 ms with no samples (max_gap_us is 50 ms).
    nav.update(&push(260_000), 0.01, false);
    let f = nav.esekf().unwrap();
    assert_eq!(nav.status().imu_gaps, 1);
    // The state moved across the gap instead of freezing.
    assert!(f.x.v.z - v_before > 0.15, "dv = {}", f.x.v.z - v_before);
    for k in 0..9 {
        assert!(f.p[(k, k)] > p_before[(k, k)], "P[{k}] did not grow");
    }
    assert!(nav.status().degraded);
    assert!(!nav.is_ready(), "degraded estimate blocks launch");
    for tick in 1..=110 {
        nav.update(&push(260_000 + tick * 10_000), 0.01, false);
    }
    assert!(!nav.status().degraded);
    assert!(nav.is_ready());
}

#[test]
fn persistent_gps_rejection_reinflates_position_covariance() {
    let mut nav = MonopropNavigator::new(Config {
        gps_enabled: true,
        ..config()
    });
    align_on_pad(&mut nav);
    let fix = |t_us: u64, x: f64| nav_inputs::SensorData {
        gps: Some(nav_inputs::GpsSample {
            t_us,
            position: [x, 0.0, 0.0],
            sigma: [0.05; 3],
        }),
        ..nav_inputs::SensorData::default()
    };
    // A real 5 m offset (for example after an unmodelled excursion) is far
    // outside the gate of a tight pad covariance.
    let mut t = 60_000;
    for _ in 0..GPS_REJECTIONS_BEFORE_INFLATE - 1 {
        t += 200_000;
        nav.update_inputs(&fix(t, 5.0), t, false);
    }
    assert_eq!(nav.status().gps_position_updates, 0);
    assert_eq!(nav.status().gps_covariance_resets, 0);
    t += 200_000;
    nav.update_inputs(&fix(t, 5.0), t, false);
    assert_eq!(nav.status().gps_covariance_resets, 1);
    assert!(nav.esekf().unwrap().p[(0, 0)] > 25.0);
    // The next fix is accepted and pulls the estimate to GPS.
    t += 200_000;
    nav.update_inputs(&fix(t, 5.0), t, false);
    assert_eq!(nav.status().gps_position_updates, 1);
    assert!(nav.esekf().unwrap().x.p.x > 4.0);
}

#[test]
fn configured_ground_height_can_replace_unavailable_pad_ranges() {
    let mut nav = MonopropNavigator::new(Config {
        pad_imu_height_above_pad: 0.25,
        ..config()
    });
    for tick in 1..=5 {
        let mut s = sample(tick * 10_000);
        s.lidar_range_m = None;
        nav.update(&s, 0.01, true);
    }
    assert!(nav.is_aligned());
    assert!(!nav.status().ground_measured);
    assert_eq!(nav.lidar.ground_z, -0.25);
}

#[test]
fn altitude_and_nominal_state_remain_ekf_outputs_between_lidar_samples() {
    let mut nav = MonopropNavigator::new(config());
    align_on_pad(&mut nav);
    for tick in 6..=60 {
        let mut s = sample(tick * 10_000);
        s.lidar_range_m = (tick % 2 == 0).then_some(0.3);
        let state = nav.update(&s, 0.01, false).unwrap();
        assert_eq!(state.position_m, nav.esekf().unwrap().position_f32());
        assert_eq!(&nav.get_state_vector().unwrap()[0..3], &state.position_m);
        assert!(state.position_m[2].abs() < 1e-4);
    }
    // An outlier must be gated by the EKF, never overwrite altitude directly.
    let mut outlier = sample(610_000);
    outlier.lidar_range_m = Some(3.5);
    let state = nav.update(&outlier, 0.01, false).unwrap();
    assert!(state.position_m[2].abs() < 0.1);
}

#[test]
fn no_new_imu_means_no_prediction_or_new_estimate_timestamp() {
    let mut nav = MonopropNavigator::new(config());
    align_on_pad(&mut nav);
    let covariance = nav.esekf().unwrap().p;
    let nominal = nav.esekf().unwrap().x;
    nav.update(
        &SensorData {
            timestamp_us: 60_000,
            ..SensorData::default()
        },
        0.01,
        false,
    );
    assert_eq!(nav.esekf().unwrap().p, covariance);
    assert_eq!(nav.esekf().unwrap().x, nominal);
    assert_eq!(nav.estimate_timestamp_us(), Some(50_000));
    nav.update(&sample(40_000), 0.01, false); // old sample, no fabricated timestamp
    assert_eq!(nav.estimate_timestamp_us(), Some(50_000));
    nav.update(&sample(70_000), 0.01, false);
    assert_eq!(nav.estimate_timestamp_us(), Some(70_000));
    assert_ne!(nav.esekf().unwrap().p, covariance);
}

#[test]
fn dual_imu_pairing_deduplicates_and_preserves_rate_on_dropout() {
    let cfg = Config {
        imu_pair_diff_min_pairs: 3,
        ..config()
    };
    let mut nav = MonopropNavigator::new(cfg);
    let reading = |t_us, bias| ImuSample {
        t_us,
        accel: [0.0, 0.0, GRAVITY],
        gyro: [0.0, 0.0, bias],
    };
    for tick in 1..=5 {
        let t_us = tick * 10_000;
        let inputs = nav_inputs::SensorData {
            imu_a: Some(reading(t_us, 0.006)),
            imu_b: Some(reading(t_us, -0.002)),
            lidar: Some(nav_inputs::LidarSample { t_us, range: 0.3 }),
            ..nav_inputs::SensorData::default()
        };
        nav.update_inputs(&inputs, t_us, true);
        nav.update_inputs(&inputs, t_us, true); // duplicate packet must not train twice
    }
    assert_eq!(nav.pair.pairs(), 5);
    assert!(nav.is_aligned());
    let state = nav
        .update_inputs(
            &nav_inputs::SensorData {
                imu_a: Some(reading(60_000, 0.006)),
                ..nav_inputs::SensorData::default()
            },
            60_000,
            false,
        )
        .unwrap();
    assert!(state.angular_velocity_rps[2].abs() < 1e-7);
    assert_eq!(nav.estimate_timestamp_us(), Some(60_000));
}
