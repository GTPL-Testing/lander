use super::*;
use crate::state::ImuData;

fn config() -> Config {
    Config {
        align_window_samples: 5,
        pad_ground_samples: 3,
        ..CONFIG
    }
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
