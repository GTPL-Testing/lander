use super::*;
use crate::config::CONFIG;

fn fix(time: u64) -> GpsFix {
    GpsFix {
        received_us: time,
        time_of_week_ms: (time / 1000) as u32,
        latitude_deg: 0.0,
        longitude_deg: 0.0,
        ellipsoid_height_m: 250.0,
        velocity_ned_mps: [0.0; 3],
        horizontal_accuracy_m: 0.6,
        vertical_accuracy_m: 1.0,
        speed_accuracy_mps: 0.12,
    }
}
fn config() -> Config {
    Config {
        gps_enabled: true,
        mag_enabled: false,
        gps_launch_heading_deg: 0.0,
        align_launch_yaw_rad: 0.0,
        // Coordinate/epoch tests isolate projection from the dwell gate tested below.
        gps_origin_window_us: 0,
        gps_origin_min_fixes: 1,
        ..CONFIG
    }
}

#[test]
fn origin_averages_distinct_stable_fixes_over_real_and_receiver_time() {
    let cfg = Config {
        gps_origin_window_us: 400_000,
        gps_origin_min_fixes: 3,
        ..config()
    };
    let mut reference = GpsReference::default();
    let anchor = V3::new(0.1, -0.2, 0.3);
    for (t, height) in [(10_000, 249.8), (210_000, 250.0)] {
        let f = GpsFix {
            ellipsoid_height_m: height,
            ..fix(t)
        };
        assert!(reference.project(f, t, &cfg, anchor, true).is_none());
    }
    assert_eq!(reference.origin_progress(), (2, 200_000));
    // Polling the same epoch never grows the window, regardless of receipt time.
    let repeated = GpsFix {
        time_of_week_ms: 210,
        ..fix(410_000)
    };
    assert!(
        reference
            .project(repeated, 410_000, &cfg, anchor, true)
            .is_none()
    );
    assert_eq!(reference.origin_progress(), (2, 200_000));
    let local = reference
        .project(
            GpsFix {
                ellipsoid_height_m: 250.2,
                ..fix(610_000)
            },
            610_000,
            &cfg,
            anchor,
            true,
        )
        .unwrap();
    assert!(reference.has_origin());
    assert!((local.position.position[2] - 0.5).abs() < 1e-8); // mean=250, current=250.2, anchor z=.3
    assert!((local.position.sigma[2] - ComplexField::sqrt(2.0)).abs() < 1e-10);
    // A new antenna estimate or loss of pad conditions never moves the frozen origin.
    reference.maintain_window(false, 710_000, cfg.gps_max_age_us);
    let local = reference
        .project(fix(810_000), 810_000, &cfg, V3::repeat(100.0), false)
        .unwrap();
    assert!((V3::from(local.position.position) - anchor).norm() < 1e-8);
}

#[test]
fn origin_requires_both_clock_spans_and_minimum_fix_count() {
    let cfg = Config {
        gps_origin_window_us: 400_000,
        gps_origin_min_fixes: 4,
        ..config()
    };
    for receiver_slow in [true, false] {
        let mut reference = GpsReference::default();
        for tick in 1..=3 {
            let receipt = tick * if receiver_slow { 200_000 } else { 100_000 };
            let epoch = tick * if receiver_slow { 100 } else { 200 };
            let f = GpsFix {
                time_of_week_ms: epoch as u32,
                ..fix(receipt)
            };
            assert!(
                reference
                    .project(f, receipt, &cfg, V3::zeros(), true)
                    .is_none()
            );
        }
        // Four fixes still cannot finish while one clock has advanced only 300 ms.
        let receipt = if receiver_slow { 800_000 } else { 400_000 };
        let f = GpsFix {
            time_of_week_ms: if receiver_slow { 400 } else { 800 },
            ..fix(receipt)
        };
        assert!(
            reference
                .project(f, receipt, &cfg, V3::zeros(), true)
                .is_none()
        );
        let receipt = if receiver_slow { 1_000_000 } else { 500_000 };
        let f = GpsFix {
            time_of_week_ms: if receiver_slow { 500 } else { 1000 },
            ..fix(receipt)
        };
        assert!(
            reference
                .project(f, receipt, &cfg, V3::zeros(), true)
                .is_some()
        );
    }
    let mut reference = GpsReference::default();
    for tick in 1..=3 {
        let t = tick * 200_000;
        assert!(
            reference
                .project(fix(t), t, &cfg, V3::zeros(), true)
                .is_none()
        );
    }
    assert!(
        reference
            .project(fix(800_000), 800_000, &cfg, V3::zeros(), true)
            .is_some()
    );
}

#[test]
fn origin_window_restarts_on_motion_spread_invalid_data_and_outage() {
    let cfg = Config {
        gps_origin_window_us: 400_000,
        gps_origin_min_fixes: 3,
        ..config()
    };
    let mut reference = GpsReference::default();
    assert!(
        reference
            .project(fix(10_000), 10_000, &cfg, V3::zeros(), true)
            .is_none()
    );
    let moving = GpsFix {
        velocity_ned_mps: [0.5, 0.0, 0.0],
        ..fix(210_000)
    };
    assert!(
        reference
            .project(moving, 210_000, &cfg, V3::zeros(), true)
            .is_none()
    );
    assert_eq!(reference.origin_progress(), (0, 0));
    assert!(reference.pad_motion_veto(210_000, &cfg));
    reference.project(fix(410_000), 410_000, &cfg, V3::zeros(), true);
    assert!(!reference.pad_motion_veto(410_000, &cfg));
    reference.project(
        GpsFix {
            ellipsoid_height_m: 260.0,
            ..fix(610_000)
        },
        610_000,
        &cfg,
        V3::zeros(),
        true,
    );
    assert_eq!(reference.origin_progress(), (0, 0));
    reference.project(fix(810_000), 810_000, &cfg, V3::zeros(), true);
    reference.project(
        GpsFix {
            horizontal_accuracy_m: 100.0,
            ..fix(1_010_000)
        },
        1_010_000,
        &cfg,
        V3::zeros(),
        true,
    );
    assert_eq!(reference.origin_progress(), (0, 0));
    reference.project(fix(1_210_000), 1_210_000, &cfg, V3::zeros(), true);
    reference.maintain_window(true, 3_000_000, cfg.gps_max_age_us);
    assert_eq!(reference.origin_progress(), (0, 0));
    assert!(reference.pad_motion_veto(3_000_000, &cfg));
    reference.project(fix(3_010_000), 3_010_000, &cfg, V3::zeros(), true);
    reference.maintain_window(false, 3_020_000, cfg.gps_max_age_us);
    assert!(!reference.has_origin());
    assert_eq!(reference.origin_progress(), (0, 0));
}

#[test]
fn north_launch_has_north_west_up_position_and_velocity() {
    let mut reference = GpsReference::default();
    let cfg = config();
    let first = reference
        .project(fix(10_000), 10_000, &cfg, V3::zeros(), true)
        .unwrap();
    assert_eq!(first.position.position, [0.0; 3]);
    let moved = GpsFix {
        latitude_deg: 0.00001,
        longitude_deg: 0.00001,
        ellipsoid_height_m: 251.0,
        velocity_ned_mps: [1.0, 2.0, -0.5],
        ..fix(20_000)
    };
    let local = reference
        .project(moved, 20_000, &cfg, V3::zeros(), false)
        .unwrap();
    assert!((local.position.position[0] - 1.1058).abs() < 0.001);
    assert!((local.position.position[1] + 1.11324).abs() < 0.001);
    assert!((local.position.position[2] - 1.0).abs() < 0.001);
    assert!((V3::from(local.velocity.velocity) - V3::new(1.0, -2.0, 0.5)).norm() < 1e-5);
    assert_eq!(local.position.t_us, moved.received_us);
    assert!(local.position.sigma[0] > moved.horizontal_accuracy_m);
    assert_eq!(local.velocity.sigma, 0.12);
}

#[test]
fn east_launch_and_enu_magnetic_frame_rotate_consistently() {
    for cfg in [
        Config {
            gps_launch_heading_deg: 90.0,
            ..config()
        },
        Config {
            mag_enabled: true,
            ..config()
        },
    ] {
        let mut reference = GpsReference::default();
        reference
            .project(fix(10_000), 10_000, &cfg, V3::zeros(), true)
            .unwrap();
        let moved = GpsFix {
            velocity_ned_mps: [1.0, 2.0, 3.0],
            ..fix(20_000)
        };
        assert!(
            (V3::from(
                reference
                    .project(moved, 20_000, &cfg, V3::zeros(), false)
                    .unwrap()
                    .velocity
                    .velocity
            ) - V3::new(2.0, 1.0, -3.0))
            .norm()
                < 1e-10
        );
    }
}

#[test]
fn origin_requires_pad_and_survives_reacquisition_with_antenna_offset() {
    let cfg = config();
    let mut reference = GpsReference::default();
    assert!(
        reference
            .project(fix(10_000), 10_000, &cfg, V3::zeros(), false)
            .is_none()
    );
    assert!(!reference.has_origin());
    let antenna = V3::new(0.1, -0.2, 0.3);
    let local = reference
        .project(fix(20_000), 20_000, &cfg, antenna, true)
        .unwrap();
    assert!((V3::from(local.position.position) - antenna).norm() < 1e-10);
    let next = reference
        .project(fix(10_000_000), 10_000_000, &cfg, V3::repeat(5.0), false)
        .unwrap();
    assert!((V3::from(next.position.position) - antenna).norm() < 1e-10);
}

#[test]
fn stale_future_duplicate_backward_and_poor_fixes_are_rejected() {
    let cfg = config();
    let mut reference = GpsReference::default();
    reference
        .project(fix(10_000), 10_000, &cfg, V3::zeros(), true)
        .unwrap();
    for (bad, now) in [
        (fix(20_000), 19_999),
        (fix(20_000), 20_000 + cfg.gps_max_age_us + 1),
        (
            GpsFix {
                time_of_week_ms: 10,
                ..fix(20_000)
            },
            20_000,
        ),
        (
            GpsFix {
                time_of_week_ms: 9,
                ..fix(20_000)
            },
            20_000,
        ),
        (
            GpsFix {
                latitude_deg: f64::NAN,
                ..fix(20_000)
            },
            20_000,
        ),
        (
            GpsFix {
                horizontal_accuracy_m: 20.0,
                ..fix(20_000)
            },
            20_000,
        ),
        (
            GpsFix {
                speed_accuracy_mps: 10.0,
                ..fix(20_000)
            },
            20_000,
        ),
    ] {
        assert!(
            reference
                .project(bad, now, &cfg, V3::zeros(), true)
                .is_none()
        );
    }
    assert!(
        reference
            .project(fix(30_000), 30_000, &cfg, V3::zeros(), false)
            .is_some()
    );
    assert!(
        reference
            .project(
                fix(40_000),
                40_000,
                &Config {
                    gps_enabled: false,
                    ..cfg
                },
                V3::zeros(),
                false
            )
            .is_none()
    );
}

#[test]
fn gps_week_and_longitude_wrap_do_not_jump_or_reset_origin() {
    let cfg = config();
    let mut reference = GpsReference::default();
    let start = GpsFix {
        time_of_week_ms: WEEK_MS - 100,
        longitude_deg: 179.99999,
        ..fix(10_000)
    };
    reference
        .project(start, 10_000, &cfg, V3::zeros(), true)
        .unwrap();
    let next = GpsFix {
        time_of_week_ms: 100,
        longitude_deg: -179.99999,
        ..fix(210_000)
    };
    let result = reference
        .project(next, 210_000, &cfg, V3::zeros(), false)
        .unwrap();
    assert!((result.position.position[1] + 2.22648).abs() < 0.001);
}
