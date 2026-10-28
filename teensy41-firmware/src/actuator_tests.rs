extern crate std;

use super::*;

#[test]
fn measured_linkages_preserve_pushrod_lengths_through_sweep() {
    let config = TvcServoConfig::default();
    assert_eq!(
        config.x_servo_horn_length_mm,
        crate::config::BOTTOM_TVC_SERVO_HORN_LENGTH_MM
    );
    assert_eq!(
        config.x_pushrod_length_mm,
        crate::config::BOTTOM_TVC_PUSHROD_LENGTH_MM
    );
    assert_eq!(
        config.y_servo_horn_length_mm,
        crate::config::TOP_TVC_SERVO_HORN_LENGTH_MM
    );
    assert_eq!(
        config.y_pushrod_length_mm,
        crate::config::TOP_TVC_PUSHROD_LENGTH_MM
    );
    let neutral = config.gimbal_deg_to_servo_deg(TvcAnglesDeg::zero());
    assert!(neutral.x_deg.abs() < 0.01);
    assert!(neutral.y_deg.abs() < 0.01);

    let mut previous = TvcAnglesDeg {
        x_deg: -90.0,
        y_deg: -90.0,
    };
    for step in -60..=60 {
        let gimbal_deg = step as f32 * 0.25;
        let angles = config.gimbal_deg_to_servo_deg(TvcAnglesDeg {
            x_deg: gimbal_deg,
            y_deg: gimbal_deg,
        });
        assert!(angles.x_deg > previous.x_deg);
        assert!(angles.y_deg > previous.y_deg);
        previous = angles;

        // Independently reconstruct the two ball-joint positions with host f64 trig.
        // Their separation must remain the measured rigid pushrod length.
        for (servo_deg, horn, rod) in [
            (
                angles.x_deg,
                config.x_servo_horn_length_mm,
                config.x_pushrod_length_mm,
            ),
            (
                angles.y_deg,
                config.y_servo_horn_length_mm,
                config.y_pushrod_length_mm,
            ),
        ] {
            let theta = (gimbal_deg as f64).to_radians();
            let alpha = (servo_deg as f64).to_radians();
            let arm = config.gimbal_arm_length_mm as f64;
            let horn = horn as f64;
            let rod = rod as f64;
            let dx = arm * theta.cos() - (arm - horn + horn * alpha.cos());
            let dy = arm * theta.sin() - (-rod + horn * alpha.sin());
            let actual_length = (dx * dx + dy * dy).sqrt();
            assert!(
                (actual_length - rod).abs() < 0.01,
                "gimbal={gimbal_deg}, servo={servo_deg}, rod={rod}, actual={actual_length}"
            );
        }
    }
    // Different measured lever ratios require visibly different horn travel.
    assert!((previous.x_deg - previous.y_deg).abs() > 2.0);
}

#[test]
fn each_horn_and_pushrod_dimension_affects_only_its_own_axis() {
    // Unequal lever arms make the finite pushrod-length effect large enough to
    // distinguish from the trigonometric approximation's rounding error.
    let config = TvcServoConfig {
        gimbal_arm_length_mm: 28.0,
        x_servo_horn_length_mm: 14.0,
        y_servo_horn_length_mm: 12.0,
        x_pushrod_length_mm: 55.0,
        y_pushrod_length_mm: 70.0,
        ..TvcServoConfig::default()
    };
    let demand = TvcAnglesDeg {
        x_deg: 15.0,
        y_deg: -15.0,
    };
    let baseline = config.gimbal_deg_to_servo_deg(demand);
    for changed in [
        TvcServoConfig {
            x_servo_horn_length_mm: 18.0,
            ..config
        },
        TvcServoConfig {
            x_pushrod_length_mm: 90.0,
            ..config
        },
    ] {
        let angles = changed.gimbal_deg_to_servo_deg(demand);
        assert!((angles.x_deg - baseline.x_deg).abs() > 0.001);
        assert_eq!(angles.y_deg, baseline.y_deg);
    }
    for changed in [
        TvcServoConfig {
            y_servo_horn_length_mm: 25.0,
            ..config
        },
        TvcServoConfig {
            y_pushrod_length_mm: 110.0,
            ..config
        },
    ] {
        let angles = changed.gimbal_deg_to_servo_deg(demand);
        assert_eq!(angles.x_deg, baseline.x_deg);
        assert!((angles.y_deg - baseline.y_deg).abs() > 0.001);
    }
}

#[test]
fn tvc_limits_and_nonfinite_inputs_are_handled_per_axis() {
    let config = TvcServoConfig::default();
    let limit = config.max_angle_deg;
    assert_eq!(
        config.gimbal_deg_to_servo_deg(TvcAnglesDeg {
            x_deg: 80.0,
            y_deg: -80.0
        }),
        config.gimbal_deg_to_servo_deg(TvcAnglesDeg {
            x_deg: limit,
            y_deg: -limit
        }),
    );
    let valid = config.gimbal_deg_to_servo_deg(TvcAnglesDeg {
        x_deg: 10.0,
        y_deg: -10.0,
    });
    for invalid in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let x_bad = config.gimbal_deg_to_servo_deg(TvcAnglesDeg {
            x_deg: invalid,
            y_deg: -10.0,
        });
        assert_eq!(x_bad.x_deg, 0.0);
        assert_eq!(x_bad.y_deg, valid.y_deg);
        let y_bad = config.gimbal_deg_to_servo_deg(TvcAnglesDeg {
            x_deg: 10.0,
            y_deg: invalid,
        });
        assert_eq!(y_bad.x_deg, valid.x_deg);
        assert_eq!(y_bad.y_deg, 0.0);
    }
    let limited = TvcServoConfig {
        max_servo_horn_deg: 5.0,
        ..config
    };
    assert_eq!(
        limited.gimbal_deg_to_servo_deg(TvcAnglesDeg {
            x_deg: limit,
            y_deg: -limit
        }),
        TvcAnglesDeg {
            x_deg: 5.0,
            y_deg: -5.0
        },
    );
}

#[test]
fn parallel_rod_approximation_uses_each_servos_horn_radius() {
    let config = TvcServoConfig {
        x_pushrod_length_mm: 0.0,
        y_pushrod_length_mm: 0.0,
        ..TvcServoConfig::default()
    };
    let angles = config.gimbal_deg_to_servo_deg(TvcAnglesDeg {
        x_deg: 15.0,
        y_deg: -15.0,
    });
    for (gimbal_deg, servo_deg, horn) in [
        (15.0_f64, angles.x_deg, config.x_servo_horn_length_mm),
        (-15.0_f64, angles.y_deg, config.y_servo_horn_length_mm),
    ] {
        let expected = ((config.gimbal_arm_length_mm as f64 / horn as f64)
            * gimbal_deg.to_radians().sin())
        .asin()
        .to_degrees();
        assert!((servo_deg as f64 - expected).abs() < 0.01);
    }
}
