extern crate std;

use super::*;

#[test]
fn esc_running_floor_preserves_stop_and_existing_percentage_scale() {
    let config = EscPwmConfig::default();
    for stopped in [0.0, -0.1, f32::NAN, f32::INFINITY] {
        assert_eq!(pulse_from_norm(config, stopped), 1000);
    }
    for low in [0.001, 0.02, 0.05, 0.10, 0.15] {
        assert_eq!(pulse_from_norm(config, low), 1150);
    }
    assert_eq!(pulse_from_norm(config, 0.175), 1175);
    assert_eq!(pulse_from_norm(config, 0.20), 1200);
    assert_eq!(pulse_from_norm(config, 1.0), 2000);
    assert_eq!(pulse_from_norm(config, 1.5), 2000);
}

/// Independent forward geometry: solve for gimbal angle from a horn angle by
/// preserving rod length. Uses host f64 trig, not the firmware's inverse solver.
fn forward_angle(horn_deg: f64, arm: f64, horn: f64, rod: f64) -> f64 {
    let alpha = horn_deg.to_radians();
    let servo_x = arm - horn + horn * alpha.cos();
    let servo_y = -rod + horn * alpha.sin();
    let residual = |theta_deg: f64| {
        let theta = theta_deg.to_radians();
        (arm * theta.cos() - servo_x).hypot(arm * theta.sin() - servo_y) - rod
    };
    // Bracket the continuous neutral assembly branch over the tested +/-15 deg.
    let (mut low, mut high) = (-20.0, 20.0);
    assert!(residual(low) < 0.0 && residual(high) > 0.0);
    for _ in 0..60 {
        let mid = (low + high) * 0.5;
        if residual(mid) > 0.0 {
            high = mid;
        } else {
            low = mid;
        }
    }
    (low + high) * 0.5
}

#[test]
fn tvc_inverse_matches_independent_forward_geometry_and_trimmed_pwm() {
    let config = TvcServoConfig::default();
    let zero = config.neutral_pulses();
    assert_eq!(config.gimbal_deg_to_pulses(TvcAnglesDeg::zero()), zero);
    let (mut max_math_error, mut max_pwm_error) = (0.0_f64, 0.0_f64);
    for step in -1500..=1500 {
        let requested = step as f32 / 100.0;
        // Each axis independently spans +/-15; their diagonal must now be limited.
        let x = TvcAnglesDeg {
            x_deg: requested,
            y_deg: 0.0,
        };
        let y = TvcAnglesDeg {
            x_deg: 0.0,
            y_deg: requested,
        };
        let horn_angles = TvcAnglesDeg {
            x_deg: config.gimbal_deg_to_servo_deg(x).x_deg,
            y_deg: config.gimbal_deg_to_servo_deg(y).y_deg,
        };
        let pulses = TvcPulsePair {
            x_us: config.gimbal_deg_to_pulses(x).x_us,
            y_us: config.gimbal_deg_to_pulses(y).y_us,
        };
        for (alpha, pulse, neutral, inverted, horn, rod) in [
            (
                horn_angles.x_deg,
                pulses.x_us,
                zero.x_us,
                config.x_inverted,
                config.x_servo_horn_length_mm,
                config.x_pushrod_length_mm,
            ),
            (
                horn_angles.y_deg,
                pulses.y_us,
                zero.y_us,
                config.y_inverted,
                config.y_servo_horn_length_mm,
                config.y_pushrod_length_mm,
            ),
        ] {
            let forward = |a| {
                forward_angle(
                    a,
                    config.gimbal_arm_length_mm as f64,
                    horn as f64,
                    rod as f64,
                )
            };
            let math_error = (forward(alpha as f64) - requested as f64).abs();
            max_math_error = max_math_error.max(math_error);
            let direction = if inverted { -1.0 } else { 1.0 };
            let rounded_alpha =
                direction * (pulse as f64 - neutral as f64) / config.us_per_deg as f64;
            let pwm_error = (forward(rounded_alpha) - requested as f64).abs();
            max_pwm_error = max_pwm_error.max(pwm_error);
            assert!(
                math_error < 0.01,
                "math error={math_error}, demand={requested}"
            );
            assert!(
                pwm_error < 0.08,
                "PWM error={pwm_error}, demand={requested}"
            );
        }
    }
    std::println!(
        "TVC +/-15 deg (0.01 deg steps): max geometry error={max_math_error:.6} deg; max integer-us error={max_pwm_error:.6} deg"
    );
}

#[test]
fn tvc_direction_reversal_keeps_calibrated_zero_and_pulse_limits() {
    let config = TvcServoConfig::default();
    let reversed = TvcServoConfig {
        x_inverted: !config.x_inverted,
        y_inverted: !config.y_inverted,
        ..config
    };
    let zero = config.neutral_pulses();
    assert_eq!(reversed.gimbal_deg_to_pulses(TvcAnglesDeg::zero()), zero);
    let demand = TvcAnglesDeg {
        x_deg: 5.0,
        y_deg: -5.0,
    };
    let normal = config.gimbal_deg_to_pulses(demand);
    let flipped = reversed.gimbal_deg_to_pulses(demand);
    assert_eq!(normal.x_us + flipped.x_us, 2 * zero.x_us);
    assert_eq!(normal.y_us + flipped.y_us, 2 * zero.y_us);
    let narrow = TvcServoConfig {
        min_pulse_us: 1440,
        max_pulse_us: 1470,
        ..config
    };
    let clipped = narrow.gimbal_deg_to_pulses(TvcAnglesDeg {
        x_deg: 15.0,
        y_deg: -15.0,
    });
    assert_eq!(
        clipped,
        TvcPulsePair {
            x_us: 1470,
            y_us: 1440
        }
    );
}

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
        let angles = TvcAnglesDeg {
            x_deg: config
                .gimbal_deg_to_servo_deg(TvcAnglesDeg {
                    x_deg: gimbal_deg,
                    y_deg: 0.0,
                })
                .x_deg,
            y_deg: config
                .gimbal_deg_to_servo_deg(TvcAnglesDeg {
                    x_deg: 0.0,
                    y_deg: gimbal_deg,
                })
                .y_deg,
        };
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
    let demand = config.limit_angles(TvcAnglesDeg {
        x_deg: 15.0,
        y_deg: -15.0,
    });
    let angles = config.gimbal_deg_to_servo_deg(demand);
    for (gimbal_deg, servo_deg, horn) in [
        (
            demand.x_deg as f64,
            angles.x_deg,
            config.x_servo_horn_length_mm,
        ),
        (
            demand.y_deg as f64,
            angles.y_deg,
            config.y_servo_horn_length_mm,
        ),
    ] {
        let expected = ((config.gimbal_arm_length_mm as f64 / horn as f64)
            * gimbal_deg.to_radians().sin())
        .asin()
        .to_degrees();
        assert!((servo_deg as f64 - expected).abs() < 0.01);
    }
}

#[test]
fn polar_limit_is_applied_before_linkage_and_saved_trims() {
    let config = TvcServoConfig::default();
    let demand = TvcAnglesDeg {
        x_deg: 15.0,
        y_deg: 15.0,
    };
    let limited = config.limit_angles(demand);
    let expected = 15.0_f32 / 2.0_f32.sqrt();
    assert!((limited.x_deg - expected).abs() < 0.00001);
    assert!((limited.y_deg - expected).abs() < 0.00001);
    assert_eq!(
        config.gimbal_deg_to_pulses(demand),
        config.gimbal_deg_to_pulses(limited)
    );
    assert_eq!(
        config.gimbal_deg_to_pulses(TvcAnglesDeg::zero()),
        config.neutral_pulses()
    );
    // Physical geometry oracle verifies both coordinates for every circle sample.
    for step in 0..=500 {
        let [x_deg, y_deg] = monoprop_flight_core::gimbal::circle_point(
            15.0,
            core::f32::consts::TAU * step as f32 / 500.0,
        );
        let angles = TvcAnglesDeg { x_deg, y_deg };
        let horn = config.gimbal_deg_to_servo_deg(angles);
        let actual_x = forward_angle(horn.x_deg as f64, 42.8, 55.2, 55.8);
        let actual_y = forward_angle(horn.y_deg as f64, 42.8, 43.1, 73.1);
        assert!((actual_x - x_deg as f64).abs() < 0.01);
        assert!((actual_y - y_deg as f64).abs() < 0.01);
    }
}
