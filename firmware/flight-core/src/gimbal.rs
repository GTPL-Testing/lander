//! Shared polar limit in the two gimbal-angle command coordinates.
//! Units may be degrees or radians, but must match the radius/step arguments.
//! This is an angular command disk, not a calibrated 3D linkage model.

/// Project onto a disk about zero, preserving azimuth. Avoid overflow for even
/// f32::MAX inputs by normalizing before taking the vector length.
pub fn limit_radius(angles: [f32; 2], radius: f32) -> [f32; 2] {
    if !radius.is_finite() || radius <= 0.0 {
        return [0.0; 2];
    }
    let [x, y] = angles.map(|v| if v.is_finite() { v } else { 0.0 });
    let scale = x.abs().max(y.abs());
    if scale == 0.0 {
        return [0.0; 2];
    }
    let normalized = [x / scale, y / scale];
    let length = libm::sqrtf(normalized[0] * normalized[0] + normalized[1] * normalized[1]);
    let allowed_scale = radius / length;
    if scale <= allowed_scale {
        [x, y]
    } else {
        // Tiny inward margin covers f32 rounding at the boundary.
        let bounded = allowed_scale * (1.0 - 2.0 * f32::EPSILON);
        [normalized[0] * bounded, normalized[1] * bounded]
    }
}

/// Slew along a straight segment in the command disk, with a radial step limit.
/// An invalid/out-of-range previous state is projected first, prioritizing limits.
pub fn step_towards(current: [f32; 2], target: [f32; 2], radius: f32, max_step: f32) -> [f32; 2] {
    let current = limit_radius(current, radius);
    let target = limit_radius(target, radius);
    let delta = limit_radius([target[0] - current[0], target[1] - current[1]], max_step);
    limit_radius([current[0] + delta[0], current[1] + delta[1]], radius)
}

/// Boundary point for the bench circle. Phase is in radians; radius sets units.
pub fn circle_point(radius: f32, phase: f32) -> [f32; 2] {
    if !phase.is_finite() {
        return [0.0; 2];
    }
    limit_radius(
        [radius * libm::cosf(phase), radius * libm::sinf(phase)],
        radius,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn norm(v: [f32; 2]) -> f64 {
        let [x, y] = v.map(|v| v as f64);
        libm::sqrt(x * x + y * y)
    }

    #[test]
    fn projection_preserves_azimuth_and_handles_extremes() {
        for [x, y] in [
            [15.0, 15.0],
            [80.0, -40.0],
            [-20.0, 60.0],
            [-90.0, -90.0],
            [f32::MAX, f32::MAX],
        ] {
            let out = limit_radius([x, y], 15.0);
            assert!(norm(out) <= 15.0);
            assert!((norm(out) - 15.0).abs() < 0.00001);
            assert!((out[0] / out[1] - x / y).abs() < 0.00001);
        }
        assert_eq!(limit_radius([15.0, 0.0], 15.0), [15.0, 0.0]);
        assert_eq!(limit_radius([3.0, 4.0], 15.0), [3.0, 4.0]);
        assert_eq!(limit_radius([f32::NAN, 4.0], 15.0), [0.0, 4.0]);
        for radius in [0.0, -1.0, f32::NAN, f32::INFINITY] {
            assert_eq!(limit_radius([2.0, 3.0], radius), [0.0; 2]);
        }
    }

    #[test]
    fn full_circle_stays_on_radius_and_is_continuous() {
        let mut previous = circle_point(15.0, 0.0);
        for step in 1..=500 {
            let phase = core::f32::consts::TAU * step as f32 / 500.0;
            let point = circle_point(15.0, phase);
            assert!((norm(point) - 15.0).abs() < 0.00001);
            assert!(norm(point) <= 15.000001);
            assert!(norm([point[0] - previous[0], point[1] - previous[1]]) < 0.19);
            previous = point;
        }
        assert!((previous[0] - 15.0).abs() < 0.00001 && previous[1].abs() < 0.00001);
    }

    #[test]
    fn slew_never_cuts_outside_disk_or_exceeds_radial_step() {
        let mut current = [15.0, 0.0];
        for target in [[0.0, 15.0], [-100.0, -100.0], [100.0, 100.0], [0.0, 0.0]] {
            for _ in 0..100 {
                let next = step_towards(current, target, 15.0, 0.5);
                assert!(norm(next) <= 15.000001);
                assert!(norm([next[0] - current[0], next[1] - current[1]]) <= 0.50001);
                current = next;
            }
        }
        assert_eq!(
            step_towards([3.0, 4.0], [10.0, 10.0], 15.0, 0.0),
            [3.0, 4.0]
        );
    }
}
