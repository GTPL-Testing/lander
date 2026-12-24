//! One gimbal axis and the actuator that tilts it, in the plane the axis turns in.
//!
//! The actuator pushes on a ball joint `gimbal_arm_mm` from the pivot. At neutral (gimbal at 0) the
//! arm is square to the rod or linear actuator, and a servo's horn is parallel to the arm. Positive
//! gimbal angles are the ones that lengthen a linear actuator and that turn a horn the same way as
//! the gimbal; an actuator on the other side of the engine sees the opposite sign.
//!
//! The two axes are treated separately. How tilting one moves the other's ball joint is not modelled.

use core::f64::consts::FRAC_PI_2;
use libm::{acos, asin, atan2, cos, hypot, sin, sqrt};

/// A servo horn and a rigid pushrod (a planar four-bar linkage).
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "config", derive(serde::Deserialize), serde(deny_unknown_fields))]
pub struct ServoLinkage {
    /// Gimbal pivot to the pushrod's ball joint.
    pub gimbal_arm_mm: f64,
    /// Servo shaft to the pushrod's ball joint.
    pub horn_mm: f64,
    /// Between the pushrod's ball joints. None: long enough to stay parallel to itself.
    #[cfg_attr(feature = "config", serde(default))]
    pub rod_mm: Option<f64>,
}

/// A linear actuator between the frame and the gimbal.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "config", derive(serde::Deserialize), serde(deny_unknown_fields))]
pub struct LinearLinkage {
    /// Gimbal pivot to the actuator's ball joint.
    pub gimbal_arm_mm: f64,
    /// Between the actuator's ball joints with the gimbal at 0. None: long enough to stay parallel to itself.
    #[cfg_attr(feature = "config", serde(default))]
    pub neutral_length_mm: Option<f64>,
}

/// Travel is measured from neutral: the horn's angle in radians for a servo, millimetres of
/// extension for a linear actuator.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "config", derive(serde::Deserialize), serde(tag = "kind", rename_all = "lowercase"))]
pub enum Linkage {
    Servo(ServoLinkage),
    Linear(LinearLinkage),
}

fn unit(x: f64) -> f64 {
    x.clamp(-1.0, 1.0)
}

/// Two arms, `from` and `to`, joined by `rod`, all square or parallel at neutral: how far `to` turns
/// when `from` turns by `angle`. The rod leaves `from`'s side toward `side` (+1 or -1).
fn four_bar(from: f64, to: f64, rod: f64, angle: f64, side: f64) -> f64 {
    let dx = from * cos(angle) - (from - to);
    let dy = side * from * sin(angle) + rod;
    let d2 = dx * dx + dy * dy;
    let d = sqrt(d2);
    if d == 0.0 {
        return 0.0;
    }
    // Triangle of `to`, the rod and the line from `to`'s pivot to `from`'s joint.
    side * (atan2(dy, dx) - acos(unit((to * to + d2 - rod * rod) / (2.0 * to * d))))
}

impl ServoLinkage {
    /// Horn angle [rad] for a gimbal angle [rad]. Beyond the linkage's reach: the nearest it gets.
    pub fn horn_rad(&self, gimbal_rad: f64) -> f64 {
        match self.rod_mm {
            Some(rod) => four_bar(self.gimbal_arm_mm, self.horn_mm, rod, gimbal_rad, 1.0),
            None => asin(unit(self.gimbal_arm_mm / self.horn_mm * sin(gimbal_rad))),
        }
    }

    /// Gimbal angle [rad] for a horn angle [rad].
    pub fn gimbal_rad(&self, horn_rad: f64) -> f64 {
        match self.rod_mm {
            // Seen from the servo, the rod runs the other way.
            Some(rod) => four_bar(self.horn_mm, self.gimbal_arm_mm, rod, horn_rad, -1.0),
            None => asin(unit(self.horn_mm / self.gimbal_arm_mm * sin(horn_rad))),
        }
    }
}

impl LinearLinkage {
    /// Extension [mm] for a gimbal angle [rad].
    pub fn extension_mm(&self, gimbal_rad: f64) -> f64 {
        let r = self.gimbal_arm_mm;
        match self.neutral_length_mm {
            Some(l) => hypot(r * (cos(gimbal_rad) - 1.0), l + r * sin(gimbal_rad)) - l,
            None => r * sin(gimbal_rad),
        }
    }

    /// Gimbal angle [rad] for an extension [mm]. Beyond the linkage's reach: the nearest it gets.
    pub fn gimbal_rad(&self, extension_mm: f64) -> f64 {
        let r = self.gimbal_arm_mm;
        match self.neutral_length_mm {
            Some(l) => {
                // Triangle of the pivot, the ball joint and the actuator's fixed end.
                let (length, d2) = (l + extension_mm, r * r + l * l);
                acos(unit((r * r + d2 - length * length) / (2.0 * r * sqrt(d2)))) - atan2(l, r)
            }
            None => asin(unit(extension_mm / r)),
        }
    }
}

impl Linkage {
    pub fn travel(&self, gimbal_rad: f64) -> f64 {
        match self {
            Self::Servo(l) => l.horn_rad(gimbal_rad),
            Self::Linear(l) => l.extension_mm(gimbal_rad),
        }
    }

    pub fn gimbal_rad(&self, travel: f64) -> f64 {
        match self {
            Self::Servo(l) => l.gimbal_rad(travel),
            Self::Linear(l) => l.gimbal_rad(travel),
        }
    }

    /// Travel for a small gimbal angle, per radian, about `gimbal_rad`.
    pub fn travel_per_rad(&self, gimbal_rad: f64) -> f64 {
        const H: f64 = 1e-5;
        (self.travel(gimbal_rad + H) - self.travel(gimbal_rad - H)) / (2.0 * H)
    }

    /// Where the gimbal gets from `gimbal_rad` toward `target_rad` with at most `max_travel` of the actuator.
    pub fn step_toward(&self, gimbal_rad: f64, target_rad: f64, max_travel: f64) -> f64 {
        let from = self.travel(gimbal_rad);
        let to = self.travel(target_rad) - from;
        if to.abs() <= max_travel {
            return target_rad;
        }
        self.gimbal_rad(from + max_travel.copysign(to))
    }

    /// Why these dimensions cannot tilt the gimbal by `limit_rad` both ways.
    pub fn check(&self, limit_rad: f64) -> Result<(), &'static str> {
        let (arm, other, length) = match self {
            Self::Servo(l) => (l.gimbal_arm_mm, l.horn_mm, l.rod_mm),
            Self::Linear(l) => (l.gimbal_arm_mm, 1.0, l.neutral_length_mm),
        };
        if ![arm, other, length.unwrap_or(1.0)].iter().all(|v| v.is_finite() && *v > 0.0) {
            return Err("linkage lengths must be above zero");
        }
        if !(limit_rad > 0.0 && limit_rad < FRAC_PI_2) {
            return Err("the gimbal limit must be between 0 and 90 deg");
        }
        const STEPS: i32 = 50;
        let mut last = f64::NEG_INFINITY;
        for i in -STEPS..=STEPS {
            let angle = limit_rad * i as f64 / STEPS as f64;
            let travel = self.travel(angle);
            // Past a dead centre the travel turns around, or stops at the nearest it can get.
            if !(travel > last && (self.gimbal_rad(travel) - angle).abs() < 1e-6) {
                return Err("the linkage does not reach the gimbal limit");
            }
            last = travel;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn deg(x: f64) -> f64 {
        x.to_radians()
    }

    const SERVOS: [ServoLinkage; 4] = [
        ServoLinkage { gimbal_arm_mm: 40.0, horn_mm: 55.0, rod_mm: Some(56.0) },
        ServoLinkage { gimbal_arm_mm: 40.0, horn_mm: 43.0, rod_mm: Some(73.0) },
        ServoLinkage { gimbal_arm_mm: 60.0, horn_mm: 25.0, rod_mm: Some(200.0) },
        ServoLinkage { gimbal_arm_mm: 40.0, horn_mm: 55.0, rod_mm: None },
    ];

    #[test]
    fn neutral_is_zero_and_the_way_back_agrees() {
        let linear = [Some(150.0), Some(400.0), None].map(|l| Linkage::Linear(LinearLinkage { gimbal_arm_mm: 100.0, neutral_length_mm: l }));
        for linkage in SERVOS.map(Linkage::Servo).into_iter().chain(linear) {
            assert!(linkage.travel(0.0).abs() < 1e-12);
            linkage.check(deg(15.0)).unwrap();
            for i in -15..=15 {
                let angle = deg(i as f64);
                assert!((linkage.gimbal_rad(linkage.travel(angle)) - angle).abs() < 1e-9, "{linkage:?} at {i}");
            }
        }
    }

    #[test]
    fn the_pushrod_keeps_its_length() {
        for l in SERVOS {
            let Some(rod) = l.rod_mm else { continue };
            for i in -15..=15 {
                let (g, h) = (deg(i as f64), l.horn_rad(deg(i as f64)));
                let gimbal = (l.gimbal_arm_mm * g.cos(), l.gimbal_arm_mm * g.sin());
                let horn = (l.gimbal_arm_mm - l.horn_mm + l.horn_mm * h.cos(), -rod + l.horn_mm * h.sin());
                assert!(((gimbal.0 - horn.0).hypot(gimbal.1 - horn.1) - rod).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn a_step_is_limited_in_travel_and_ends_on_the_target() {
        for linkage in SERVOS.map(Linkage::Servo) {
            let max_travel = 0.05 * linkage.travel_per_rad(0.0);
            let first = linkage.step_toward(0.0, deg(-15.0), max_travel);
            assert!((linkage.travel(first) + max_travel).abs() < 1e-9 && (first + 0.05).abs() < 0.002, "{first}");
            let mut angle = first;
            for _ in 0..10 {
                angle = linkage.step_toward(angle, deg(-15.0), max_travel);
            }
            assert_eq!(angle, deg(-15.0));
        }
    }

    #[test]
    fn a_long_rod_or_actuator_is_a_parallel_one() {
        let servo = |rod_mm| ServoLinkage { gimbal_arm_mm: 40.0, horn_mm: 55.0, rod_mm };
        let linear = |neutral_length_mm| LinearLinkage { gimbal_arm_mm: 100.0, neutral_length_mm };
        for i in [-15.0, -4.0, 9.0, 15.0] {
            assert!((servo(Some(1e7)).horn_rad(deg(i)) - servo(None).horn_rad(deg(i))).abs() < 1e-5);
            assert!((linear(Some(1e7)).extension_mm(deg(i)) - linear(None).extension_mm(deg(i))).abs() < 1e-5);
        }
    }

    #[test]
    fn dimensions_that_cannot_reach_are_refused() {
        let servo = |arm, horn, rod| Linkage::Servo(ServoLinkage { gimbal_arm_mm: arm, horn_mm: horn, rod_mm: rod });
        for bad in [servo(100.0, 20.0, Some(80.0)), servo(100.0, 20.0, None), servo(0.0, 20.0, None), servo(40.0, f64::NAN, None), servo(40.0, 40.0, Some(0.0))] {
            assert!(bad.check(deg(15.0)).is_err(), "{bad:?}");
        }
        // It still answers, with a number.
        assert!(servo(100.0, 20.0, Some(80.0)).travel(deg(15.0)).is_finite());
        let short = Linkage::Linear(LinearLinkage { gimbal_arm_mm: -1.0, neutral_length_mm: None });
        assert!(short.check(deg(15.0)).is_err());
    }

    #[cfg(feature = "config")]
    #[test]
    fn reads_from_a_config_file() {
        let read = |text: &str| toml::from_str::<Linkage>(text);
        assert_eq!(read("kind = \"servo\"\ngimbal_arm_mm = 40\nhorn_mm = 55\nrod_mm = 56").unwrap(), Linkage::Servo(SERVOS[0]));
        assert_eq!(
            read("kind = \"linear\"\ngimbal_arm_mm = 100").unwrap(),
            Linkage::Linear(LinearLinkage { gimbal_arm_mm: 100.0, neutral_length_mm: None })
        );
        assert!(read("kind = \"linear\"\ngimbal_arm_mm = 100\nhorn_mm = 3").is_err());
    }
}
