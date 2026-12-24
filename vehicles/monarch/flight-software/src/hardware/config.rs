//! `vehicles/monarch/hardware.toml`: what is wired where, and the calibrations.
//!
//! Everything is optional. What the file leaves out is not driven, and the outputs a flight needs
//! block arming until they are there. A table that is present must be complete and make sense.

pub use actuation::{Curve, Linkage};
use serde::Deserialize;
use std::collections::BTreeMap;

/// Name of the environment variable with another file to read instead of the built-in one.
pub const PATH_VARIABLE: &str = "MONARCH_HARDWARE";

#[derive(Debug, Clone, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HardwareConfig {
    #[serde(default)]
    pub navigation: NavigationConfig,
    #[serde(default)]
    pub gimbal: GimbalConfig,
    pub throttle: Option<ThrottleConfig>,
    /// By P&ID tag ("RCS1", "OMV", ...).
    #[serde(default)]
    pub valves: BTreeMap<String, ValveConfig>,
}

#[derive(Debug, Clone, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NavigationConfig {
    /// Earth's field at the site: east, north, up [T].
    pub mag_field_enu_t: Option<[f64; 3]>,
    /// Surveyed heading of body +x, degrees clockwise from true north. Replaces the magnetometer
    /// in the alignment on the pad.
    pub known_heading_deg: Option<f64>,
    /// GPS antenna relative to the CoM, body axes [m].
    pub gps_antenna_offset_m: Option<[f64; 3]>,
    /// Rows of the rotation from the VN-300's axes into body axes.
    pub vn300_mounting: Option<[[f64; 3]; 3]>,
}

#[derive(Debug, Clone, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GimbalConfig {
    pub theta: Option<ServoConfig>,
    pub phi: Option<ServoConfig>,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ServoConfig {
    /// Device address of the PWM chip, such as "3280000.pwm".
    pub pwm: String,
    #[serde(default)]
    pub channel: u32,
    pub hz: f64,
    /// Measured points: [gimbal angle in degrees or valve opening in percent, pulse in microseconds].
    /// With a `linkage`: [actuator travel, pulse].
    pub pulse_us: Curve,
    /// Gimbal only. What sits between the actuator and the gimbal, for when the actuator is
    /// calibrated on its own. Travel is then degrees of horn (servo) or millimetres (linear).
    pub linkage: Option<Linkage>,
    /// The actuator sits on the side that a positive gimbal angle moves toward it.
    #[serde(default)]
    pub mirrored: bool,
}

impl ServoConfig {
    /// Where on the `pulse_us` axis a gimbal angle [deg] or valve opening [%] is.
    pub fn travel(&self, command: f64) -> f64 {
        let Some(linkage) = &self.linkage else { return command };
        let travel = linkage.travel(if self.mirrored { -command } else { command }.to_radians());
        match linkage {
            Linkage::Servo(_) => travel.to_degrees(),
            Linkage::Linear(_) => travel,
        }
    }

    /// Largest change of the command for one microsecond of pulse, up to `limit` either way.
    pub fn command_per_us(&self, limit: f64) -> f64 {
        const STEPS: i32 = 100;
        let pulse = |i: i32| self.pulse_us.at(self.travel(limit * i as f64 / STEPS as f64));
        let least = (-STEPS..STEPS).map(|i| (pulse(i + 1) - pulse(i)).abs()).fold(f64::INFINITY, f64::min);
        limit / STEPS as f64 / least
    }

    fn check_gimbal(&self, max_gimbal_deg: f64) -> Result<(), String> {
        if let Some(linkage) = &self.linkage {
            linkage.check(max_gimbal_deg.to_radians())?;
        } else if self.mirrored {
            return Err("mirrored needs a linkage; without one, swap the pulses".to_string());
        }
        let (a, b) = (self.travel(-max_gimbal_deg), self.travel(max_gimbal_deg));
        if self.pulse_us.first()[0] > a.min(b) || self.pulse_us.last()[0] < a.max(b) {
            return Err(match self.linkage {
                None => format!("the calibration must cover -{max_gimbal_deg} to {max_gimbal_deg} deg"),
                Some(_) => format!("the calibration must cover the travel from {:.2} to {:.2} that the linkage needs for {max_gimbal_deg} deg", a.min(b), a.max(b)),
            });
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ThrottleConfig {
    /// Measured points: [thrust in newtons, valve opening in percent], from [0, 0] up.
    pub opening_percent: Curve,
    /// The servos that turn the valve together.
    pub servos: Vec<ServoConfig>,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ValveConfig {
    /// Such as "/dev/gpiochip0".
    pub chip: String,
    pub line: u32,
    pub open_when: Level,
    /// Where it goes at start-up, on abort and after landing.
    pub safe: ValvePosition,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Level {
    High,
    Low,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ValvePosition {
    Open,
    Closed,
}

impl HardwareConfig {
    /// The file named by `MONARCH_HARDWARE`, or the `hardware.toml` this program was built with.
    pub fn load(max_gimbal_deg: f64, max_thrust_n: f64) -> Result<Self, String> {
        let (name, text) = match std::env::var(PATH_VARIABLE) {
            Ok(path) if !path.trim().is_empty() => {
                let text = std::fs::read_to_string(path.trim()).map_err(|e| format!("{path}: {e}"))?;
                (path, text)
            }
            _ => ("hardware.toml".to_string(), include_str!("../../../hardware.toml").to_string()),
        };
        Self::parse(&text, max_gimbal_deg, max_thrust_n).map_err(|e| format!("{name}: {e}"))
    }

    pub fn parse(text: &str, max_gimbal_deg: f64, max_thrust_n: f64) -> Result<Self, String> {
        let config: Self = toml::from_str(text).map_err(|e| e.to_string())?;
        config.check(max_gimbal_deg, max_thrust_n)?;
        Ok(config)
    }

    fn check(&self, max_gimbal_deg: f64, max_thrust_n: f64) -> Result<(), String> {
        let gimbal = [("gimbal.theta", &self.gimbal.theta), ("gimbal.phi", &self.gimbal.phi)];
        for (name, servo) in gimbal.iter().filter_map(|(n, s)| s.as_ref().map(|s| (n, s))) {
            servo.check_gimbal(max_gimbal_deg).map_err(|e| format!("{name}: {e}"))?;
        }
        if let Some(throttle) = &self.throttle {
            if throttle.servos.is_empty() {
                return Err("throttle: no servos".to_string());
            }
            throttle.opening_percent.check_throttle(max_thrust_n).map_err(|e| format!("throttle: {e}"))?;
            for servo in &throttle.servos {
                if servo.linkage.is_some() || servo.mirrored {
                    return Err("throttle: a linkage is for the gimbal; calibrate the pulse against the opening".to_string());
                }
                if servo.pulse_us.first()[0] != 0.0 || servo.pulse_us.last()[0] < throttle.opening_percent.last()[1] {
                    return Err("throttle: a servo's calibration must start at 0 % and cover the opening used".to_string());
                }
            }
        }
        let servos = || gimbal.iter().filter_map(|(_, s)| s.as_ref()).chain(self.throttle.iter().flat_map(|t| &t.servos));
        let mut used = std::collections::BTreeSet::new();
        for servo in servos() {
            let name = format!("{} channel {}", servo.pwm, servo.channel);
            let pulses = [servo.pulse_us.first()[1], servo.pulse_us.last()[1]];
            if !(servo.hz >= 1.0 && servo.hz <= 1000.0 && pulses.iter().all(|p| *p > 0.0 && *p < 1e6 / servo.hz)) {
                return Err(format!("{name}: the pulses do not fit {} Hz", servo.hz));
            }
            if !used.insert(name.clone()) {
                return Err(format!("{name} is used twice"));
            }
        }
        for (tag, valve) in &self.valves {
            if tag == "MTV" || !crate::telemetry::is_valve_tag(tag) {
                return Err(format!("valves.{tag}: not an on/off valve of the P&ID"));
            }
            if !used.insert(format!("{} line {}", valve.chip, valve.line)) {
                return Err(format!("{} line {} is used twice", valve.chip, valve.line));
            }
        }
        for tag in ["RCS1", "RCS2"] {
            if self.valves.get(tag).is_some_and(|v| v.safe == ValvePosition::Open) {
                return Err(format!("valves.{tag}: a roll thruster's safe position is closed"));
            }
        }
        if let Some(m) = self.navigation.vn300_mounting {
            let m = nalgebra::Matrix3::from_fn(|r, c| m[r][c]);
            if !((m * m.transpose() - nalgebra::Matrix3::identity()).norm() < 1e-3 && m.determinant() > 0.0) {
                return Err("navigation.vn300_mounting is not a rotation".to_string());
            }
        }
        let numbers = self.navigation.mag_field_enu_t.into_iter().chain(self.navigation.gps_antenna_offset_m).flatten();
        if !numbers.chain(self.navigation.known_heading_deg).all(f64::is_finite) {
            return Err("navigation: not a number".to_string());
        }
        if self.navigation.mag_field_enu_t.is_some_and(|f| !(2e-5..7e-5).contains(&nalgebra::Vector3::from(f).norm())) {
            return Err("navigation.mag_field_enu_t is not an Earth field in tesla (20 to 70 uT)".to_string());
        }
        Ok(())
    }
}
