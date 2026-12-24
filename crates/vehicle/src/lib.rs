//! Vehicle parameters, one TOML file per vehicle, embedded at compile time.
//!
//! ```
//! let v = vehicle::full_scale();
//! assert!(v.mass.dry_kg < v.mass.wet_kg);
//! ```

pub use actuation::Linkage;
use serde::Deserialize;

const FULL_SCALE_TOML: &str = include_str!("../../../vehicles/monarch/vehicle.toml");
const MONOPROP_TOML: &str = include_str!("../../../vehicles/monoprop/vehicle.toml");

/// Parameters of one vehicle. SI units; angles in degrees only where a field name says `_deg`.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VehicleParams {
    pub name: String,
    pub description: String,
    pub mass: MassProperties,
    pub propulsion: Propulsion,
    pub tvc: Tvc,
    #[serde(default)]
    pub rcs: Option<Rcs>,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MassProperties {
    pub wet_kg: f64,
    pub dry_kg: f64,
    /// Principal inertia (Ixx, Iyy, Izz) about the CoM with full propellant, kg m^2.
    #[serde(default)]
    pub inertia_wet_kg_m2: Option<[f64; 3]>,
    /// Principal inertia (Ixx, Iyy, Izz) about the CoM with no propellant, kg m^2.
    #[serde(default)]
    pub inertia_dry_kg_m2: Option<[f64; 3]>,
}

impl MassProperties {
    pub fn propellant_kg(&self) -> f64 {
        self.wet_kg - self.dry_kg
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum PropulsionKind {
    Electric,
    Hybrid,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Propulsion {
    pub kind: PropulsionKind,
    pub min_thrust_n: f64,
    pub max_thrust_n: f64,
    /// Specific impulse, s. `None` for electric propulsion.
    #[serde(default)]
    pub isp_s: Option<f64>,
}

impl Propulsion {
    /// Mass flow per unit thrust, 1 / (g0 Isp), in kg/(N s). This is guidance's `alpha`.
    pub fn alpha(&self) -> Option<f64> {
        self.isp_s.map(|isp| 1.0 / (G0 * isp))
    }
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Tvc {
    pub max_gimbal_deg: f64,
    /// Gimbal point to CoM along the thrust axis with full propellant, m.
    #[serde(default)]
    pub lever_arm_wet_m: Option<f64>,
    /// Gimbal point to CoM along the thrust axis with no propellant, m.
    #[serde(default)]
    pub lever_arm_dry_m: Option<f64>,
    /// What tilts each axis.
    #[serde(default)]
    pub linkage: Option<GimbalLinkages>,
    /// Fastest the actuators move: mm/s for a linear actuator, deg/s of horn for a servo.
    #[serde(default)]
    pub actuator_speed: Option<f64>,
}

/// Theta turns the thrust toward body +x, phi toward body +y.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GimbalLinkages {
    pub theta: Linkage,
    pub phi: Linkage,
}

impl Tvc {
    pub fn max_gimbal_rad(&self) -> f64 {
        self.max_gimbal_deg.to_radians()
    }
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Rcs {
    pub thrust_per_thruster_n: f64,
    pub lever_arm_m: f64,
}

/// Standard gravity, m/s^2.
pub const G0: f64 = 9.80665;

impl VehicleParams {
    /// Parses a vehicle file. Use [`full_scale`] or [`monoprop`] for the built-in vehicles.
    pub fn from_toml(text: &str) -> Result<Self, toml::de::Error> {
        toml::from_str(text)
    }

    /// The ~80 kg full-scale hybrid lander (`vehicles/monarch/vehicle.toml`).
    pub fn full_scale() -> Self {
        Self::from_toml(FULL_SCALE_TOML).expect("vehicles/monarch/vehicle.toml is invalid")
    }

    /// The Test 1 electric prototype (`vehicles/monoprop/vehicle.toml`).
    pub fn monoprop() -> Self {
        Self::from_toml(MONOPROP_TOML).expect("vehicles/monoprop/vehicle.toml is invalid")
    }
}

/// Shorthand for [`VehicleParams::full_scale`].
pub fn full_scale() -> VehicleParams {
    VehicleParams::full_scale()
}

/// Shorthand for [`VehicleParams::monoprop`].
pub fn monoprop() -> VehicleParams {
    VehicleParams::monoprop()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn check_common(v: &VehicleParams) {
        assert!(v.mass.wet_kg > 0.0);
        assert!(v.mass.dry_kg > 0.0 && v.mass.dry_kg <= v.mass.wet_kg);
        assert!(v.propulsion.min_thrust_n >= 0.0);
        assert!(v.propulsion.min_thrust_n < v.propulsion.max_thrust_n);
        assert!(v.tvc.max_gimbal_deg > 0.0 && v.tvc.max_gimbal_deg < 90.0);
        let linkage = v.tvc.linkage.expect("both vehicles describe their linkages");
        linkage.theta.check(v.tvc.max_gimbal_rad()).unwrap();
        linkage.phi.check(v.tvc.max_gimbal_rad()).unwrap();
        // Both vehicles must be able to hover when wet.
        assert!(v.propulsion.max_thrust_n > v.mass.wet_kg * G0);
    }

    #[test]
    fn full_scale_parses() {
        let v = full_scale();
        assert_eq!(v.name, "full-scale");
        assert_eq!(v.propulsion.kind, PropulsionKind::Hybrid);
        check_common(&v);
        assert!(v.propulsion.isp_s.is_some());
        assert!(v.mass.inertia_wet_kg_m2.is_some() && v.mass.inertia_dry_kg_m2.is_some());
        assert!(v.tvc.lever_arm_wet_m.is_some() && v.tvc.lever_arm_dry_m.is_some());
        assert!(v.rcs.is_some());
        // 5.0 kg N2, 16.0 kg N2O and the 3.02 kg fuel grain
        assert!((v.mass.propellant_kg() - 24.02).abs() < 1e-9);
    }

    #[test]
    fn monoprop_parses() {
        let v = monoprop();
        assert_eq!(v.name, "monoprop");
        assert_eq!(v.propulsion.kind, PropulsionKind::Electric);
        check_common(&v);
        assert_eq!(v.propulsion.isp_s, None);
        assert_eq!(v.propulsion.alpha(), None);
        assert_eq!(v.mass.propellant_kg(), 0.0);
    }

    #[test]
    fn unknown_keys_are_rejected() {
        let text = MONOPROP_TOML.replace("[tvc]", "[tvc]\nmax_gimbal = 1.0");
        assert!(VehicleParams::from_toml(&text).is_err());
    }
}
