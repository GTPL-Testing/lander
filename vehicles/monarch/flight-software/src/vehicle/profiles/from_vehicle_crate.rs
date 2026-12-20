//! Profiles built from the repository's single source of vehicle parameters, the `vehicle` crate
//! (`vehicles/monarch/vehicle.toml`, `vehicles/monoprop/vehicle.toml`). Edit those files, not numbers here.

use nalgebra::{Matrix3, Vector3};

use super::super::{
    ComponentGeometry, DryWetInertia, EngineParameters, MassComponent, PropellantFeed, TvcParameters,
    VehicleParameters,
};
use crate::state::PropulsionParameters;

/// Per-control-update slew limits of the default TVC module. These are actuator tuning, not
/// vehicle properties, so they are not in the vehicle files.
pub const TVC_MAX_ANGLE_STEP_RAD: f64 = 2.0 * std::f64::consts::PI / 180.0;
pub const TVC_MAX_THRUST_STEP_N: f64 = 40.0;
/// Mission speed limits handed to guidance.
pub const ASCENT_MAX_VELOCITY_M_S: f64 = 50.0;
pub const DESCENT_MAX_VELOCITY_M_S: f64 = 15.0;

/// The full-scale hybrid lander (`vehicle::full_scale()`): the flight software's default.
pub fn full_scale() -> VehicleParameters {
    from_vehicle_params(&vehicle::full_scale())
}

/// One aggregate "vehicle" mass component (so the FSM's aggregate-mass path keeps working), with
/// inertia interpolated between the dry and wet values by the remaining propellant, one engine,
/// and the vehicle's gimbal limit and lever arms.
pub fn from_vehicle_params(params: &vehicle::VehicleParams) -> VehicleParameters {
    let propellant = params.mass.propellant_kg();
    let mut component = MassComponent::new("vehicle", params.mass.dry_kg, propellant);
    let dry = params.mass.inertia_dry_kg_m2.map(diagonal);
    let wet = params.mass.inertia_wet_kg_m2.map(diagonal);
    match (dry, wet) {
        (Some(dry), Some(wet)) if propellant > 0.0 => {
            component.geometry = Some(ComponentGeometry::DryWet(DryWetInertia {
                full_contents_mass_kg: propellant,
                dry_inertia_kg_m2: dry,
                wet_inertia_kg_m2: wet,
            }));
        }
        (_, Some(inertia)) | (Some(inertia), None) => component.inertia_kg_m2 = inertia,
        (None, None) => {}
    }
    component.refresh_geometry();

    // Electric propulsion has no Isp: no propellant is consumed (alpha = 0).
    let specific_impulse_s = params.propulsion.isp_s.unwrap_or(f64::INFINITY);
    let lever_arm_wet = params.tvc.lever_arm_wet_m.or(params.tvc.lever_arm_dry_m);
    let lever_arm_dry = params.tvc.lever_arm_dry_m.or(params.tvc.lever_arm_wet_m);
    VehicleParameters {
        mass_components: vec![component],
        engines: vec![EngineParameters {
            name: "main engine".into(),
            min_thrust_n: params.propulsion.min_thrust_n,
            max_thrust_n: params.propulsion.max_thrust_n,
            propulsion: PropulsionParameters { specific_impulse_s },
            feeds: vec![PropellantFeed::new("vehicle", 1.0)],
        }],
        tvc: TvcParameters {
            max_angle_rad: params.tvc.max_gimbal_rad(),
            max_angle_step_rad: TVC_MAX_ANGLE_STEP_RAD,
            max_thrust_step_n: TVC_MAX_THRUST_STEP_N,
            jog_max_thrust_n: params.propulsion.max_thrust_n,
            lever_arm_wet_m: lever_arm_wet,
            lever_arm_dry_m: lever_arm_dry,
        },
        ascent_max_velocity_m_s: ASCENT_MAX_VELOCITY_M_S,
        descent_max_velocity_m_s: DESCENT_MAX_VELOCITY_M_S,
    }
}

fn diagonal(d: [f64; 3]) -> Matrix3<f64> {
    Matrix3::from_diagonal(&Vector3::new(d[0], d[1], d[2]))
}
