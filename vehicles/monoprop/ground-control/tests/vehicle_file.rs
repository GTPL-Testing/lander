//! The monoprop's numbers are written in three places: `vehicles/monoprop/vehicle.toml` (the source),
//! `vehicles/monoprop/ground-control/ground.toml` and `vehicles/monoprop/firmware/flight-core/config/monoprop.toml` (the firmware
//! compiles its own copy). These tests fail if either copy drifts from the vehicle file.
use std::path::Path;

fn dir() -> &'static Path {
    Path::new(env!("CARGO_MANIFEST_DIR"))
}

#[test]
fn ground_toml_matches_the_vehicle_file() {
    let v = vehicle::monoprop();
    let g = ground_control::config::Config::load(&dir().join("ground.toml")).expect("ground.toml").vehicle;
    assert_eq!(g.mass_kg, v.mass.wet_kg, "mass_kg");
    assert_eq!(g.dry_mass_kg, v.mass.dry_kg, "dry_mass_kg");
    assert_eq!(g.min_thrust_n, v.propulsion.min_thrust_n, "min_thrust_n");
    assert_eq!(g.max_thrust_n, v.propulsion.max_thrust_n, "max_thrust_n");
    assert_eq!(g.gimbal_limit_deg, v.tvc.max_gimbal_deg, "gimbal_limit_deg");
}

#[test]
fn firmware_config_matches_the_vehicle_file() {
    let v = vehicle::monoprop();
    let path = dir().join("../firmware/flight-core/config/monoprop.toml");
    let fw: toml::Value = toml::from_str(&std::fs::read_to_string(&path).expect("firmware config")).expect("toml");
    let get = |k: &str| {
        fw.get("vehicle").and_then(|t| t.get(k)).and_then(|x| x.as_float()).unwrap_or_else(|| panic!("{k} missing from {}", path.display()))
    };
    assert_eq!(get("mass_kg"), v.mass.wet_kg, "mass_kg");
    assert_eq!(get("dry_mass_kg"), v.mass.dry_kg, "dry_mass_kg");
    let rate = fw["actuator"]["max_thrust_rate_per_s"].as_float().expect("max_thrust_rate_per_s");
    let ground = ground_control::config::Config::load(&dir().join("ground.toml")).expect("ground.toml").vehicle;
    assert_eq!(ground.max_throttle_rate_per_s, rate, "throttle slew limit");
}
