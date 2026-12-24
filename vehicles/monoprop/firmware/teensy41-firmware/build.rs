//! Writes the gimbal linkage dimensions of ../../vehicle.toml to OUT_DIR/linkage.rs.
use std::{env, fs, path::Path};

fn main() -> Result<(), String> {
    let path = "../../vehicle.toml";
    println!("cargo:rerun-if-changed={path}");
    println!("cargo:rerun-if-changed=build.rs");
    let text = fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
    let file: toml::Table = text.parse().map_err(|e| format!("{path}: {e}"))?;
    let axis = |name: &str| -> Result<[f64; 3], String> {
        let linkage = file
            .get("tvc")
            .and_then(|t| t.get("linkage"))
            .and_then(|l| l.get(name))
            .ok_or(format!("{path}: no tvc.linkage.{name}"))?;
        if linkage.get("kind").and_then(|k| k.as_str()) != Some("servo") {
            return Err(format!("{path}: tvc.linkage.{name} must be a servo"));
        }
        let mut lengths = [0.0; 3];
        for (length, key) in lengths
            .iter_mut()
            .zip(["gimbal_arm_mm", "horn_mm", "rod_mm"])
        {
            *length = linkage
                .get(key)
                .and_then(|v| v.as_float().or(v.as_integer().map(|i| i as f64)))
                .filter(|v| v.is_finite() && *v > 0.0)
                .ok_or(format!(
                    "{path}: tvc.linkage.{name}.{key} must be a length above zero"
                ))?;
        }
        Ok(lengths)
    };
    let ([arm, x_horn, x_rod], [y_arm, y_horn, y_rod]) = (axis("theta")?, axis("phi")?);
    if arm != y_arm {
        return Err(format!(
            "{path}: the firmware has one gimbal_arm_mm for both axes"
        ));
    }
    let out = format!(
        "pub const TVC_GIMBAL_ARM_LENGTH_MM: f32 = {arm:?};\n\
         pub const TVC_X_SERVO_HORN_LENGTH_MM: f32 = {x_horn:?};\n\
         pub const TVC_X_PUSHROD_LENGTH_MM: f32 = {x_rod:?};\n\
         pub const TVC_Y_SERVO_HORN_LENGTH_MM: f32 = {y_horn:?};\n\
         pub const TVC_Y_PUSHROD_LENGTH_MM: f32 = {y_rod:?};\n"
    );
    let dir = env::var("OUT_DIR").map_err(|e| format!("OUT_DIR: {e}"))?;
    fs::write(Path::new(&dir).join("linkage.rs"), out).map_err(|e| format!("linkage.rs: {e}"))
}
