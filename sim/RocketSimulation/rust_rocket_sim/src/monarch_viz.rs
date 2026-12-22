//! Rerun 3D model of Monarch, measured off the CAD render on the team site (its scale set by the
//! 0.127 m run tank radius): truss frame, run tank, four N2 bottles, gimbaled engine and four legs.
//! The shapes are logged once in the body frame; each step only moves two transforms.

use crate::rocket_dynamics::Rocket;
use nalgebra::{UnitQuaternion, Vector3};
use rerun::*;

const BODY: &str = "world/monarch";
const ENGINE: &str = "world/monarch/engine";

/// Heights above the feet [m].
const PIVOT: f32 = 0.745;
const TOP: f32 = 2.59;

const STEEL: Color = Color(rerun::datatypes::Rgba32(0x7C879CFF));
const ALUMINUM: Color = Color(rerun::datatypes::Rgba32(0xC4C8CEFF));
const CARBON: Color = Color(rerun::datatypes::Rgba32(0x2E3238FF));
const FLAME: Color = Color(rerun::datatypes::Rgba32(0xFFB347FF));

fn quat(q: &UnitQuaternion<f64>) -> Quaternion {
    Quaternion::from_xyzw([q.i as f32, q.j as f32, q.k as f32, q.w as f32])
}

fn around(radius: f32, z: f32, first_deg: f32) -> [[f32; 3]; 4] {
    [0.0_f32, 90.0, 180.0, 270.0].map(|d| {
        let a = (d + first_deg).to_radians();
        [radius * a.cos(), radius * a.sin(), z]
    })
}

pub fn log_model(rec: &RecordingStream, feet_z: f64) -> RecordingStreamResult<()> {
    let up = |h: f32| h + feet_z as f32;
    rec.log_static("world/pad", &Boxes3D::from_centers_and_half_sizes([(0.0, 0.0, -0.05)], [(4.0, 4.0, 0.05)])
        .with_colors([Color::from_rgb(70, 74, 82)]).with_fill_mode(FillMode::Solid))?;

    let mut frame: Vec<Vec<[f32; 3]>> = Vec::new();
    let (bottom, top) = (around(0.177, up(0.77), 45.0), around(0.177, up(TOP), 45.0));
    for i in 0..4 {
        frame.push(vec![bottom[i], top[i]]);
    }
    for h in [0.77, 1.165, 1.587, 2.0, TOP] {
        let ring = around(0.177, up(h), 45.0);
        frame.push(ring.into_iter().chain([ring[0]]).collect());
    }
    let (hips, feet, knees) = (around(0.13, up(1.09), 45.0), around(0.67, up(0.0), 45.0), around(0.61, up(0.11), 45.0));
    for i in 0..4 {
        frame.push(vec![hips[i], feet[i]]);
        frame.push(vec![bottom[(i + 1) % 4], knees[i], bottom[(i + 3) % 4]]);
    }
    rec.log_static(format!("{BODY}/frame"), &LineStrips3D::new(frame).with_colors([STEEL]).with_radii([0.011]))?;
    rec.log_static(format!("{BODY}/run_tank"), &Cylinders3D::from_lengths_and_radii([0.80], [0.127])
        .with_centers([[0.0, 0.0, up(1.57)]]).with_colors([ALUMINUM]).with_fill_mode(FillMode::Solid))?;
    rec.log_static(format!("{BODY}/n2_bottles"), &Capsules3D::from_lengths_and_radii([0.38; 4], [0.078; 4])
        .with_translations(around(0.265, up(1.54), 0.0))
        .with_colors([CARBON]).with_fill_mode(FillMode::Solid))?;
    rec.log_static(format!("{BODY}/avionics"), &Boxes3D::from_centers_and_half_sizes([[0.0, 0.0, up(2.47)]], [[0.115, 0.115, 0.10]])
        .with_colors([CARBON]).with_fill_mode(FillMode::Solid))?;

    // The engine hangs below the gimbal pivot
    rec.log_static(format!("{ENGINE}/chamber"), &Cylinders3D::from_lengths_and_radii([0.205, 0.02, 0.02, 0.08], [0.097, 0.116, 0.116, 0.045])
        .with_centers([[0.0, 0.0, -0.237], [0.0, 0.0, -0.135], [0.0, 0.0, -0.34], [0.0, 0.0, -0.39]])
        .with_colors([ALUMINUM]).with_fill_mode(FillMode::Solid))?;
    Ok(())
}

pub fn log_state(rec: &RecordingStream, rocket: &Rocket) -> RecordingStreamResult<()> {
    let p = rocket.position.map(|v| v as f32);
    rec.log(BODY, &Transform3D::from_translation_rotation([p.x, p.y, p.z], quat(&rocket.attitude)))?;

    let thrust_body = rocket.debug_info.thrusts.last().copied().unwrap_or_else(Vector3::zeros);
    let gimbal = UnitQuaternion::rotation_between(&Vector3::z(), &thrust_body).unwrap_or_else(UnitQuaternion::identity);
    let pivot = rocket.com_to_ground.z as f32 + PIVOT;
    rec.log(ENGINE, &Transform3D::from_translation_rotation([0.0, 0.0, pivot], quat(&gimbal)))?;
    // Plume length follows thrust: 1.2 m at 1000 N
    let length = 1.2e-3 * thrust_body.norm() as f32;
    rec.log(format!("{ENGINE}/plume"), &Arrows3D::from_vectors([[0.0, 0.0, -length]])
        .with_origins([[0.0, 0.0, -0.43]]).with_colors([FLAME]).with_radii([0.03]))?;
    Ok(())
}
