use rust_lossless::{LosslessSolver, TrajectoryResult};
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};

fn main() {
    let mut solver = base_solver();
    let solve_run = solver.solve();
    let Some(trajectory) = solve_run.trajectory else {
        eprintln!(
            "ZOH solve failed ({:?}): coarse={:?}, fine={:?}",
            solve_run.status,
            solve_run.coarse_metrics.last_status,
            solve_run.fine_metrics.last_status
        );
        std::process::exit(1);
    };

    println!("Time of flight: {:.3} s", trajectory.time_of_flight_s);
    println!("Final position: {:?}", trajectory.positions.last().unwrap());
    println!("Final velocity: {:?}", trajectory.velocities.last().unwrap());
    println!("Final mass: {:?}", trajectory.masses.last().unwrap());

    let generated_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("generated");
    std::fs::create_dir_all(&generated_dir).expect("Failed to create generated output directory");
    let trajectory_path = generated_dir.join("trajectory.csv");
    write_trajectory_to_csv(&trajectory_path, &trajectory).expect("Failed to write trajectory.csv");
    println!("Wrote {}", trajectory_path.display());
}

/// A short hop on the full-scale vehicle: lift off from the pad, land 5 m to the side.
/// Vehicle numbers come from `vehicles/monarch/vehicle.toml`.
fn base_solver() -> LosslessSolver {
    let vehicle = vehicle::VehicleParams::full_scale();
    LosslessSolver {
        landing_point: [0.0, 5.0, 0.0],
        initial_position: [0.0, 0.0, 0.0],
        initial_velocity: [0.0, 0.0, 0.0],
        use_bottom_glide_slope: true,
        use_top_glide_slope: false,
        glide_slope: 0.0,
        max_velocity: 5.0,
        coarse_line_search_delta_t: 0.1,
        fine_line_search_delta_t: 0.025,
        use_terminal_lateral_hard_tube: true,
        terminal_lateral_hard_tube_time_s: 0.5,
        terminal_lateral_hard_tube_radius_m: 0.05,
        coarse_delta_t: 0.05,
        fine_delta_t: 0.025,
        timeout: 30.0,
        ..LosslessSolver::from_vehicle(&vehicle)
    }
}


fn write_trajectory_to_csv(path: impl AsRef<Path>, traj: &TrajectoryResult) -> std::io::Result<()> {
    let path = path.as_ref();
    let file = File::create(path)?;
    let mut writer = BufWriter::new(file);

    writeln!(writer, "t,x,y,z,vx,vy,vz,mass,ux,uy,uz,sigma,thrust_force")?;

    // positions has one more entry than there are intervals; t is in seconds.
    let dt = traj.time_of_flight_s / (traj.positions.len().saturating_sub(1).max(1)) as f64;
    for k in 0..traj.positions.len() {
        let x = &traj.positions[k];
        let v = &traj.velocities[k];
        let m = traj.masses[k];
        let sigma = traj.sigmas.get(k).copied().unwrap_or(0.0);
        let u = traj.thrusts.get(k).copied().unwrap_or([0.0, 0.0, 0.0]);
        let u_mag = (u[0].powi(2) + u[1].powi(2) + u[2].powi(2)).sqrt();
        let thrust_force = m * u_mag;

        writeln!(
            writer,
            "{},{},{},{},{},{},{},{},{},{},{},{},{}",
            k as f64 * dt,
            x[0],
            x[1],
            x[2],
            v[0],
            v[1],
            v[2],
            m,
            u[0],
            u[1],
            u[2],
            sigma,
            thrust_force
        )?;
    }

    writer.flush()?;
    Ok(())
}
