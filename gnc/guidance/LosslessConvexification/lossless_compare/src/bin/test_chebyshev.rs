use lossless_compare::chebyshev_lossless::ChebyshevLosslessSolver;

fn main() {
    // Full-scale vehicle numbers come from `vehicles/monarch/vehicle.toml`.
    let vehicle = vehicle::VehicleParams::full_scale();
    let mut solver = ChebyshevLosslessSolver {
        landing_point: [0.0, 0.0, 0.0],
        initial_position: [0.0, 0.0, 50.0],
        initial_velocity: [0.0, 0.0, 0.0],
        max_velocity: 500.0,
        dry_mass: vehicle.mass.dry_kg,
        fuel_mass: vehicle.mass.propellant_kg(),
        alpha: vehicle.propulsion.alpha().unwrap_or(0.0),
        lower_thrust_bound: vehicle.propulsion.min_thrust_n,
        upper_thrust_bound: vehicle.propulsion.max_thrust_n,
        tvc_range_rad: vehicle.tvc.max_gimbal_rad(),
        coarse_nodes: 8,
        fine_nodes: 16,
        use_glide_slope: false,
        glide_slope: 5_f64.to_radians(),
        N: 8, // modest size for testing
        ..Default::default()
    };

    println!("Running test_chebyshev...\n");

    let solve_run = solver.solve();
    println!(
        "Metrics: coarse attempts={} fine attempts={} total wall={:.4}s",
        solve_run.coarse_metrics.attempts,
        solve_run.fine_metrics.attempts,
        solve_run.total_metrics.wall_time_s
    );

    match solve_run.trajectory {
        Some(traj) => {
            println!("Sample count: positions={} velocities={} thrusts={} sigmas={}",
                traj.positions.len(), traj.velocities.len(), traj.thrusts.len(), traj.sigmas.len());

            if let Some(p0) = traj.positions.first() {
                println!("first position: {:?}", p0);
            }
            if let Some(pm) = traj.positions.get(traj.positions.len() / 2) {
                println!("mid position: {:?}", pm);
            }
            if let Some(pl) = traj.positions.last() {
                println!("last position: {:?}", pl);
            }

            if let Some(u0) = traj.thrusts.first() {
                println!("first thrust: {:?}", u0);
            }
            if let Some(s0) = traj.sigmas.first() {
                println!("first sigma: {:?}", s0);
            }

            println!("Final mass: {:?}", traj.masses.last());
        }
        None => {
            eprintln!("Solver failed in test_chebyshev");
        }
    }
}
