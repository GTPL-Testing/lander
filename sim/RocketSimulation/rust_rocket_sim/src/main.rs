pub mod rocket_dynamics;
pub mod mass_properties;
pub mod contact;
pub mod noise;
#[cfg(test)]
mod contact_tests;
#[cfg(test)]
mod noise_tests;
#[cfg(test)]
mod simulation_evidence_tests;
pub mod device_sim;
pub mod sloshing_sim;
pub mod fluid_dynamics;
pub mod wind_sim;
pub mod aero_tables;
pub mod simulation;
use crate::rocket_dynamics::*;
use crate::device_sim::*;
use crate::sloshing_sim::*;
use crate::fluid_dynamics::*;
use crate::wind_sim::*;
use crate::aero_tables::*;
use crate::simulation::*;
use nalgebra::{Matrix3, Vector3, Vector4, UnitQuaternion};
use ndarray::{Array1, Array2};
use std::fs::File;
use std::io::{Write, BufWriter, Result};
pub mod mpc_tuning;
use crate::mpc_tuning::MPC_Simulation;
pub mod ground_station;
pub mod monoprop;
pub mod monoprop_controller;
pub mod monoprop_sim;
pub mod monoprop_viz;
pub mod batch;
pub mod monte_carlo;


pub fn export_imu_to_csv(
    filename: &str, 
    times: &[f64], 
    readings: &[IMUReading],
    attitudes: &[UnitQuaternion<f64>] // Added the attitudes slice!
) -> Result<()> {
    // Safety check: Ensure all arrays match in length so we don't truncate data
    assert_eq!(
        times.len(), 
        readings.len(), 
        "Times and readings vectors must be the exact same length!"
    );
    assert_eq!(
        times.len(),
        attitudes.len(),
        "Times and attitudes vectors must be the exact same length!"
    );

    // 1. Open the file and wrap it in a BufWriter
    let file = File::create(filename)?;
    let mut writer = BufWriter::new(file);

    // 2. Write the CSV header (Now includes quaternion columns)
    writeln!(
        writer, 
        "time,accel_x,accel_y,accel_z,gyro_x,gyro_y,gyro_z,mag_x,mag_y,mag_z,q_x,q_y,q_z,q_w"
    )?;

    // 3. Iterate through all three vectors simultaneously!
    // Chaining .zip() nests the tuples like this: ((t, reading), attitude)
    for ((t, reading), q) in times.iter().zip(readings.iter()).zip(attitudes.iter()) {
        writeln!(
            writer,
            "{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.9},{:.9},{:.9},{:.6},{:.6},{:.6},{:.6}",
            t,
            reading.accel.x, reading.accel.y, reading.accel.z,
            reading.gyro.x, reading.gyro.y, reading.gyro.z,
            reading.mag.x, reading.mag.y, reading.mag.z, // Tesla kept at high precision
            q.coords[0], q.coords[1], q.coords[2], q.coords[3] // nalgebra's [x, y, z, w] format
        )?;
    }

    // 4. Flush the buffer to ensure everything is saved to disk
    writer.flush()?;

    println!("✅ Successfully exported {} IMU/Attitude rows to {}", readings.len(), filename);
    Ok(())
}

const USAGE: &str = "\
rust_rocket_sim: closed-loop lander simulation

USAGE: cargo run --release -- [OPTIONS]

Plant:
  --plant hybrid       N2O/fuel-grain hybrid lander flying vehicles/monarch/flight-software's FSM (default)
  --plant monoprop     Monoprop electric test vehicle flown by its own firmware and
                       ground-control code
                       (--vehicle monoprop is accepted too)

Hybrid run options:
  --headless           no Rerun viewer and no per-tick debug dump; prints the outcome
  --hover              start in Hover at 49 m instead of Ascent from the pad
  --duration <s>       stop after this much sim time (default 60)
  --no-sensor-noise    zero every sensor noise sigma
  --mcap <file>        MCAP recording name (default flight_log.mcap)
  --ground-station [--port N] [--loop] [--rerun]
                       real-time flight commanded from the ground station GUI
  --monte-carlo <n>    n headless flights from the pad with sensor-noise seeds 0..n, graded into
                       monte_carlo.csv
  --tune               run the MPC descent-weight genetic algorithm instead of a flight

Monoprop run options:
  --headless           no Rerun viewer, no real-time pacing
  --batch <starts.csv> many headless flights in parallel, graded into batch_results.csv
";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Plant {
    Hybrid,
    Monoprop,
}

impl Plant {
    fn from_args(args: &[String]) -> std::result::Result<Self, String> {
        let value = args
            .windows(2)
            .find(|pair| pair[0] == "--plant" || pair[0] == "--vehicle")
            .map(|pair| pair[1].as_str());
        match value {
            None | Some("hybrid") => Ok(Plant::Hybrid),
            Some("monoprop") => Ok(Plant::Monoprop),
            Some(other) => Err(format!("unknown plant {other:?}: use hybrid or monoprop")),
        }
    }
}

fn main() -> std::result::Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().collect();
    if args.iter().any(|a| a == "--help" || a == "-h") {
        print!("{USAGE}");
        return Ok(());
    }
    let headless = args.iter().any(|a| a == "--headless");

    match Plant::from_args(&args)? {
        Plant::Monoprop => {
            if let Some(i) = args.iter().position(|a| a == "--batch") {
                let file = args.get(i + 1).ok_or("--batch needs a CSV of start positions")?;
                return batch::run(file);
            }
            run_monoprop_flight(headless);
            Ok(())
        }
        Plant::Hybrid => {
            if args.iter().any(|a| a == "--batch") {
                return Err("--batch runs the monoprop plant; add --plant monoprop".into());
            }
            if args.iter().any(|a| a == "--ground-station") {
                ground_station::run(ground_station::Options::from_args(&args));
                return Ok(());
            }
            if let Some(i) = args.iter().position(|a| a == "--monte-carlo") {
                let flights = args.get(i + 1).and_then(|n| n.parse().ok()).ok_or("--monte-carlo needs a flight count")?;
                return monte_carlo::run(flights, 90.0);
            }
            if args.iter().any(|a| a == "--tune") {
                let tuner = MPC_Simulation::new();
                let best_weights = tuner.run_genetic_algorithm();
                println!("\nTuning complete. Optimal MPC descent configuration:");
                println!("{:#?}", best_weights);
                println!("Copy these values into your `FlightPhase::Descent` initialization block.");
                return Ok(());
            }
            run_hybrid_flight(&args, headless)
        }
    }
}

fn run_hybrid_flight(args: &[String], headless: bool) -> std::result::Result<(), Box<dyn std::error::Error>> {
    let mut sim = Simulation::default();
    sim.debug = !headless;
    if args.iter().any(|arg| arg == "--no-sensor-noise") {
        sim.rocket.imu.accel_noise_sigma.fill(0.0);
        sim.rocket.imu.gyro_noise_sigma.fill(0.0);
        sim.rocket.imu.mag_noise_sigma.fill(0.0);
        sim.rocket.gps.pos_noise_sigma.fill(0.0);
        sim.rocket.uwb.pos_noise_sigma.fill(0.0);
        sim.rocket.m2_pt.noise_sigma = 0.0;
        sim.rocket.o_pt.noise_sigma = 0.0;
        sim.rocket.oa_pt.noise_sigma = 0.0;
    }
    if args.iter().any(|arg| arg == "--hover") {
        sim.rocket.position.z = 49.0;
        sim.start_state = "hover".to_string();
        sim.min_time = 3.0;
    }
    // Bound test runs even if the vehicle never reaches a terminal phase.
    let duration = args.windows(2)
        .find(|pair| pair[0] == "--duration")
        .map(|pair| pair[1].parse::<f64>().expect("--duration requires seconds"))
        .unwrap_or(60.0);
    // Record every flight to MCAP. The file is overwritten on each run,
    // so copy it somewhere else first if you want to keep it.
    // --mcap <file> picks a different name.
    let path = args
        .iter()
        .position(|a| a == "--mcap")
        .and_then(|i| args.get(i + 1))
        .map(|name| name.as_str())
        .unwrap_or("flight_log.mcap");
    sim.mcap = Some(Lander::mcap_logger::McapLogger::new(path).expect("couldn't start the MCAP recording"));

    println!("Recording flight to {}", path);

    sim.init();

    let mut controller_log = BufWriter::new(File::create("controller.csv")?);
    writeln!(controller_log, "time,x,y,z,mass,thrust,theta,phi")?;
    let flight_result = loop {
        if sim.current_time >= duration {
            break Ok(false);
        }
        match sim.try_step() {
            Ok(true) => {
                let state = sim.fsm.get_state();
                writeln!(controller_log, "{},{},{},{},{},{},{},{}",
                    sim.current_time, state.vehicle_state.position.x,
                    state.vehicle_state.position.y, state.vehicle_state.position.z,
                    state.mass, state.last_thrust, state.last_gimbal_theta,
                    state.last_gimbal_phi)?;
            }
            other => break other,
        }
    };
    controller_log.flush()?;

    sim.finish_sim();
    if let Some(logger) = sim.mcap.take() {
        logger.finish().expect("couldn't finish the MCAP recording");
    }

    export_imu_to_csv("flight_data.csv", &sim.rocket.debug_info.times, &sim.rocket.debug_info.imu_readings, &sim.rocket.debug_info.attitudes)?;
    println!("{}", sim.outcome_summary());
    flight_result?;
    Ok(())
}

fn run_monoprop_flight(headless: bool) {
    let p = monoprop::MonopropParams::default();
    let mut sim = batch::sim_from(p, Vector3::new(0.0, 0.0, 0.0), Vector3::zeros());
    let rec = (!headless).then(|| {
        let rec = rerun::RecordingStreamBuilder::new("monoprop_sim")
            .connect_grpc()
            .expect("Failed to connect to the Rerun viewer (start it first, or pass --headless)");
        monoprop_viz::log_model(&rec, &p, sim.controller.config.hover_position_m[2]).expect("Rerun logging failed");
        rec
    });

    let mut prop_angle = 0.0;
    let start = std::time::Instant::now();
    while sim.step() {
        if let Some(rec) = &rec {
            let _ = monoprop_viz::log_state(rec, &sim, &mut prop_angle);
            // Pace to real time so the viewer plays the flight at 1x (batch runs stay full speed)
            let ahead = sim.t - start.elapsed().as_secs_f64();
            if ahead > 0.0 {
                std::thread::sleep(std::time::Duration::from_secs_f64(ahead));
            }
        }
        if (sim.t * 100.0).round() as usize % 100 == 0 {
            let b = &sim.body;
            let pos = b.reported_position();
            println!("Time: {:.2}s | Pos: [{:.2}, {:.2}, {:.2}] | Vel: [{:.2}, {:.2}, {:.2}] | Thrust: {:.1} N | Tilt: {:.1} deg",
                sim.t, pos.x, pos.y, pos.z, b.velocity.x, b.velocity.y, b.velocity.z,
                b.thrust, b.tilt().to_degrees());
        }
    }
    if let Some(rec) = &rec {
        let _ = monoprop_viz::log_state(rec, &sim, &mut prop_angle);
    }
    println!("Outcome: {:?}\n{:#?}", sim.outcome.clone().unwrap(), batch::grade(&sim));
}
