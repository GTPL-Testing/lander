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
pub mod guidance_delay;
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
pub mod monarch_viz;
pub mod replay;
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

Either plant:
  --wind               steady wind that grows with height, plus gusts
  --seed <n>           repeatable sensor noise and gusts (without it the noise differs every run)
  --export <file.json> write the flight for the 3D viewer in sim/viewer

Hybrid run options:
  --headless           no Rerun viewer and no per-tick debug dump; prints the outcome
  --hover              start in Hover at 49 m instead of Ascent from the pad
  --duration <s>       stop after this much sim time (default 60)
  --no-sensor-noise    zero every sensor noise sigma
  --no-linkage         gimbal slews at the same rate at every angle, to see what the linkage changes
                       (also with --monte-carlo)
  --mcap <file>        MCAP recording name (default flight_log.mcap)
  --ground-station [--port N] [--loop] [--rerun]
                       real-time flight commanded from the ground station GUI
  --monte-carlo <n>    n headless flights from the pad with sensor-noise seeds 0..n, graded into
                       monte_carlo.csv (add --wind for gusts, --pad to start
                       standing at a random heading and align, arm and launch)
  --tune [population] [generations] [flights]
                       tune the MPC's descent weights on a straight vertical descent instead
                       of flying, then compare them with the current weights over whole
                       flights; writes tuning_history.csv and tuning_flights.csv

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

fn has(args: &[String], flag: &str) -> bool {
    args.iter().any(|a| a == flag)
}

fn value<'a>(args: &'a [String], flag: &str) -> Option<&'a str> {
    args.windows(2).find(|pair| pair[0] == flag).map(|pair| pair[1].as_str())
}

/// The command that repeats this flight, for the replay file.
fn command(args: &[String]) -> String {
    let mut kept = Vec::new();
    let mut rest = args[1..].iter();
    while let Some(arg) = rest.next() {
        match arg.as_str() {
            "--export" | "--mcap" => {
                rest.next();
            }
            "--headless" => {}
            other => kept.push(other),
        }
    }
    format!("rust_rocket_sim {}", kept.join(" "))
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
            run_monoprop_flight(&args, headless)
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
                return monte_carlo::run(flights, 90.0, has(&args, "--wind"), has(&args, "--pad"), !has(&args, "--no-linkage"));
            }
            if args.iter().any(|a| a == "--tune") {
                // Progress goes to stderr; the flight software's own prints go to stdout.
                let at = args.iter().position(|a| a == "--tune").unwrap();
                let arg = |i: usize, default: usize| args.get(at + i).and_then(|s| s.parse().ok()).unwrap_or(default);
                let tuner = MPC_Simulation::new(arg(1, 22), arg(2, 5));
                if tuner.population_size < 2 * tuner.elite_count || tuner.generations == 0 {
                    return Err(format!("--tune needs a population of at least {} and one generation", 2 * tuner.elite_count).into());
                }
                let (best_weights, history) = tuner.run_genetic_algorithm();
                eprintln!("\nTuning complete. Best MPC descent weights:");
                eprintln!("{:#?}", best_weights);
                mpc_tuning::write_report(&best_weights, &history)?;
                monte_carlo::compare_descent_weights(arg(3, 40) as u64, &best_weights);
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
    let seed = value(args, "--seed").map(|n| n.parse::<u64>()).transpose()?;
    if seed.is_some() {
        sim.rocket.set_sensor_noise_seed(seed);
    }
    if has(args, "--wind") {
        sim.rocket.wind_model = Some(WindModel::seeded(seed.unwrap_or(0)));
    }
    if has(args, "--no-linkage") {
        sim.rocket.tvc.linkage = None;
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
    // The flight software writes it, as in flight.
    sim.fsm.start_recording(path).expect("couldn't start the MCAP recording");

    println!("Recording flight to {}", path);

    sim.init();

    let mut controller_log = BufWriter::new(File::create("controller.csv")?);
    writeln!(controller_log, "time,x,y,z,mass,thrust,theta,phi")?;
    let export = value(args, "--export");
    let mut track = replay::Track::new("Monarch");
    let mut plan_time = f64::NAN;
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
                if export.is_some() {
                    track.push(&hybrid_row(&sim), &format!("{:?}", state.flight_phase), false);
                    if let Some(plan) = &state.trajectory_state && state.trajectory_generation_time != plan_time {
                        plan_time = state.trajectory_generation_time;
                        track.push_plan(sim.current_time, &plan.positions);
                    }
                }
            }
            other => break other,
        }
    };
    controller_log.flush()?;

    sim.finish_sim();
    sim.fsm.stop_recording().expect("couldn't finish the MCAP recording");

    export_imu_to_csv("flight_data.csv", &sim.rocket.debug_info.times, &sim.rocket.debug_info.imu_readings, &sim.rocket.debug_info.attitudes)?;
    println!("{}", sim.outcome_summary());
    flight_result?;
    if let Some(path) = export {
        track.push(&hybrid_row(&sim), &format!("{:?}", sim.fsm.get_state().flight_phase), true);
        track.result = hybrid_result(&sim);
        let v = vehicle::full_scale();
        replay::write(path, &replay::Replay {
            format: 1,
            vehicle: "monarch",
            source: command(args),
            com_height: -sim.rocket.com_to_ground.z,
            thrust_min: v.propulsion.min_thrust_n,
            thrust_max: v.propulsion.max_thrust_n,
            gimbal_deg: v.tvc.max_gimbal_deg,
            target: [0.0, 0.0],
            tracks: vec![track],
        })?;
    }
    Ok(())
}

fn hybrid_row(sim: &Simulation) -> replay::Row {
    let r = &sim.rocket;
    replay::Row {
        t: sim.current_time,
        position: r.position,
        velocity: r.velocity,
        attitude: r.attitude,
        thrust_body: r.debug_info.thrusts.last().copied().unwrap_or_else(Vector3::zeros),
        mass: r.get_mass(),
        wind: r.debug_info.wind_vels.last().copied().unwrap_or_else(Vector3::zeros),
    }
}

/// Graded like `outcome_summary`: at the descent's hardest contact, before the pad stops the vehicle.
fn hybrid_result(sim: &Simulation) -> replay::Outcome {
    let summary = sim.outcome_summary();
    let mut result = replay::Outcome { text: summary.trim_start_matches("Outcome: ").split([':', '(']).next().unwrap_or_default().split(" at t").next().unwrap_or_default().trim().into(), ..Default::default() };
    if let Some(event) = sim.touchdown() {
        let state = &event.pre_clamp_state;
        let [vx, vy, vz] = state.velocity_world_mps;
        let [x, y, _] = state.position_world_m;
        let [qx, qy, _, _] = state.orientation_xyzw;
        result.ok = matches!(sim.stop_reason(), Some(contact::SimulationStopReason::LandedPhase))
            && summary.starts_with("Outcome: soft");
        result.miss_m = x.hypot(y);
        result.speed_mps = Vector3::new(vx, vy, vz).norm();
        result.tilt_deg = (1.0 - 2.0 * (qx * qx + qy * qy)).clamp(-1.0, 1.0).acos().to_degrees();
    }
    result
}

fn monoprop_row(sim: &monoprop_sim::MonopropSim) -> replay::Row {
    let b = &sim.body;
    replay::Row {
        t: sim.t,
        position: b.position,
        velocity: b.velocity,
        attitude: b.attitude,
        thrust_body: b.thrust * b.thrust_dir(),
        mass: b.p.mass,
        wind: b.wind,
    }
}

fn run_monoprop_flight(args: &[String], headless: bool) -> std::result::Result<(), Box<dyn std::error::Error>> {
    let p = monoprop::MonopropParams::default();
    let mut sim = batch::sim_from(p, Vector3::new(0.0, 0.0, 0.0), Vector3::zeros());
    if has(args, "--wind") {
        let seed = value(args, "--seed").map(|n| n.parse::<u64>()).transpose()?;
        sim.wind_model = Some(WindModel::seeded(seed.unwrap_or(0)));
    }
    let export = value(args, "--export");
    let mut track = replay::Track::new("Monoprop");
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
        if export.is_some() {
            track.push(&monoprop_row(&sim), &format!("{:?}", sim.controller.phase()), false);
        }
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
    let metrics = batch::grade(&sim);
    println!("Outcome: {:?}\n{metrics:#?}", metrics.outcome);
    if let Some(path) = export {
        track.push(&monoprop_row(&sim), &format!("{:?}", sim.controller.phase()), true);
        let ok = metrics.outcome == monoprop_sim::Outcome::Landed;
        track.result = replay::Outcome {
            ok,
            text: if ok { "landed".into() } else { format!("{:?}", metrics.outcome) },
            miss_m: metrics.touchdown_xy_err,
            speed_mps: metrics.touchdown_vz.abs(),
            tilt_deg: sim.body.tilt().to_degrees(),
        };
        replay::write(path, &replay::Replay {
            format: 1,
            vehicle: "monoprop",
            source: command(args),
            com_height: p.com_height,
            thrust_min: 0.0,
            thrust_max: p.thrust_max,
            gimbal_deg: p.gimbal_limit.to_degrees(),
            target: [0.0, 0.0],
            tracks: vec![track],
        })?;
    }
    Ok(())
}
