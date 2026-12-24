//! `--monte-carlo <n>`: many seeded, headless hybrid flights from the pad, in parallel.
//!
//! Each run uses its own sensor-noise seed (0..n), and with `--wind` its own gusts, so a result can be reproduced by rerunning
//! with the same count. One CSV row per flight goes to `monte_carlo.csv`; a summary is printed.
use crate::contact::SimulationStopReason;
use crate::mpc_tuning::MpcWeights;
use crate::simulation::Simulation;
use nalgebra::Vector3;
use rayon::prelude::*;
use std::io::Write;

#[derive(Debug, Clone)]
pub struct FlightResult {
    pub seed: u64,
    pub landed_soft: bool,
    pub outcome: String,
    pub time_s: f64,
    pub max_tilt_deg: f64,
    pub max_altitude_m: f64,
    /// Largest distance below the hover altitude while in Hover [m].
    pub hover_sag_m: f64,
    pub miss_m: f64,
    /// Speed and tilt just before the descent's hardest contact with the pad. NaN if there was none.
    pub touchdown_mps: f64,
    pub touchdown_tilt_deg: f64,
    /// From the first contact to the engine cut [s].
    pub cutoff_s: f64,
    /// Propellant and pressurant used, from liftoff to the end of the run [kg].
    pub used_kg: f64,
    /// The part of it used after Descent began [kg], and how long the descent took [s].
    pub descent_used_kg: f64,
    pub descent_s: f64,
}

#[cfg(test)]
pub fn fly(seed: u64, duration_s: f64, wind: bool) -> FlightResult {
    fly_with(seed, duration_s, wind, |_| {})
}

/// `fly` from a standing start: the vehicle stands at a random heading, up to 1 deg off vertical, with
/// IMU biases. The flight software aligns itself, is armed and launched as soon as it lets us.
#[cfg(test)]
pub fn fly_from_pad(seed: u64, duration_s: f64, wind: bool) -> FlightResult {
    fly_with(seed, duration_s, wind, |sim| stand_on_pad(sim, seed))
}

fn stand_on_pad(sim: &mut Simulation, seed: u64) {
    let random = |channel| Vector3::from(crate::noise::standard_3d(seed, 0.0, channel).map(|v| (v / 2.0).clamp(-1.0, 1.0)));
    let (tilt, heading, accel, gyro) = (random(101), seed as f64 * 2.399963, random(102), random(103));
    sim.rocket.imu.accel_offset = accel * 0.03; // 3 mg
    sim.rocket.imu.gyro_drift = gyro * 1e-3; // 0.06 deg/s
    let tilt = 1f64.to_radians() * tilt;
    sim.start_on_pad(nalgebra::UnitQuaternion::from_euler_angles(tilt.x / 1.5, tilt.y / 1.5, heading));
}

/// `fly`, with the simulation changed by `setup` before it starts.
fn fly_with(seed: u64, duration_s: f64, wind: bool, setup: impl Fn(&mut Simulation)) -> FlightResult {
    fly_descending_with(seed, duration_s, wind, setup, None)
}

/// `fly_with`, with `weights` in the MPC from the start of Descent. None keeps the flight software's.
fn fly_descending_with(seed: u64, duration_s: f64, wind: bool, setup: impl Fn(&mut Simulation), weights: Option<&MpcWeights>) -> FlightResult {
    let mut sim = Simulation::default();
    sim.rocket.set_sensor_noise_seed(Some(seed));
    sim.rocket.wind_model = wind.then(|| crate::wind_sim::WindModel::seeded(seed));
    setup(&mut sim);
    sim.init();
    let goal = sim.fsm.goal()[2];
    let start_mass = sim.rocket.get_mass();
    let mut descent_start = None;
    let (mut max_tilt, mut max_altitude, mut sag) = (0.0_f64, 0.0_f64, 0.0_f64);
    while sim.current_time < duration_s && sim.step() {
        if sim.on_pad() {
            let now = sim.current_time;
            let _ = match sim.fsm.get_state().flight_phase {
                Lander::state::FlightPhase::Standby => sim.fsm.arm(now),
                Lander::state::FlightPhase::Armed => sim.fsm.launch(now),
                _ => Ok(()),
            };
            sim.min_time = now + 5.0;
        }
        let tilt = (sim.rocket.attitude * Vector3::z()).z.clamp(-1.0, 1.0).acos().to_degrees();
        max_tilt = max_tilt.max(tilt);
        max_altitude = max_altitude.max(sim.rocket.position.z);
        match sim.fsm.get_state().flight_phase {
            Lander::state::FlightPhase::Hover => sag = sag.max(goal - sim.rocket.position.z),
            Lander::state::FlightPhase::Descent if descent_start.is_none() => {
                descent_start = Some((sim.current_time, sim.rocket.get_mass()));
                if let Some(weights) = weights {
                    weights.apply(&mut sim);
                }
            }
            _ => {}
        }
    }
    let outcome = sim.outcome_summary();
    // Landed means the engine was cut too: a soft contact with the engine left running is not a landing.
    let landed_soft = matches!(sim.stop_reason(), Some(SimulationStopReason::LandedPhase)) && outcome.starts_with("Outcome: soft");
    let p = sim.rocket.position;
    let (touchdown_mps, touchdown_tilt_deg) = sim.touchdown().map_or((f64::NAN, f64::NAN), |event| {
        let [vx, vy, vz] = event.pre_clamp_state.velocity_world_mps;
        let [qx, qy, _, _] = event.pre_clamp_state.orientation_xyzw;
        (Vector3::new(vx, vy, vz).norm(), (1.0 - 2.0 * (qx * qx + qy * qy)).clamp(-1.0, 1.0).acos().to_degrees())
    });
    let end_mass = sim.rocket.get_mass();
    let (descent_s, descent_used_kg) = descent_start.map_or((f64::NAN, f64::NAN), |(t, m)| (sim.current_time - t, m - end_mass));
    FlightResult {
        seed,
        landed_soft,
        outcome,
        time_s: sim.current_time,
        max_tilt_deg: max_tilt,
        max_altitude_m: max_altitude,
        hover_sag_m: sag,
        miss_m: p.x.hypot(p.y),
        touchdown_mps,
        touchdown_tilt_deg,
        cutoff_s: sim.time_since_touchdown().unwrap_or(f64::NAN),
        used_kg: start_mass - end_mass,
        descent_used_kg,
        descent_s,
    }
}

pub fn run(flights: u64, duration_s: f64, wind: bool, pad: bool, linkage: bool) -> Result<(), Box<dyn std::error::Error>> {
    let results: Vec<FlightResult> = (0..flights).into_par_iter().map(|seed| {
        fly_with(seed, duration_s, wind, |sim| {
            if pad {
                stand_on_pad(sim, seed);
            }
            if !linkage {
                sim.rocket.tvc.linkage = None;
            }
        })
    }).collect();
    let mut csv = std::io::BufWriter::new(std::fs::File::create("monte_carlo.csv")?);
    writeln!(csv, "seed,landed_soft,time_s,max_tilt_deg,max_altitude_m,hover_sag_m,miss_m,touchdown_mps,touchdown_tilt_deg,used_kg,descent_used_kg,descent_s,outcome")?;
    for r in &results {
        writeln!(csv, "{},{},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.3},{:.3},{:.2},\"{}\"", r.seed, r.landed_soft, r.time_s,
            r.max_tilt_deg, r.max_altitude_m, r.hover_sag_m, r.miss_m, r.touchdown_mps, r.touchdown_tilt_deg,
            r.used_kg, r.descent_used_kg, r.descent_s, r.outcome)?;
        println!("MC seed {:3} | tilt {:5.1} deg | top {:6.2} m | hover sag {:5.2} m | miss {:5.2} m | {}",
            r.seed, r.max_tilt_deg, r.max_altitude_m, r.hover_sag_m, r.miss_m, r.outcome);
    }
    csv.flush()?;
    let landed = results.iter().filter(|r| r.landed_soft).count();
    println!("MC summary: {landed} of {flights} flights landed softly");
    for (name, value) in [
        ("miss [m]", (|r| r.miss_m) as fn(&FlightResult) -> f64),
        ("touchdown speed [m/s]", |r| r.touchdown_mps),
        ("touchdown tilt [deg]", |r| r.touchdown_tilt_deg),
        ("contact to engine cut [s]", |r| r.cutoff_s),
        ("largest tilt [deg]", |r| r.max_tilt_deg),
        ("descent time [s]", |r| r.descent_s),
        ("descent propellant [kg]", |r| r.descent_used_kg),
        ("total propellant [kg]", |r| r.used_kg),
    ] {
        let mut values: Vec<f64> = results.iter().map(value).filter(|v| v.is_finite()).collect();
        values.sort_by(f64::total_cmp);
        if let (Some(worst), Some(median)) = (values.last(), values.get(values.len() / 2)) {
            println!("MC summary: {name}: median {median:.2}, largest {worst:.2}");
        }
    }
    Ok(())
}

/// The same whole flights with the flight software's descent weights and with `weights`, calm and in wind.
pub fn compare_descent_weights(flights: u64, weights: &MpcWeights) {
    eprintln!("Whole flights, seeds 0 to {}:", flights - 1);
    eprintln!("{:>6} {:>8} {:>6} {:>22} {:>16} {:>16} {:>16}", "", "weights", "soft", "touchdown m/s med/max", "miss m med/max", "tilt deg med/max", "descent kg med");
    for wind in [false, true] {
        for (name, weights) in [("shipped", None), ("tuned", Some(weights))] {
            let results: Vec<FlightResult> = (0..flights).into_par_iter().map(|seed| fly_descending_with(seed, 90.0, wind, |_| {}, weights)).collect();
            let stat = |value: fn(&FlightResult) -> f64| {
                let mut values: Vec<f64> = results.iter().map(value).filter(|v| v.is_finite()).collect();
                values.sort_by(f64::total_cmp);
                (values.get(values.len() / 2).copied().unwrap_or(f64::NAN), values.last().copied().unwrap_or(f64::NAN))
            };
            let (speed, miss, tilt) = (stat(|r| r.touchdown_mps), stat(|r| r.miss_m), stat(|r| r.max_tilt_deg));
            eprintln!("{:>6} {:>8} {:>3}/{:<3} {:>14.2} / {:<5.2} {:>8.2} / {:<5.2} {:>8.1} / {:<5.1} {:>12.2}",
                if wind { "wind" } else { "calm" }, name, results.iter().filter(|r| r.landed_soft).count(), flights,
                speed.0, speed.1, miss.0, miss.1, tilt.0, tilt.1, stat(|r| r.descent_used_kg).0);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// About 1 flight in 100 touches down slightly too fast, and which seed that is differs between
    /// computers, because their maths libraries round differently. So one of these may, but only slightly.
    fn assert_land_well(results: &[FlightResult]) {
        let hard: Vec<_> = results.iter().filter(|r| !r.landed_soft).map(|r| (r.seed, &r.outcome)).collect();
        assert!(hard.len() <= 1, "{hard:#?}");
        for r in results {
            let fine = r.outcome.contains("engine cut") && r.touchdown_mps < 1.5 && r.miss_m < 2.0;
            assert!(fine, "seed {}: {} (miss {:.2} m)", r.seed, r.outcome, r.miss_m);
        }
    }

    /// Full flights from the pad with sensor noise, every other one in wind: about 10 s each in release, minutes in debug.
    #[test]
    #[cfg_attr(debug_assertions, ignore = "slow in debug; run with --release")]
    fn seeded_flights_land_softly() {
        let results: Vec<FlightResult> = (0..8u64).into_par_iter().map(|seed| fly(seed, 90.0, seed % 2 == 1)).collect();
        assert_land_well(&results);
    }

    /// The whole flight with nothing handed to the flight software: alignment, arming, launch, landing.
    #[test]
    #[cfg_attr(debug_assertions, ignore = "slow in debug; run with --release")]
    fn flights_that_align_on_the_pad_land_softly() {
        let results: Vec<FlightResult> = (0..6u64).into_par_iter().map(|seed| fly_from_pad(seed, 100.0, false)).collect();
        assert_land_well(&results);
    }

    /// The engine is cut by contact even when the height is metres off. How hard the vehicle lands is
    /// another matter: thinking it is 1 m higher than it is, it hits at about 2.5 m/s.
    #[test]
    #[cfg_attr(debug_assertions, ignore = "slow in debug; run with --release")]
    fn a_wrong_height_still_ends_with_the_engine_cut_on_the_pad() {
        let results: Vec<(f64, FlightResult)> = [-3.0, -1.0, -0.5, 0.5, 1.0, 2.0, 2.5, 3.0, 5.0].into_par_iter().map(|offset| {
            (offset, fly_with(1, 90.0, false, |sim| {
                sim.rocket.gps.pos_offset.z = offset;
                sim.rocket.uwb.pos_offset.z = offset;
            }))
        }).collect();
        for (offset, r) in &results {
            println!("height off by {offset} m: {}", r.outcome);
            assert!(r.outcome.contains("engine cut"), "height off by {offset} m: {}", r.outcome);
        }
    }

    /// A shaking accelerometer delays the cut but neither prevents it nor brings it forward into the air.
    #[test]
    #[cfg_attr(debug_assertions, ignore = "slow in debug; run with --release")]
    fn an_accelerometer_that_shakes_does_not_keep_the_engine_running() {
        // Noise density [m/s^2/sqrt(Hz)]; the default is 0.00137.
        let results: Vec<(f64, FlightResult)> = [0.05, 0.1, 0.2].into_par_iter().flat_map(|noise| {
            (0..4u64).into_par_iter().map(move |seed| {
                (noise, fly_with(seed, 90.0, false, |sim| sim.rocket.imu.accel_noise_sigma = Vector3::repeat(noise)))
            })
        }).collect();
        for (noise, r) in &results {
            println!("noise {noise}, seed {}: {}", r.seed, r.outcome);
            assert!(r.outcome.contains("engine cut"), "noise {noise}, seed {}: {}", r.seed, r.outcome);
        }
    }

    /// "Land now" (or lost GPS) in the middle of the climb. The first landing plan takes a moment, and
    /// the vehicle has to stay upright until it arrives.
    #[test]
    #[cfg_attr(debug_assertions, ignore = "the landing planner is slow without optimization")]
    fn landing_commanded_during_the_climb_is_soft() {
        let flights: Vec<(u64, f64)> = (0..3).flat_map(|seed| [2.0, 3.0, 4.0, 5.0, 6.0].map(|t| (seed, t))).collect();
        let hard: Vec<String> = flights
            .into_par_iter()
            .filter_map(|(seed, command_at)| {
                let mut sim = Simulation::default();
                sim.rocket.set_sensor_noise_seed(Some(seed));
                sim.min_time = command_at;
                sim.init();
                let mut commanded = false;
                while sim.current_time < 60.0 && sim.step() {
                    if !commanded && sim.current_time >= command_at {
                        commanded = true;
                        sim.fsm.command_phase(Lander::state::FlightPhase::Descent, sim.current_time).unwrap();
                    }
                }
                let outcome = sim.outcome_summary();
                (!outcome.contains("soft touchdown")).then(|| format!("seed {seed}, commanded at {command_at} s: {outcome}"))
            })
            .collect();
        assert!(hard.is_empty(), "{hard:#?}");
    }
}
