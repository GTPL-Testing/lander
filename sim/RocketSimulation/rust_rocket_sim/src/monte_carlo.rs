//! `--monte-carlo <n>`: many seeded, headless hybrid flights from the pad, in parallel.
//!
//! Each run uses its own sensor-noise seed (0..n), and with `--wind` its own gusts, so a result can be reproduced by rerunning
//! with the same count. One CSV row per flight goes to `monte_carlo.csv`; a summary is printed.
use crate::contact::SimulationStopReason;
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
    /// Speed and tilt just before the last contact with the pad. NaN if there was none.
    pub touchdown_mps: f64,
    pub touchdown_tilt_deg: f64,
    /// Propellant and pressurant used, from liftoff to the end of the run [kg].
    pub used_kg: f64,
    /// The part of it used after Descent began [kg], and how long the descent took [s].
    pub descent_used_kg: f64,
    pub descent_s: f64,
}

pub fn fly(seed: u64, duration_s: f64, wind: bool) -> FlightResult {
    let mut sim = Simulation::default();
    sim.rocket.set_sensor_noise_seed(Some(seed));
    sim.rocket.wind_model = wind.then(|| crate::wind_sim::WindModel::seeded(seed));
    sim.init();
    let goal = sim.fsm.goal()[2];
    let start_mass = sim.rocket.get_mass();
    let mut descent_start = None;
    let (mut max_tilt, mut max_altitude, mut sag) = (0.0_f64, 0.0_f64, 0.0_f64);
    while sim.current_time < duration_s && sim.step() {
        let tilt = (sim.rocket.attitude * Vector3::z()).z.clamp(-1.0, 1.0).acos().to_degrees();
        max_tilt = max_tilt.max(tilt);
        max_altitude = max_altitude.max(sim.rocket.position.z);
        match sim.fsm.get_state().flight_phase {
            Lander::state::FlightPhase::Hover => sag = sag.max(goal - sim.rocket.position.z),
            Lander::state::FlightPhase::Descent if descent_start.is_none() => {
                descent_start = Some((sim.current_time, sim.rocket.get_mass()));
            }
            _ => {}
        }
    }
    let outcome = sim.outcome_summary();
    let landed_soft = match sim.stop_reason() {
        Some(SimulationStopReason::LandedPhase) => true,
        Some(SimulationStopReason::PhysicalContact { .. }) => outcome.starts_with("Outcome: soft"),
        _ => false,
    };
    let p = sim.rocket.position;
    let (touchdown_mps, touchdown_tilt_deg) = sim.rocket.contact_events().last().map_or((f64::NAN, f64::NAN), |event| {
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
        used_kg: start_mass - end_mass,
        descent_used_kg,
        descent_s,
    }
}

pub fn run(flights: u64, duration_s: f64, wind: bool) -> Result<(), Box<dyn std::error::Error>> {
    let results: Vec<FlightResult> = (0..flights).into_par_iter().map(|seed| fly(seed, duration_s, wind)).collect();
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

#[cfg(test)]
mod tests {
    use super::*;

    /// Full flights from the pad with sensor noise, every other one in wind: about 10 s each in release, minutes in debug.
    #[test]
    #[cfg_attr(debug_assertions, ignore = "slow in debug; run with --release")]
    fn seeded_flights_land_softly() {
        let results: Vec<FlightResult> = (0..8u64).into_par_iter().map(|seed| fly(seed, 90.0, seed % 2 == 1)).collect();
        for r in &results {
            assert!(r.landed_soft && r.miss_m < 2.0, "seed {}: {} (miss {:.2} m)", r.seed, r.outcome, r.miss_m);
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
