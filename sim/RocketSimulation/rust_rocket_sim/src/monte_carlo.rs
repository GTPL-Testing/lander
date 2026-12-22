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
}

pub fn fly(seed: u64, duration_s: f64, wind: bool) -> FlightResult {
    let mut sim = Simulation::default();
    sim.rocket.set_sensor_noise_seed(Some(seed));
    sim.rocket.wind_model = wind.then(|| crate::wind_sim::WindModel::seeded(seed));
    sim.init();
    let goal = sim.fsm.goal()[2];
    let (mut max_tilt, mut max_altitude, mut sag) = (0.0_f64, 0.0_f64, 0.0_f64);
    while sim.current_time < duration_s && sim.step() {
        let tilt = (sim.rocket.attitude * Vector3::z()).z.clamp(-1.0, 1.0).acos().to_degrees();
        max_tilt = max_tilt.max(tilt);
        max_altitude = max_altitude.max(sim.rocket.position.z);
        if sim.fsm.get_state().flight_phase == Lander::state::FlightPhase::Hover {
            sag = sag.max(goal - sim.rocket.position.z);
        }
    }
    let outcome = sim.outcome_summary();
    let landed_soft = match sim.stop_reason() {
        Some(SimulationStopReason::LandedPhase) => true,
        Some(SimulationStopReason::PhysicalContact { .. }) => outcome.starts_with("Outcome: soft"),
        _ => false,
    };
    let p = sim.rocket.position;
    FlightResult {
        seed,
        landed_soft,
        outcome,
        time_s: sim.current_time,
        max_tilt_deg: max_tilt,
        max_altitude_m: max_altitude,
        hover_sag_m: sag,
        miss_m: p.x.hypot(p.y),
    }
}

pub fn run(flights: u64, duration_s: f64, wind: bool) -> Result<(), Box<dyn std::error::Error>> {
    let results: Vec<FlightResult> = (0..flights).into_par_iter().map(|seed| fly(seed, duration_s, wind)).collect();
    let mut csv = std::io::BufWriter::new(std::fs::File::create("monte_carlo.csv")?);
    writeln!(csv, "seed,landed_soft,time_s,max_tilt_deg,max_altitude_m,hover_sag_m,miss_m,outcome")?;
    for r in &results {
        writeln!(csv, "{},{},{:.2},{:.2},{:.2},{:.2},{:.2},\"{}\"", r.seed, r.landed_soft, r.time_s,
            r.max_tilt_deg, r.max_altitude_m, r.hover_sag_m, r.miss_m, r.outcome)?;
        println!("MC seed {:3} | tilt {:5.1} deg | top {:6.2} m | hover sag {:5.2} m | miss {:5.2} m | {}",
            r.seed, r.max_tilt_deg, r.max_altitude_m, r.hover_sag_m, r.miss_m, r.outcome);
    }
    csv.flush()?;
    let landed = results.iter().filter(|r| r.landed_soft).count();
    println!("MC summary: {landed} of {flights} flights landed softly");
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
}
