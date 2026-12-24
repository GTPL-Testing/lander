//! The MCAP recording must contain every diagnostic, however callers consume the queue.

use crate::fsm::FlightStateMachine;
use crate::state::{ImuSample, SensorData};

fn sensors(t: f64) -> SensorData {
    SensorData {
        timestamp: t,
        imu_data: Some(ImuSample::new(t, [0.0, 0.0, 9.81], [0.0; 3])),
        gps_data: None,
        gps_acquired_at: None,
        uwb_acquired_at: None,
        uwb_data: None,
        lidar: None,
        chamber_pressure: None,
        tank_pressure: None,
    }
}

fn recorded_diagnostics(path: &std::path::Path) -> Vec<String> {
    let bytes = std::fs::read(path).expect("recording exists");
    mcap::MessageStream::new(&bytes)
        .expect("valid MCAP")
        .filter_map(|m| m.ok())
        .filter(|m| m.channel.topic == "telemetry/diagnostics")
        .map(|m| String::from_utf8_lossy(&m.data).into_owned())
        .collect()
}

#[test]
fn draining_the_queue_directly_does_not_drop_recorded_diagnostics() {
    let path = std::env::temp_dir().join(format!("lander-diag-{}.mcap", std::process::id()));
    let mut fsm = FlightStateMachine::new();
    fsm.initialize();
    fsm.start_recording(path.to_str().unwrap()).unwrap();

    fsm.step(&sensors(0.002));
    // A caller (the simulator's ground station does this) drains the queue itself...
    fsm.get_state_mut().diagnostics_queue.push("first note".to_string());
    let drained: Vec<String> = fsm.get_state_mut().diagnostics_queue.drain(..).collect();
    assert!(drained.contains(&"first note".to_string()));
    // ...then more messages arrive and another drain happens before the next step.
    fsm.get_state_mut().diagnostics_queue.push("second note".to_string());
    let _ = fsm.take_diagnostics();
    fsm.step(&sensors(0.004));
    fsm.stop_recording().unwrap();

    let recorded = recorded_diagnostics(&path);
    let _ = std::fs::remove_file(&path);
    assert!(recorded.iter().any(|m| m.contains("first note")), "{recorded:?}");
    assert!(recorded.iter().any(|m| m.contains("second note")), "{recorded:?}");
}

fn channel(path: &std::path::Path, topic: &str) -> Vec<serde_json::Value> {
    let bytes = std::fs::read(path).expect("recording exists");
    mcap::MessageStream::new(&bytes)
        .expect("valid MCAP")
        .filter_map(|m| m.ok())
        .filter(|m| m.channel.topic == topic)
        .map(|m| serde_json::from_slice(&m.data).unwrap())
        .collect()
}

/// A hover with a good fix, an outlier, and an MPC that cannot solve at the end.
#[test]
fn navigation_and_mpc_internals_are_recorded() {
    let path = std::env::temp_dir().join(format!("lander-internals-{}.mcap", std::process::id()));
    let mut fsm = FlightStateMachine::new();
    let mut start = crate::state::VehicleState::default();
    start.position.z = 50.0;
    fsm.initialize_with_state(start, 0.0);
    fsm.set_flight_phase(crate::state::FlightPhase::Hover, 0.0);
    fsm.start_recording(path.to_str().unwrap()).unwrap();
    let mut messages = Vec::new();
    for k in 1..=100 {
        let mut s = sensors(k as f64 * 0.002);
        (s.chamber_pressure, s.tank_pressure) = (Some(20.0), Some(60.0));
        match k {
            20 => s.gps_data = Some([0.1, 0.0, 50.0]),
            40 => s.gps_data = Some([500.0, 0.0, 50.0]),
            // The horizon's reference no longer fits its weights.
            60 => fsm.autopilot_mut().mpc_mut().unwrap().q = ndarray::Array2::zeros((2, 2)),
            _ => {}
        }
        fsm.step(&s);
        messages.extend(fsm.take_diagnostics());
    }
    fsm.stop_recording().unwrap();
    let (navigation, updates, mpc) = (
        channel(&path, "telemetry/navigation"),
        channel(&path, "telemetry/navigation_updates"),
        channel(&path, "telemetry/mpc"),
    );
    let _ = std::fs::remove_file(&path);

    assert!((9..=11).contains(&navigation.len()), "0.2 s at 50 Hz: {}", navigation.len());
    assert!(navigation[0]["position_sigma_m"][2].as_f64().unwrap() > 0.0);

    assert_eq!(updates.len(), 2, "{updates:?}");
    assert_eq!((&updates[0]["sensor"], &updates[0]["fused"]), (&"gps".into(), &true.into()));
    assert_eq!(updates[1]["fused"], false);
    assert!(updates[1]["nis"].as_f64().unwrap() > Estimation::GATE_3DOF);

    assert!((9..=11).contains(&mpc.len()), "0.2 s at 50 Hz: {}", mpc.len());
    let (good, bad) = (&mpc[0], mpc.last().unwrap());
    let len = |v: &serde_json::Value| v.as_array().unwrap().len();
    assert_eq!((len(&good["state"]), len(&good["reference"]), len(&good["plan"]), len(&good["predicted"])), (13, 11, 10, 11));
    assert_eq!(good["predicted"][0][2], good["state"][2]);
    assert_eq!((len(&good["weights_q"]), len(&good["weights_r"])), (13, 3));
    assert!(good["solve_time_s"].as_f64().unwrap() > 0.0);
    assert_eq!(good["held_last_command"], false);
    assert_eq!(good["applied"][2].as_f64().unwrap(), {
        let previous = crate::vehicle::VehicleParameters::default().initial_mass_kg() * crate::state::STANDARD_GRAVITY_M_S2;
        let asked = good["plan"][0][2].as_f64().unwrap();
        let applied = good["applied"][2].as_f64().unwrap();
        assert!((applied - asked).abs() <= (previous - asked).abs() + 1e-3, "the slew limit is what separates them");
        applied
    });
    assert_eq!((&bad["status"], &bad["held_last_command"], len(&bad["plan"])), (&"InvalidInput".into(), &true.into(), 0));
    assert_eq!(bad["applied"], mpc[mpc.len() - 2]["applied"]);
    assert_eq!(messages.iter().filter(|m| m.contains("the MPC gave no command")).count(), 1, "{messages:?}");
}
