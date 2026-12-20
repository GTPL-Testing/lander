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
