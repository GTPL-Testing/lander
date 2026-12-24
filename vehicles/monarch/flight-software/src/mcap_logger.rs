use std::fs::File;
use std::io::BufWriter;
use std::collections::BTreeMap;
use mcap::{Writer, records::MessageHeader};
use crate::state::{SensorData, VehicleState, FlightPhase};
use serde::Serialize;

#[derive(Serialize, Clone)]
pub struct VehicleStateLog {
    pub position: [f64; 3],
    pub velocity: [f64; 3],
    pub attitude_euler: [f64; 3], // roll, pitch, yaw
    pub attitude_quat: [f64; 4],  // x, y, z, w
    pub angular_velocity: [f64; 3],
    pub mass: f64,
    pub dry_mass: f64,
}

#[derive(Serialize, Clone)]
pub struct ControlOutputLog {
    pub gimbal_theta: f64,
    pub gimbal_phi: f64,
    pub thrust: f64,
}

#[derive(Serialize, Clone)]
pub struct FlightPhaseLog {
    pub phase: FlightPhase,
    pub time_elapsed_s: f64,
}

/// What the navigation filter thinks of itself (`telemetry/navigation`).
#[derive(Serialize, Clone, Debug)]
pub struct NavigationLog {
    /// Estimated accelerometer bias, body axes [m/s^2].
    pub accel_bias: [f64; 3],
    /// Estimated gyro bias, body axes [rad/s].
    pub gyro_bias: [f64; 3],
    /// One standard deviation of each error state: the square roots of the covariance's diagonal.
    pub position_sigma_m: [f64; 3],
    pub velocity_sigma_m_s: [f64; 3],
    /// Rotation error about the body axes.
    pub attitude_sigma_rad: [f64; 3],
    pub accel_bias_sigma: [f64; 3],
    pub gyro_bias_sigma: [f64; 3],
    /// No fresh IMU samples (`Navigator::is_degraded`).
    pub degraded: bool,
    /// Times the position was re-opened after a run of rejected fixes.
    pub position_recoveries: u32,
}

/// One measurement offered to the navigation filter (`telemetry/navigation_updates`).
#[derive(Serialize, Clone, Debug, PartialEq)]
pub struct MeasurementLog {
    /// "gps", "uwb", "lidar" or "magnetometer".
    pub sensor: &'static str,
    /// False: refused, by the innovation gate or because the reading was unusable.
    pub fused: bool,
    /// Normalized innovation squared: how far the measurement was from the prediction, given the
    /// filter's own uncertainty. None for an unusable reading.
    pub nis: Option<f64>,
}

/// One MPC solve (`telemetry/mpc`). States are [x y z | qx qy qz qw | vx vy vz | wx wy wz] and
/// controls [theta, phi, thrust], in SI units. Positions, velocities and attitudes are in the MPC's own
/// axes: navigation axes turned by `-launch_heading_rad` about the vertical.
///
/// f32 keeps the text short: a solve is about 500 numbers, 50 times a second.
#[derive(Serialize, Clone, Debug, Default)]
pub struct MpcLog {
    pub launch_heading_rad: f64,
    /// Time from the start of the horizon to each entry of the sequences is a multiple of this [s].
    pub step_s: f64,
    pub mass_kg: f64,
    pub state: Vec<f32>,
    pub reference: Vec<Vec<f32>>,
    pub reference_control: Vec<Vec<f32>>,
    /// The planned controls. The first is what the MPC asked for; empty if the solve failed.
    pub plan: Vec<Vec<f32>>,
    /// The states the MPC expects under `plan`, starting at `state`.
    pub predicted: Vec<Vec<f32>>,
    /// What the actuators were sent, after slew limits and clamps.
    pub applied: [f64; 3],
    /// The solve gave nothing usable, so `applied` is the previous command again.
    pub held_last_command: bool,
    pub error: Option<String>,
    /// From the solver. Empty or zero for a controller that does not report them.
    pub status: String,
    pub solve_time_s: f64,
    pub iterations: usize,
    pub cost_initial: f64,
    pub cost_final: f64,
    /// Diagonals of Q, R and QN.
    pub weights_q: Vec<f32>,
    pub weights_r: Vec<f32>,
    pub weights_qn: Vec<f32>,
}

/// For the sequences in `MpcLog`.
pub fn rows(sequence: &[ndarray::Array1<f64>]) -> Vec<Vec<f32>> {
    sequence.iter().map(|row| row.iter().map(|v| *v as f32).collect()).collect()
}

#[derive(Serialize)]
struct DiagnosticsLog {
    message: String,
}

enum LogMessage {
    Sensor(u64, SensorData),
    VehicleState(u64, VehicleStateLog),
    ControlOutput(u64, ControlOutputLog),
    FlightPhase(u64, FlightPhaseLog),
    Diagnostics(u64, DiagnosticsLog),
    Navigation(u64, NavigationLog),
    Measurement(u64, MeasurementLog),
    Mpc(u64, Box<MpcLog>),
}

pub struct McapLogger {
    tx: std::sync::mpsc::Sender<LogMessage>,
    worker_join_handle: Option<std::thread::JoinHandle<()>>,
    last_logged_phase: Option<FlightPhase>,
}

impl McapLogger {
    pub fn new(path: &str) -> Result<Self, Box<dyn std::error::Error>> {
        let path_str = path.to_string();
        let (tx, rx) = std::sync::mpsc::channel::<LogMessage>();
        
        let worker_join_handle = std::thread::spawn(move || {
            let file = File::create(&path_str).expect("Failed to create MCAP file");
            let mut writer = Writer::new(BufWriter::new(file)).expect("Failed to create MCAP writer");
            
            let session_id = std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_secs().to_string())
                .unwrap_or_else(|_| "unknown".to_string());

            let mut sensor_metadata = BTreeMap::new();
            sensor_metadata.insert("sensor/imu_model".to_string(), "VectorNav VN-300".to_string());
            sensor_metadata.insert("sensor/gps_model".to_string(), "VectorNav VN-300 GNSS".to_string());
            sensor_metadata.insert("rate".to_string(), "500 Hz (raw telemetry)".to_string());
            sensor_metadata.insert("session_id".to_string(), session_id.clone());
            
            let sensor_channel = writer.add_channel(
                0,
                "telemetry/sensor_data",
                "json",
                &sensor_metadata,
            ).unwrap();
            
            let mut state_metadata = BTreeMap::new();
            state_metadata.insert("rate".to_string(), "500 Hz (fused state estimation)".to_string());
            state_metadata.insert("session_id".to_string(), session_id.clone());
            
            let state_channel = writer.add_channel(
                0,
                "telemetry/vehicle_state",
                "json",
                &state_metadata,
            ).unwrap();
            
            let mut control_metadata = BTreeMap::new();
            control_metadata.insert("rate".to_string(), "50 Hz / Event-driven".to_string());
            control_metadata.insert("notes".to_string(), "Logged on NMPC solver output or zero-thrust update, not on 500 Hz EKF ticks".to_string());
            control_metadata.insert("session_id".to_string(), session_id.clone());
            
            let control_channel = writer.add_channel(
                0,
                "telemetry/control_output",
                "json",
                &control_metadata,
            ).unwrap();
            
            let mut phase_metadata = BTreeMap::new();
            phase_metadata.insert("rate".to_string(), "On-transition".to_string());
            phase_metadata.insert("notes".to_string(), "Logged only on flight phase transitions to optimize log file volume".to_string());
            phase_metadata.insert("session_id".to_string(), session_id.clone());
            
            let phase_channel = writer.add_channel(
                0,
                "telemetry/flight_phase",
                "json",
                &phase_metadata,
            ).unwrap();
            
            let mut diagnostics_metadata = BTreeMap::new();
            diagnostics_metadata.insert("rate".to_string(), "Event-driven".to_string());
            diagnostics_metadata.insert("notes".to_string(), "Logged on FSM state transitions, trajectory updates, solver diagnostic events, and system errors".to_string());
            diagnostics_metadata.insert("session_id".to_string(), session_id.clone());
            
            let diagnostics_channel = writer.add_channel(
                0,
                "telemetry/diagnostics",
                "json",
                &diagnostics_metadata,
            ).unwrap();
            
            let mut add_channel = |topic: &str, rate: &str, notes: &str| {
                let metadata = BTreeMap::from([
                    ("rate".to_string(), rate.to_string()),
                    ("notes".to_string(), notes.to_string()),
                    ("session_id".to_string(), session_id.clone()),
                ]);
                writer.add_channel(0, topic, "json", &metadata).unwrap()
            };
            let navigation_channel = add_channel("telemetry/navigation", "50 Hz", "Filter biases and uncertainty");
            let measurement_channel = add_channel(
                "telemetry/navigation_updates",
                "Per measurement",
                "Each GPS, UWB and magnetometer measurement: fused or refused, and its NIS",
            );
            let mpc_channel = add_channel("telemetry/mpc", "Per solve (50 Hz)", "Input, plan and prediction of each MPC solve");

            let mut sequence = 0u32;

            // Loop reading from the queue and writing to disk
            while let Ok(msg) = rx.recv() {
                let (channel_id, timestamp_ns, payload) = match msg {
                    LogMessage::Sensor(t, data) => (sensor_channel, t, serde_json::to_vec(&data)),
                    LogMessage::VehicleState(t, data) => (state_channel, t, serde_json::to_vec(&data)),
                    LogMessage::ControlOutput(t, data) => (control_channel, t, serde_json::to_vec(&data)),
                    LogMessage::FlightPhase(t, data) => (phase_channel, t, serde_json::to_vec(&data)),
                    LogMessage::Diagnostics(t, data) => (diagnostics_channel, t, serde_json::to_vec(&data)),
                    LogMessage::Navigation(t, data) => (navigation_channel, t, serde_json::to_vec(&data)),
                    LogMessage::Measurement(t, data) => (measurement_channel, t, serde_json::to_vec(&data)),
                    LogMessage::Mpc(t, data) => (mpc_channel, t, serde_json::to_vec(&data)),
                };
                if let Ok(payload) = payload {
                    let header = MessageHeader { channel_id, sequence, log_time: timestamp_ns, publish_time: timestamp_ns };
                    let _ = writer.write_to_known_channel(&header, &payload);
                    sequence += 1;
                }
            }

            // Finalize writing bytes to disk
            let _ = writer.finish();
        });
        
        Ok(Self {
            tx,
            worker_join_handle: Some(worker_join_handle),
            last_logged_phase: None,
        })
    }
    
    pub fn log_sensor_data(&mut self, timestamp_ns: u64, data: &SensorData) -> Result<(), Box<dyn std::error::Error>> {
        let _ = self.tx.send(LogMessage::Sensor(timestamp_ns, data.clone()));
        Ok(())
    }
    
    pub fn log_vehicle_state(&mut self, timestamp_ns: u64, state: &VehicleState) -> Result<(), Box<dyn std::error::Error>> {
        let (roll, pitch, yaw) = state.attitude.euler_angles();
        let q = state.attitude.coords; // [x, y, z, w]
        
        let log_data = VehicleStateLog {
            position: [state.position.x, state.position.y, state.position.z],
            velocity: [state.velocity.x, state.velocity.y, state.velocity.z],
            attitude_euler: [roll, pitch, yaw],
            attitude_quat: [q.x, q.y, q.z, q.w],
            angular_velocity: [state.angular_velocity.x, state.angular_velocity.y, state.angular_velocity.z],
            mass: state.mass,
            dry_mass: state.dry_mass,
        };
        let _ = self.tx.send(LogMessage::VehicleState(timestamp_ns, log_data));
        Ok(())
    }
    
    pub fn log_control_output(
        &mut self, 
        timestamp_ns: u64, 
        gimbal_theta: f64, 
        gimbal_phi: f64, 
        thrust: f64
    ) -> Result<(), Box<dyn std::error::Error>> {
        let log_data = ControlOutputLog {
            gimbal_theta,
            gimbal_phi,
            thrust,
        };
        let _ = self.tx.send(LogMessage::ControlOutput(timestamp_ns, log_data));
        Ok(())
    }
    
    pub fn log_flight_phase(&mut self, timestamp_ns: u64, phase: FlightPhase, time_elapsed_s: f64) -> Result<(), Box<dyn std::error::Error>> {
        if Some(phase) != self.last_logged_phase {
            self.last_logged_phase = Some(phase);
            let log_data = FlightPhaseLog {
                phase,
                time_elapsed_s,
            };
            let _ = self.tx.send(LogMessage::FlightPhase(timestamp_ns, log_data));
            println!("Logged phase change to MCAP: {:?}", phase);
        }
        Ok(())
    }
    
    pub fn log_diagnostics(&mut self, timestamp_ns: u64, message: &str) -> Result<(), Box<dyn std::error::Error>> {
        let _ = self.tx.send(LogMessage::Diagnostics(timestamp_ns, DiagnosticsLog { message: message.to_string() }));
        Ok(())
    }
    
    pub fn log_navigation(&mut self, timestamp_ns: u64, log: NavigationLog) {
        let _ = self.tx.send(LogMessage::Navigation(timestamp_ns, log));
    }

    pub fn log_measurement(&mut self, timestamp_ns: u64, log: MeasurementLog) {
        let _ = self.tx.send(LogMessage::Measurement(timestamp_ns, log));
    }

    pub fn log_mpc(&mut self, timestamp_ns: u64, log: MpcLog) {
        let _ = self.tx.send(LogMessage::Mpc(timestamp_ns, Box::new(log)));
    }

    pub fn finish(mut self) -> Result<(), Box<dyn std::error::Error>> {
        drop(self.tx);
        if let Some(handle) = self.worker_join_handle.take() {
            handle.join().map_err(|_| "Failed to join logger thread")?;
        }
        Ok(())
    }
}
