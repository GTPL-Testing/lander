use Lander::actuators::{ActuatorCommand, ActuatorSink, LoggingActuatorSink};
use Lander::algorithms::control::MPC;
use Lander::algorithms::guidance::{AsyncGuidance, FlightGuidance};
use Lander::algorithms::navigator::Navigator;
use Lander::gps::{PadGps, PadPhase};
use Lander::hardware::{config::HardwareConfig, HardwareOutputs, LinuxPins};
use Lander::fsm::FlightStateMachine;
use Lander::timing::LoopTimer;
use Lander::state::{self, SensorData};
use Lander::telemetry::{self, GroundLink};
use Lander::imu_serial::{self, Vn300Config};
use Lander::state::IMU_TIMEOUT_S;
use imu::{Imu, Mounting};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver};

fn spawn_stdin_channel() -> Receiver<String> {
    let (tx, rx) = mpsc::channel();
    std::thread::spawn(move || {
        let stdin = std::io::stdin();
        let mut line = String::new();
        // Ok(0): standard input is closed, as under systemd. The ground station still works.
        while stdin.read_line(&mut line).is_ok_and(|n| n > 0) {
            let cmd = line.trim().to_lowercase();
            if !cmd.is_empty() {
                let _ = tx.send(cmd);
            }
            line.clear();
        }
    });
    rx
}

/// Set by Ctrl-C and `kill`: abort, make the outputs safe, exit.
static STOP: AtomicBool = AtomicBool::new(false);

#[cfg(unix)]
fn catch_signals() {
    extern "C" fn stop(_: libc::c_int) {
        STOP.store(true, Ordering::Relaxed);
    }
    // SAFETY: the handler only stores to an atomic.
    unsafe {
        let handler = stop as extern "C" fn(libc::c_int) as libc::sighandler_t;
        libc::signal(libc::SIGINT, handler);
        libc::signal(libc::SIGTERM, handler);
        // A dropped SSH session must not end the flight (see also `Console`).
        libc::signal(libc::SIGHUP, libc::SIG_IGN);
    }
}

#[cfg(not(unix))]
fn catch_signals() {}

pub struct Clock {
    start_time: std::time::Instant,
}

impl Clock {
    pub fn new() -> Self {
        Self {
            start_time: std::time::Instant::now(),
        }
    }

    pub fn elapsed_secs(&self) -> f64 {
        self.start_time.elapsed().as_secs_f64()
    }
}

#[cfg(target_os = "linux")]
fn configure_realtime_priority() {
    unsafe {
        let thread_id = libc::pthread_self();
        let mut param: libc::sched_param = std::mem::zeroed();
        param.sched_priority = 80;
        
        let result = libc::pthread_setschedparam(
            thread_id,
            libc::SCHED_FIFO,
            &param,
        );
        
        if result == 0 {
            println!("Successfully set thread scheduling to real-time SCHED_FIFO (priority 80)");
        } else {
            println!(
                "[Warning] Failed to set real-time thread scheduling (error code: {}). \
                Run with administrative privileges (sudo/CAP_SYS_NICE) for deterministic timing.",
                result
            );
        }
    }
}

#[cfg(not(target_os = "linux"))]
fn configure_realtime_priority() {
    println!(
        "[Warning] Real-time thread scheduling is only supported on Linux targets. \
        Running under default OS scheduler."
    );
}

/// UDP port for the ground-station link: first CLI argument, else env `GS_PORT`, else 8888.
fn ground_link_port() -> u16 {
    std::env::args().nth(1).and_then(|p| p.parse().ok())
        .or_else(|| std::env::var("GS_PORT").ok().and_then(|p| p.parse().ok()))
        .unwrap_or(gs_protocol::DEFAULT_VEHICLE_PORT)
}

/// IMU degrees of freedom from env `IMU_DOF`: 9 (accel + gyro + magnetometer, default) or 6, which
/// drops the VN-300's magnetometer readings so the navigator runs without its magnetometer update.
fn imu_six_dof() -> bool {
    match std::env::var("IMU_DOF").ok().as_deref().map(str::trim) {
        None | Some("") | Some("9") => false,
        Some("6") => true,
        Some(other) => {
            println!("[Warning] IMU_DOF='{}' is not 6 or 9. Using 9-DOF.", other);
            false
        }
    }
}

fn main() -> std::process::ExitCode {
    catch_signals();
    // Declared first, so it outlives the outputs: making them safe may print.
    let _console = match Lander::console::Console::start() {
        Ok(console) => console,
        Err(e) => {
            eprintln!("Could not detach the flight loop from the terminal: {e}");
            return std::process::ExitCode::FAILURE;
        }
    };
    configure_realtime_priority();
    println!("Lander Flight State Machine Starting...");
    println!("Interactive console commands: 'arm', 'disarm', 'launch', 'abort'");
    
    let vehicle = vehicle::full_scale();
    let hardware = match HardwareConfig::load(vehicle.tvc.max_gimbal_deg, vehicle.propulsion.max_thrust_n) {
        Ok(hardware) => hardware,
        Err(e) => {
            eprintln!("Hardware configuration refused: {e}");
            return std::process::ExitCode::FAILURE;
        }
    };
    let site = &hardware.navigation;
    let mut navigator = Navigator::new();
    match site.mag_field_enu_t {
        Some(field) => navigator.config_mut().mag_field_enu_t = field,
        None => println!("[Warning] No magnetic field for this site in hardware.toml: using the simulator's."),
    }
    if let Some(offset) = site.gps_antenna_offset_m {
        navigator.config_mut().gps_antenna_offset_m = offset;
    }
    if let Some(heading) = site.known_heading_deg {
        // Given because the field on the pad is bent. Fusing it would pull the heading off again, and
        // back once the vehicle has climbed away. The gyro alone holds it for a flight.
        println!("Surveyed heading {heading:.1} deg: the magnetometer is not used.");
        navigator.config_mut().use_magnetometer = false;
    }
    let mut pad_gps = PadGps::new(navigator.config().gps_antenna_offset_m);

    // Guidance (LCvx up, CoP-SOCP down) solves on its own thread so a slow solve never stalls the 500 Hz loop.
    let mut fsm = FlightStateMachine::new_with_algorithms(
        Box::new(navigator),
        Box::new(AsyncGuidance::new(FlightGuidance::new())),
        Box::new(MPC::new()),
    );
    fsm.initialize();

    fsm.aligner_mut().known_heading_deg = site.known_heading_deg;

    // Claiming the outputs puts them in their safe state.
    let mut outputs = HardwareOutputs::open(&hardware, &mut LinuxPins);
    outputs.notes.iter().for_each(|note| println!("{note}"));
    for fault in outputs.faults() {
        println!("[Warning] {fault}");
    }
    fsm.get_state_mut().connected_valves = Some(outputs.connected_valves().map(str::to_string).collect());
    let mut printed_commands = LoggingActuatorSink::new();

    let stdin_rx = spawn_stdin_channel();
    
    let clock = Clock::new();
    
    // Every flight is recorded; the FSM logs each step() itself. Unique name per run.
    let timestamp = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    let log_filename = format!("flight_log_{}.mcap", timestamp);
    fsm.start_recording(&log_filename).expect("Failed to initialize MCAP logger");
    println!("Logging telemetry to {}", log_filename);

    // The VN-300 on its serial port (settings: see Lander::imu_serial). Without it the FSM gets no IMU
    // samples and terminates the flight after IMU_TIMEOUT_S, as it would for a sensor failure in flight.
    let mut vn300_cfg = Vn300Config::from_env();
    if let Some(rotation) = site.vn300_mounting {
        vn300_cfg.mounting = Mounting { rotation };
    }
    let mut imu_source = match imu_serial::open_vn300(&vn300_cfg) {
        Ok(vn300) => {
            println!("IMU: {} on {} at {} baud", vn300.info().model, vn300_cfg.port, vn300_cfg.baud);
            Some(vn300)
        }
        Err(e) => {
            let msg = format!(
                "[Warning] VN-300 unavailable: {}. Set VN300_PORT to its serial device. Without an IMU the flight terminates after {:.1}s.",
                e, IMU_TIMEOUT_S
            );
            println!("{}", msg);
            fsm.record_diagnostic(0.0, &msg);
            None
        }
    };
    let six_dof = imu_six_dof();
    if six_dof {
        println!("IMU_DOF=6: magnetometer readings are dropped");
    }
    let mut imu_error_reported = false;
    let mut last_fix = None;
    let mut next_imu_stats_time = 10.0;
        
    // Ground-station link. Telemetry is a convenience, never a reason not to fly.
    let port = ground_link_port();
    let mut ground_link = match GroundLink::bind(port, gs_protocol::Source::Vehicle) {
        Ok(link) => {
            println!("Ground-station link listening on UDP port {}", port);
            Some(link)
        }
        Err(e) => {
            println!("[Warning] Could not bind ground-station link on UDP port {}: {}. Continuing without telemetry.", port, e);
            None
        }
    };

    // TODO(hardware): the chamber and tank pressure transducers have no driver, because how they reach
    // the flight computer is not recorded. Their readings stay None (never zeros), and the preflight
    // checks refuse to arm without them.
    println!("[Warning] No pressure sources connected: arming stays blocked.");

    println!("FSM running...");

    let mut timer = LoopTimer::new(500.0, std::time::Instant::now());
    let mut next_timing_report = 10.0;

    loop {
        timer.begin(std::time::Instant::now());
        let mission_time = clock.elapsed_secs();

        if STOP.load(Ordering::Relaxed) {
            fsm.abort(mission_time);
        }

        // Check for stdin commands
        if let Ok(cmd) = stdin_rx.try_recv() {
            match cmd.as_str() {
                "arm" => {
                    if let Err(e) = fsm.arm(mission_time) {
                        println!("{}", e);
                    }
                }
                "disarm" => fsm.disarm(mission_time),
                "launch" => {
                    if let Err(e) = fsm.launch(mission_time) {
                        println!("{}", e);
                    }
                }
                "abort" => fsm.abort(mission_time),
                _ => println!("Unknown command: '{}' (valid: 'arm', 'disarm', 'launch', 'abort')", cmd),
            }
        }

        // Ground-station commands (non-blocking; interlocks are enforced in Lander::telemetry)
        if let Some(link) = ground_link.as_mut() {
            link.handle_commands(&mut fsm, mission_time);
        }

        // IMU: the newest sample, if one arrived since the last tick.
        // No new sample this tick (Ok(None)) and a read error both pass None. The FSM holds the last valid
        // sample and only terminates once none has arrived for IMU_TIMEOUT_S. The raw sample is logged
        // below as received, NaN/Inf included; the FSM keeps invalid samples away from the algorithms.
        let mut imu_data = match imu_source.as_mut().map(|vn300| vn300.read(mission_time)) {
            Some(Ok(sample)) => {
                imu_error_reported = false;
                sample
            }
            Some(Err(e)) => {
                // Once per failure episode, not every 2 ms tick.
                if !imu_error_reported {
                    imu_error_reported = true;
                    let msg = format!("IMU read failed: {}", e);
                    println!("{}", msg);
                    fsm.record_diagnostic(mission_time, &msg);
                }
                None
            }
            None => None,
        };
        if six_dof {
            if let Some(sample) = imu_data.as_mut() {
                sample.mag = None;
            }
        }

        // GPS: the VN-300's own receiver, relative to where the vehicle stood on the pad.
        let fix = imu_source.as_mut().and_then(|vn300| sensors::Gnss::read(vn300, mission_time).ok().flatten());
        if fix.is_some() {
            last_fix = fix;
        }
        let gps = fix.and_then(|fix| {
            let state = fsm.get_state();
            let phase = match (state.flight_phase, state.aligned) {
                (state::FlightPhase::Standby, true) => PadPhase::Standing(state.vehicle_state.attitude),
                (state::FlightPhase::Standby, false) => PadPhase::NotReady,
                _ => PadPhase::Frozen,
            };
            pad_gps.update(&fix, phase)
        });

        // VN-300 link health every 10 s: packet count, CRC failures, configuration mismatches.
        if let Some(vn300) = imu_source.as_ref() {
            if mission_time >= next_imu_stats_time {
                next_imu_stats_time += 10.0;
                let st = vn300.stats();
                let msg = format!(
                    "VN-300 link: {} packets, {} superseded, {} CRC errors, {} unsupported, {} incomplete, {} bytes skipped",
                    st.packets, st.superseded, st.crc_errors, st.unsupported, st.incomplete, st.bytes_skipped
                );
                println!("{}", msg);
                fsm.record_diagnostic(mission_time, &msg);
                let msg = match &last_fix {
                    None => "GPS: nothing from the VN-300 yet".to_string(),
                    Some(fix) => format!(
                        "GPS: {:.1} s ago, 3D fix {}, satellites {:?}, sigma north/east/down {:?} m, age when sent {:?} s",
                        mission_time - fix.received_s, fix.is_3d, fix.num_sats, fix.sigma_ned_m, fix.age_s
                    ),
                };
                println!("{}", msg);
                fsm.record_diagnostic(mission_time, &msg);
            }
        }
        // Only measurements that arrived this tick are passed on; nothing is made up.
        let sensor_data = SensorData {
            timestamp: mission_time,
            imu_data,
            gps_data: gps.map(|fix| fix.position),
            gps_acquired_at: gps.map(|fix| fix.measured_s),
            uwb_acquired_at: None,
            uwb_data: None,
            lidar: None,
            chamber_pressure: None,
            tank_pressure: None,
        };

        let faults = outputs.faults();
        if fsm.get_state().output_faults != faults {
            fsm.get_state_mut().output_faults = faults;
        }

        // Step the flight state machine (also writes this tick to the MCAP recording)
        let control_output = fsm.step(&sensor_data);
        let command = ActuatorCommand::from_step(control_output);
        if control_output.is_some() {
            outputs.set_valves(&fsm.get_state().valve_overrides);
            outputs.apply(&command, mission_time);
        } else {
            outputs.safe(mission_time);
        }
        if !outputs.any_connected() {
            printed_commands.apply(&command, mission_time);
        }

        // Drain FSM diagnostic messages once for the ground station (step() already recorded them)
        let diagnostics: Vec<String> = fsm.take_diagnostics();

        let flight_over = fsm.get_state().flight_terminated || fsm.get_state().flight_phase == state::FlightPhase::Landed;
        if let Some(link) = ground_link.as_mut() {
            link.publish_events(&diagnostics, mission_time);
            link.publish_stand(telemetry::build_stand_telemetry(&fsm, &sensor_data, link.source(), mission_time));
            if flight_over {
                // The loop exits below: send the end state now, whatever the 50 Hz limiter says
                link.send_flight(&fsm, &sensor_data, None, mission_time);
            } else {
                link.publish(&fsm, &sensor_data, None, mission_time);
            }
        }
        
        if fsm.get_state().flight_terminated {
            outputs.safe(mission_time);
            let reason = fsm.get_state().termination_reason.clone().unwrap_or_else(|| "Unknown".to_string());
            let msg = format!("Flight terminated - zeroing controls. Reason: {}", reason);
            println!("{}", msg);
            fsm.record_diagnostic(mission_time, &msg);
            break;
        }
        
        if fsm.get_state().flight_phase == state::FlightPhase::Landed {
            outputs.safe(mission_time);
            println!("Landed successfully at {:.2}m altitude!", fsm.get_state().vehicle_state.position.z);
            fsm.record_diagnostic(mission_time, "Landed successfully!");
            break;
        }
        
        // Loop timing: sleep to the next absolute 2 ms deadline (std::time::Instant is the
        // monotonic OS clock) and report overruns every 10 s.
        if mission_time >= next_timing_report {
            next_timing_report += 10.0;
            let stats = timer.take_stats();
            if stats.overruns > 0 {
                let msg = format!(
                    "Loop timing: {} of {} ticks overran the {:.1} ms period ({} skipped), longest {:.2} ms",
                    stats.overruns, stats.ticks, timer.period().as_secs_f64() * 1e3, stats.skipped, stats.max_work_s * 1e3
                );
                println!("{}", msg);
                fsm.record_diagnostic(mission_time, &msg);
            }
        }
        let sleep = timer.end(std::time::Instant::now());
        if !sleep.is_zero() {
            std::thread::sleep(sleep);
        }
    }

    outputs.safe(clock.elapsed_secs());
    // Finish logging and flush
    let _ = fsm.stop_recording();
    if outputs.any_connected() && !STOP.load(Ordering::Relaxed) {
        // The kernel does not promise what a GPIO line does once nobody holds it.
        println!("Holding the outputs safe. 'quit' or Ctrl-C lets go of them and exits.");
        while !STOP.load(Ordering::Relaxed) && !stdin_rx.try_iter().any(|line| line == "quit") {
            std::thread::sleep(std::time::Duration::from_millis(50));
        }
    }
    println!("FSM execution ended");
    std::process::ExitCode::SUCCESS
}
