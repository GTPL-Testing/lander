use crate::rocket_dynamics::*;
use crate::device_sim::*;
use crate::sloshing_sim::*;
use crate::fluid_dynamics::*;
use crate::mass_properties::MassPropertiesError;
use nalgebra::{Matrix3, Vector3, Vector4, UnitQuaternion};
use ndarray::{Array1, Array2};
use rerun::*;

impl std::fmt::Debug for Simulation {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Simulation")
            .field("current_time", &self.current_time)
            .field("start_state", &self.start_state)
            .finish()
    }
}

pub struct Simulation {
    pub rocket: Rocket,
    pub fsm: Lander::fsm::FlightStateMachine,
    pub held_control: Vector3<f64>,
    pub debug: bool,
    pub dt: f64,
    pub current_time: f64,
    pub has_exceeded_angle: bool,
    pub min_time: f64,
    pub traj_stage: i32,
    pub traj_timer: f64,
    pub start_state: String,
    pub end_state: String,
    pub end_stage: i32,
    pub rec: Option<RecordingStream>,
    /// MCAP recording of what the flight software saw and did (`--mcap`), written with
    /// Lander's own logger so the file matches a flight log.
    pub mcap: Option<Lander::mcap_logger::McapLogger>,
    /// The hardest pad contact of the descent (index into `Rocket::contact_events`) and when the first one was.
    touchdown: Option<(usize, f64)>,
    /// Attitude the hold-down clamps keep the vehicle in (start state "pad"). None once released.
    clamped: Option<UnitQuaternion<f64>>,
    /// Feed the FSW the true state instead of its navigator's estimate (MPC-only tuning)
    pub truth_state: bool,
}

/// The flight software must have cut the engine this long after the first contact [s].
const CUTOFF_LIMIT_S: f64 = 5.0;

fn impact_speed(event: &crate::contact::PhysicalContactEvent) -> f64 {
    Vector3::from(event.pre_clamp_state.velocity_world_mps).norm()
}

/// The flight binary's algorithms, with guidance's solve time simulated instead of run on a thread.
fn flight_software() -> Lander::fsm::FlightStateMachine {
    use crate::guidance_delay::{DelayedGuidance, SEARCH_DELAY_S, PLAN_DELAY_S};
    Lander::fsm::FlightStateMachine::new_with_algorithms(
        Box::new(Lander::algorithms::navigator::Navigator::new()),
        Box::new(DelayedGuidance::new(
            Lander::algorithms::guidance::FlightGuidance::new(),
            SEARCH_DELAY_S,
            PLAN_DELAY_S,
        )),
        Box::new(Lander::algorithms::control::MPC::new()),
    )
}

impl Default for Simulation {
    fn default() -> Self {
        Self {
            rocket: Rocket::default(),
            fsm: flight_software(),
            // Before the flight computer's first command: hover thrust for the mass it assumes
            held_control: Vector3::new(0.0, 0.0, vehicle::full_scale().mass.wet_kg * vehicle::G0),
            dt: 0.01,
            current_time: 0.0,
            debug: false,
            has_exceeded_angle: false,
            min_time: 10.0,
            traj_stage: 0,
            traj_timer: 0.0,
            start_state: "ascent".to_string(),
            end_state: "none".to_string(),
            end_stage: 0,
            rec: None,
            mcap: None,
            touchdown: None,
            clamped: None,
            truth_state: false,
        }
    }
}

impl Simulation {
    /// Observational reason for the most recent step returning false.
    pub fn stop_reason(&self) -> Option<&crate::contact::SimulationStopReason> {
        self.rocket.simulation_stop_reason()
    }

    /// One line describing how the run ended, for headless runs and CI logs.
    /// A touchdown counts as soft below 2 m/s vertical, 1 m/s lateral and 10 deg of tilt.
    pub fn outcome_summary(&self) -> String {
        use crate::contact::SimulationStopReason;
        let phase = self.fsm.get_state().flight_phase;
        match self.stop_reason() {
            Some(SimulationStopReason::LandedPhase) => match self.touchdown {
                Some((index, first)) => format!("{}, engine cut {:.2} s after contact", self.describe_contact(index), self.current_time - first),
                None => format!("Outcome: landed (FSM reached Landed) at t = {:.2} s, position [{:.2}, {:.2}, {:.2}] m",
                    self.current_time, self.rocket.position.x, self.rocket.position.y, self.rocket.position.z),
            },
            Some(SimulationStopReason::FlightTerminated { reason }) => {
                format!("Outcome: flight terminated at t = {:.2} s in {:?}: {}",
                    self.current_time, phase, reason.as_deref().unwrap_or("no reason given"))
            }
            Some(SimulationStopReason::PhysicalContact { event_index }) => match self.touchdown {
                Some(_) => format!("Outcome: engine still running {CUTOFF_LIMIT_S} s after contact, at t = {:.2} s in {phase:?}", self.current_time),
                None => self.describe_contact(*event_index),
            },
            None => format!("Outcome: still flying at t = {:.2} s in {:?}, position [{:.2}, {:.2}, {:.2}] m",
                self.current_time, phase, self.rocket.position.x, self.rocket.position.y, self.rocket.position.z),
        }
    }

    /// The descent's hardest contact with the pad.
    pub fn touchdown(&self) -> Option<&crate::contact::PhysicalContactEvent> {
        self.touchdown.map(|(index, _)| &self.rocket.contact_events()[index])
    }

    /// From the first contact of the descent to now [s].
    pub fn time_since_touchdown(&self) -> Option<f64> {
        self.touchdown.map(|(_, first)| self.current_time - first)
    }

    fn describe_contact(&self, index: usize) -> String {
        let event = &self.rocket.contact_events()[index];
        let v = event.pre_clamp_state.velocity_world_mps;
        let q = event.pre_clamp_state.orientation_xyzw;
        let attitude = UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(q[3], q[0], q[1], q[2]));
        let tilt = (attitude * Vector3::z()).z.clamp(-1.0, 1.0).acos().to_degrees();
        let lateral = (v[0] * v[0] + v[1] * v[1]).sqrt();
        let soft = v[2] > -2.0 && lateral < 1.0 && tilt < 10.0;
        let p = event.pre_clamp_state.position_world_m;
        format!("Outcome: {} touchdown at t = {:.2} s in {:?}: vz {:.2} m/s, lateral {:.2} m/s, tilt {:.1} deg, {:.2} m from the pad",
            if soft { "soft" } else { "hard" }, event.step_end_time_s, self.fsm.get_state().flight_phase, v[2], lateral, tilt,
            (p[0] * p[0] + p[1] * p[1]).sqrt())
    }

    /// Start clamped to the pad at `attitude`, the flight software in Standby knowing nothing about
    /// it: it has to align itself before it can be armed. The clamps release at liftoff. Call before `init`.
    pub fn start_on_pad(&mut self, attitude: UnitQuaternion<f64>) {
        self.start_state = "pad".to_string();
        // A clamped vehicle touches the ground for as long as the operator likes.
        self.min_time = f64::INFINITY;
        self.clamped = Some(attitude);
        self.hold_on_pad();
    }

    /// Hold-down clamps: at rest with the legs on the pad, so the IMU reads 1 g up. They release once
    /// the engine carries the vehicle (thrust > weight); the FSM ramps the thrust up from zero over
    /// the first fraction of a second of Ascent.
    fn hold_on_pad(&mut self) {
        use Lander::state::FlightPhase::{Armed, Ascent, Standby};
        let Some(attitude) = self.clamped else { return };
        let rocket = &mut self.rocket;
        let held = match self.fsm.get_state().flight_phase {
            Standby | Armed => true,
            Ascent => rocket.thrust_vector.z <= rocket.get_mass() * vehicle::G0,
            _ => false,
        };
        if !held {
            self.clamped = None;
            return;
        }
        rocket.position = -(attitude * rocket.com_to_ground);
        rocket.velocity = Vector3::zeros();
        rocket.accel = Vector3::zeros();
        rocket.attitude = attitude;
        rocket.ang_vel = Vector3::zeros();
        rocket.ang_accel = Vector3::zeros();
    }

    pub fn on_pad(&self) -> bool {
        self.clamped.is_some()
    }

    pub fn init(&mut self) {
        self.rocket.record_simulation_stop(None);
        if self.debug {
            // use "~/.cargo/bin/rerun --web-viewer" to run rereun viewer if "rerun --web-viewer" doesn't work
            println!("Connecting to Rerun Viewer...");

            // FIX: Use .connect_grpc() as the compiler suggested.
            // This connects to the 'rerun --web-viewer' running in your other terminal.
            self.rec = Some(
                RecordingStreamBuilder::new("rocket_sim")
                    .recording_name(format!("full-scale {}", self.start_state))
                    .connect_grpc()
                    .expect("🚨 FATAL: Failed to connect to the Rerun viewer!")
            );

            println!("Connected! Sending data...");

            let _ = crate::monarch_viz::log_model(self.rec.as_ref().unwrap(), self.rocket.com_to_ground.z);
        }

        self.has_exceeded_angle = false;

        // Position sensors hold their last reading between updates. Seed that
        // reading too, so a nonzero start does not initially report the origin.
        self.rocket.gps.last_reading.position = self.rocket.position;
        self.rocket.uwb.last_reading.position = self.rocket.position;
        
        // The flight computer starts from the true state, except on the pad (below).
        let start = Lander::state::VehicleState {
            position: self.rocket.position,
            velocity: self.rocket.velocity,
            attitude: self.rocket.attitude,
            angular_velocity: self.rocket.ang_vel,
            mass: self.rocket.get_mass(),
            dry_mass: self.rocket.get_dry_mass(),
        };
        self.fsm.initialize_with_state(start, 0.0);

        match self.start_state.as_str() {
            "ascent" => {
                // Lander's arm/launch now require preflight checks (sensor data) that cannot pass
                // before the first step, so start the scenario in Ascent directly.
                self.fsm.set_flight_phase(Lander::state::FlightPhase::Ascent, 0.0);
            }
            "hover" => {
                self.start_in_air();
                self.fsm.set_flight_phase(Lander::state::FlightPhase::Hover, 0.0);
            }
            "descent" => {
                self.start_in_air();
                self.fsm.set_flight_phase(Lander::state::FlightPhase::Descent, 0.0);
            }
            "pad" => {
                // Waiting for the alignment, then Arm and Launch (ground_station.rs, monte_carlo.rs).
                self.fsm.initialize();
            }
            _ => {
                self.fsm.set_flight_phase(Lander::state::FlightPhase::Ascent, 0.0);
            }
        }

    }

    /// A start in the air: the throttle valve is already at the hover angle.
    fn start_in_air(&mut self) {
        self.rocket.preset_hover_throttle(self.dt);
    }

    /// What the flight computer sees this tick (also used for ground-station telemetry)
    pub fn sensor_data(&self) -> Lander::state::SensorData {
        // Construct SensorData from simulated sensors
        let imu_reading = &self.rocket.imu.last_reading;
        let gps_reading = &self.rocket.gps.last_reading;
        let uwb_reading = &self.rocket.uwb.last_reading;

        Lander::state::SensorData {
            timestamp: self.current_time,
            imu_data: Some(Lander::state::ImuSample {
                mag: Some([imu_reading.mag.x, imu_reading.mag.y, imu_reading.mag.z]),
                // Stamped with when the reading was taken: the IMU (300 Hz) holds its reading
                // between samples, and the navigator predicts once per new sample.
                ..Lander::state::ImuSample::new(
                    self.rocket.imu.sample_time(),
                    [imu_reading.accel.x, imu_reading.accel.y, imu_reading.accel.z],
                    [imu_reading.gyro.x, imu_reading.gyro.y, imu_reading.gyro.z],
                )
            }),
            gps_data: Some([gps_reading.position.x, gps_reading.position.y, gps_reading.position.z]),
            // GPS (5 Hz) and UWB (5 Hz) hold their last fix between updates; their acquisition
            // times let the navigator fuse each fix once instead of every 2 ms tick.
            gps_acquired_at: Some(self.rocket.gps.sample_time()),
            uwb_acquired_at: self.rocket.uwb.acquired_at,
            uwb_data: if (self.rocket.position - self.rocket.uwb.origin).norm() <= self.rocket.uwb.range {
                Some([uwb_reading.position.x, uwb_reading.position.y, uwb_reading.position.z])
            } else {
                None
            },
            chamber_pressure: Some(self.rocket.m2_pt.last_reading.pressure_bar),
            tank_pressure: Some(self.rocket.o_pt.last_reading.pressure_bar),
        }
    }

    pub fn step(&mut self) -> bool {
        match self.try_step() {
            Ok(running) => running,
            Err(error) => {
                eprintln!("Simulation stopped: invalid mass properties: {error}");
                false
            }
        }
    }

    pub(crate) fn try_step(&mut self) -> Result<bool, MassPropertiesError> {
        if self.fsm.get_state().flight_terminated {
            self.rocket.record_simulation_stop(Some(crate::contact::SimulationStopReason::FlightTerminated {
                reason: self.fsm.get_state().termination_reason.clone(),
            }));
            println!("Simulation stopped: FSM terminated. Reason: {:?}", self.fsm.get_state().termination_reason);
            return Ok(false);
        }
        // If the FSM calls it landed above the pad, fly the drop too: it is part of the touchdown.
        let feet = self.rocket.position + self.rocket.attitude * self.rocket.com_to_ground;
        let feet_down = feet.z <= 1e-9;
        if self.fsm.get_state().flight_phase == Lander::state::FlightPhase::Landed && feet_down {
            self.rocket.record_simulation_stop(Some(crate::contact::SimulationStopReason::LandedPhase));
            println!("Simulation stopped: Lander successfully landed!");
            return Ok(false);
        }

        let mass = self.rocket.get_mass();

        if (self.current_time * 100.0).round() as usize % 100 == 0 {
            // Truth, then the flight computer's estimate of the same quantities
            let estimate = &self.fsm.get_state().vehicle_state;
            println!(
                "Time: {:.2}s | Phase: {:?} | Pos: [{:.2}, {:.2}, {:.2}] | Vel: [{:.2}, {:.2}, {:.2}] | Mass: {:.2}kg | Est pos: [{:.2}, {:.2}, {:.2}] vel: [{:.2}, {:.2}, {:.2}]",
                self.current_time,
                self.fsm.get_state().flight_phase,
                self.rocket.position.x, self.rocket.position.y, self.rocket.position.z,
                self.rocket.velocity.x, self.rocket.velocity.y, self.rocket.velocity.z,
                mass,
                estimate.position.x, estimate.position.y, estimate.position.z,
                estimate.velocity.x, estimate.velocity.y, estimate.velocity.z,
            );
        }

        let world_z_axis = self.rocket.attitude * Vector3::z();
        let cos_theta = world_z_axis.z;
        let _ = cos_theta.clamp(-1.0, 1.0).acos();
        if cos_theta < 0.965925826289 {
            self.has_exceeded_angle = true;
        }

        let sensor_data = self.sensor_data();

        if self.truth_state {
            // Stamping last_sensor_update makes the FSM skip its navigator this tick, so the MPC sees truth
            let state = self.fsm.get_state_mut();
            let vs = &mut state.vehicle_state;
            vs.position.x = self.rocket.position.x;
            vs.position.y = self.rocket.position.y;
            vs.position.z = self.rocket.position.z;
            vs.velocity.x = self.rocket.velocity.x;
            vs.velocity.y = self.rocket.velocity.y;
            vs.velocity.z = self.rocket.velocity.z;
            vs.angular_velocity.x = self.rocket.ang_vel.x;
            vs.angular_velocity.y = self.rocket.ang_vel.y;
            vs.angular_velocity.z = self.rocket.ang_vel.z;
            // Lander uses a different nalgebra version, so copy the quaternion coords [i, j, k, w] directly
            let q = &mut vs.attitude.as_mut_unchecked().coords;
            for i in 0..4 {
                q[i] = self.rocket.attitude.coords[i];
            }
            vs.mass = mass;
            state.mass = mass;
            state.last_sensor_update = self.current_time;
            state.last_position_update = self.current_time;
        }

        // Step the Flight State Machine
        let control_input_opt = self.fsm.step(&sensor_data);
        let control_input = if let Some(out) = control_input_opt {
            self.held_control = Vector3::new(out[0], out[1], out[2]);
            Vector4::new(out[0], out[1], out[2], out[3])
        } else {
            Vector4::new(self.held_control.x, self.held_control.y, self.held_control.z, 0.0)
        };

        // Record this tick to the MCAP file, if one is open
        if let Some(logger) = self.mcap.as_mut() {
            let timestamp_ns = (self.current_time * 1e9).round() as u64;
            let _ = logger.log_sensor_data(timestamp_ns, &sensor_data);
            if let Some(out) = control_input_opt {
                let _ = logger.log_control_output(timestamp_ns, out[0], out[1], out[2]);
            }
            let _ = logger.log_vehicle_state(timestamp_ns, &self.fsm.get_state().vehicle_state);
            let _ = logger.log_flight_phase(timestamp_ns, self.fsm.get_state().flight_phase, self.current_time);
        }

        let outside_forces = Vector3::new(0.0, 0.0, 0.0);
        let outside_torques = Vector3::new(0.0, 0.0, 0.0);

        if !self.rocket.step(control_input, outside_forces, outside_torques, self.dt)? {
            let index = self.rocket.contact_events().len() - 1;
            use Lander::state::FlightPhase::{Descent, Landed};
            let landing = matches!(self.fsm.get_state().flight_phase, Descent | Landed);
            if landing {
                // Keep flying: the flight software has to notice the pad and cut the engine.
                let (hardest, first) = self.touchdown.unwrap_or((index, self.current_time));
                let events = self.rocket.contact_events();
                let hardest = if impact_speed(&events[index]) > impact_speed(&events[hardest]) { index } else { hardest };
                self.touchdown = Some((hardest, first));
            }
            let cut_overdue = self.time_since_touchdown().is_some_and(|t| t > CUTOFF_LIMIT_S);
            if (cut_overdue || !landing) && self.current_time > self.min_time {
                self.rocket.record_simulation_stop(Some(crate::contact::SimulationStopReason::PhysicalContact { event_index: index }));
                return Ok(false);
            }
        }
        
        if self.debug {
            println!("Rocket State: {:?}", self.rocket.get_state());
            println!("Rocket Mass: {}", mass);
            println!("Control Input: {:?}", control_input);
            println!("Total Force: {:?}", self.rocket.debug_info.total_force);
            println!("Thrust Vector: {:?}", self.rocket.thrust_vector);

            if let Some(rec) = &self.rec {
                rec.set_duration_secs("simulation_time", self.current_time);
                let properties = self.rocket.mass_properties();
                let _ = rec.log("vehicle/estimated_mass_kg", &Scalars::new([self.fsm.get_state().mass]));
                let _ = rec.log("vehicle/plant_mass_kg", &Scalars::new([properties.mass_kg]));
                for axis in 0..3 {
                    let _ = rec.log(format!("vehicle/com_m/{axis}"), &Scalars::new([properties.center_of_mass_m[axis]]));
                    let _ = rec.log(format!("vehicle/inertia_kg_m2/{axis}"), &Scalars::new([properties.inertia_kg_m2[(axis, axis)]]));
                }
                let _ = crate::monarch_viz::log_state(rec, &self.rocket);

                if let Some(traj) = &self.fsm.get_state().trajectory_state {
                    let elapsed = self.current_time - self.fsm.get_state().trajectory_generation_time;
                    if let Err(e) = Self::plot_trajectory(rec, traj, elapsed) {
                        eprintln!("Warning: Failed to plot trajectory to Rerun: {}", e);
                    }
                }
            }
        }

        self.hold_on_pad();
        self.current_time += self.dt;
        Ok(true)
    }

    pub fn finish_sim(&mut self) -> (bool, Array1<f64>) {
        if self.debug {
            let _ = self.rocket.save_debug_to_csv("simulation.csv");

            println!("Nitrogen mass: {}", self.rocket.nitrogen_mass);
            println!("Pressurizing nitrogen mass: {}", self.rocket.pressurizing_nitrogen_mass);
            println!("Nitrous mass: {}", self.rocket.nitrous_mass);
            println!("Fuel grain mass: {}", self.rocket.fuel_grain_mass);
        }

        return (self.has_exceeded_angle, self.rocket.get_state())
    }

    pub fn plot_trajectory(
        rec: &RecordingStream, 
        traj: &Lander::algorithms::Trajectory, 
        elapsed_trajectory_time: f64
    ) -> Result<(), Box<dyn std::error::Error>> {
        let num_nodes = traj.positions.len();
        if num_nodes < 2 { return Ok(()); } // Need at least 2 points to draw a line

        // 1. Calculate the time spacing between each node
        // (Divide total flight time by the number of gaps between nodes)
        let dt = traj.time_of_flight_s / (num_nodes - 1) as f64;

        // 2. Calculate how many nodes we have already flown past
        let nodes_passed = (elapsed_trajectory_time / dt).floor() as usize;
        
        // Safety clamp to ensure we don't skip past the end of the array
        let start_index = nodes_passed.min(num_nodes - 1);

        // 3. Cast to f32 AND filter out the past using `.skip()`
        let graphics_positions: Vec<[f32; 3]> = traj.positions
            .iter()
            .skip(start_index) // 🚀 MAGIC: Ignores the first N elements!
            .map(|p| [p[0] as f32, p[1] as f32, p[2] as f32])
            .collect();

        // If we only have 1 point left, we can't draw a line, so just exit cleanly
        if graphics_positions.len() < 2 {
            return Ok(());
        }

        // 4. Log the future path
        rec.log(
            "rocket/trajectory/path",
            &LineStrips3D::new([graphics_positions.clone()])
                .with_colors([Color::from_rgb(0, 150, 255)]) 
                .with_radii([0.05]), 
        )?;

        // 5. Log the future nodes
        rec.log(
            "rocket/trajectory/nodes",
            &Points3D::new(graphics_positions)
                .with_colors([Color::from_rgb(255, 100, 0)]) 
                .with_radii([0.1]), // Beautiful, small dots
        )?;

        Ok(())
    }
}
