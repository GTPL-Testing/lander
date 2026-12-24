use nalgebra::{Matrix3, Vector2, Vector3, Vector4, UnitQuaternion, Quaternion};

use crate::device_sim::*;
use crate::sloshing_sim::*;
use crate::fluid_dynamics::*;
use crate::wind_sim::*;
use crate::aero_tables::*;
use crate::mass_properties::{Assembly, Component, MassProperties, MassPropertiesError, Shape};
use ndarray::{Array1, Array2, array};
use std::error::Error;
use std::fs::File;
use crate::contact::{PhysicalContactEvent, PhysicalContactReason, PhysicalTruthState, SimulationStopReason};

#[derive(Debug, Clone)]
pub struct Rocket {
    pub position: Vector3<f64>,
    pub velocity: Vector3<f64>,
    pub accel: Vector3<f64>,
    
    pub attitude: UnitQuaternion<f64>,
    pub ang_vel: Vector3<f64>,
    pub ang_accel: Vector3<f64>,

    pub nitrogen_mass: f64,
    starting_nitrogen_mass: f64,
    nitrogen_tank_offset: Vector3<f64>,
    pub pressurizing_nitrogen_mass: f64,
    pub nitrous_mass: f64,
    pub nitrous_tank_offset: Vector3<f64>,
    pub fuel_grain_mass: f64,
    starting_fuel_grain_mass: f64,
    pub frame_com_to_gimbal: Vector3<f64>,
    pub gimbal_to_tvc_com: Vector3<f64>,
    pub nitrous_tank_radius: f64,
    pub nitrous_tank_length: f64,
    pub nitrous_level: f64,

    // Fixed hardware, the moving engine, and the last combined properties.
    assembly: Assembly,
    dry_engine: Component,
    nitrogen_inertia_at_start: Matrix3<f64>,
    fuel_inertia_at_start: Matrix3<f64>,
    mass_properties: MassProperties,

    pub tvc_range: f64,
    pub tvc: TVC,

    pub rcs: RCS,

    // Propellant Feed System Valves
    pub fill_mv: Valve,  // Fill valve (entry to lander tanks — irrelevant in flight)
    pub r_mv: Valve,     // Regulator isolation valve (N2 storage → N2O run tank)
    pub rcs1_mv: Valve,  // RCS thruster pair 1 (controls one roll direction)
    pub rcs2_mv: Valve,  // RCS thruster pair 2 (controls opposite roll direction)
    pub o_iso: Valve,    // Oxidizer isolation valve (N2O run tank → MTV/engine)
    pub o_vnt: Valve,    // Oxidizer vent valve (relieves run tank pressure)

    pub thrust_vector: Vector3<f64>,

    pub imu: IMU,
    pub gps: GPS,
    pub uwb: UWB,

    // Pressure Transducers
    pub m2_pt: PressureTransducer,  // After MTV, before check valve
    pub o_pt: PressureTransducer,   // After N2O run tank, before vent
    pub oa_pt: PressureTransducer,  // Before N2O run tank, after r_mv

    pub sloshing_model: SloshModel,

    pub thermo_fluid_solver: ThermoFluidSolver,
    pub nitrous_m_dot: f64,

    pub com_to_ground: Vector3<f64>, // Distance from center of mass to ground (for ground interaction)

    // Optional wind model — None means no wind (clean-air baseline)
    pub wind_model: Option<WindModel>,

    // Optional aerodynamic lookup table — None falls back to the hard-coded drag model.
    pub aero_table: Option<AeroTable>,

    // Distance from the rocket's body-frame origin (frame CoM reference) to the
    // physical nose tip, as a 3D vector.
    // Used to convert the center of pressure to rocket body frame coordinates.
    pub nose_offset: Vector3<f64>,

    system_time: f64,

    contact_events: Vec<PhysicalContactEvent>,
    simulation_stop_reason: Option<SimulationStopReason>,

    pub debug_info: RocketDebugInfo,
}

struct PropellantState {
    nitrogen_kg: f64,
    ullage_nitrogen_kg: f64,
    nitrous_kg: f64,
    fuel_kg: f64,
    fill_height_m: f64,
}

#[derive(Debug, Clone)]
pub struct RocketDebugInfo{
    pub thrust_torque: Vector3<f64>,
    pub total_force: Vector3<f64>,
    pub total_torque: Vector3<f64>,
    pub times: Vec<f64>,
    pub com_offsets: Vec<Vector3<f64>>,
    pub mois: Vec<Matrix3<f64>>,
    pub thrusts: Vec<Vector3<f64>>,
    pub slosh_forces: Vec<Vector3<f64>>,
    pub nitrous_m_dots: Vec<f64>,
    pub valve_angles: Vec<f64>,
    pub chamber_pressures: Vec<f64>,
    pub of_ratios: Vec<f64>,
    pub isps: Vec<f64>,
    pub cstars: Vec<f64>,
    pub port_ds: Vec<f64>,
    pub fuel_masses: Vec<f64>,
    pub nitrous_masses: Vec<f64>,
    pub nitrogen_n2_tank_masses: Vec<f64>,
    pub nitrogen_n2o_tank_masses: Vec<f64>,
    pub wind_vels: Vec<Vector3<f64>>, // Wind velocity applied this tick [m/s], world frame
    pub aero_drags: Vec<Vector3<f64>>, // Drag force applied this tick, body frame [N]
    pub aero_moments: Vec<Vector3<f64>>, // Aerodynamic moment (r_lever × F_drag), body frame [N·m]
    pub attitudes: Vec<UnitQuaternion<f64>>,
    pub imu_readings: Vec<IMUReading>,
    pub gps_readings: Vec<GPSReading>,
    pub uwb_readings: Vec<UWBReading>,
    pub m2_pt_readings: Vec<PTReading>,
    pub o_pt_readings: Vec<PTReading>,
    pub oa_pt_readings: Vec<PTReading>,
}

impl RocketDebugInfo {
    pub fn default() -> Self {
        Self {
            thrust_torque: Vector3::zeros(),
            total_force: Vector3::zeros(),
            total_torque: Vector3::zeros(),
            times: Vec::new(),
            com_offsets: Vec::new(),
            mois: Vec::new(),
            thrusts: Vec::new(),
            slosh_forces: Vec::new(),
            nitrous_m_dots: Vec::new(),
            valve_angles: Vec::new(),
            chamber_pressures: Vec::new(),
            of_ratios: Vec::new(),
            isps: Vec::new(),
            cstars: Vec::new(),
            port_ds: Vec::new(),
            fuel_masses: Vec::new(),
            nitrous_masses: Vec::new(),
            nitrogen_n2_tank_masses: Vec::new(),
            nitrogen_n2o_tank_masses: Vec::new(),
            wind_vels: Vec::new(),
            aero_drags: Vec::new(),
            aero_moments: Vec::new(),
            attitudes: Vec::new(),
            imu_readings: Vec::new(),
            gps_readings: Vec::new(),
            uwb_readings: Vec::new(),
            m2_pt_readings: Vec::new(),
            o_pt_readings: Vec::new(),
            oa_pt_readings: Vec::new(),
        }
    }
}

fn mass_fraction(mass_kg: f64, initial_mass_kg: f64) -> f64 {
    if initial_mass_kg > 0.0 {
        mass_kg / initial_mass_kg
    } else {
        0.0
    }
}

impl Rocket {
    pub fn new(position: Vector3<f64>, velocity: Vector3<f64>, accel: Vector3<f64>, attitude: UnitQuaternion<f64>, ang_vel: Vector3<f64>, ang_accel: Vector3<f64>, frame_mass: f64, nitrogen_tank_empty_mass: f64, starting_nitrogen_mass: f64, nitrogen_tank_offset: Vector3<f64>, nitrous_tank_empty_mass: f64, starting_pressurizing_nitrogen_mass: f64, starting_nitrous_mass: f64, nitrous_tank_offset: Vector3<f64>, tvc_module_empty_mass: f64, starting_fuel_grain_mass: f64, frame_com_to_gimbal: Vector3<f64>, gimbal_to_tvc_com: Vector3<f64>, frame_moi: Matrix3<f64>, dry_nitrogen_moi: Matrix3<f64>, wet_nitrogen_moi: Matrix3<f64>, nitrous_tank_radius: f64, nitrous_tank_length: f64, nitrous_level: f64, dry_nitrous_moi: Matrix3<f64>, dry_tvc_moi: Matrix3<f64>, wet_tvc_moi: Matrix3<f64>, tvc_range: f64, tvc: TVC, rcs: RCS, fill_mv: Valve, r_mv: Valve, rcs1_mv: Valve, rcs2_mv: Valve, o_iso: Valve, o_vnt: Valve, imu: IMU, gps: GPS, uwb: UWB, m2_pt: PressureTransducer, o_pt: PressureTransducer, oa_pt: PressureTransducer, sloshing_model: SloshModel, thermo_fluid_solver: ThermoFluidSolver, com_to_ground: Vector3<f64>, wind_model: Option<WindModel>, aero_table: Option<AeroTable>, nose_offset: Vector3<f64>) -> Self {
        let custom = |name, mass_kg, position_m, inertia_kg_m2| {
            Component::new(name, mass_kg, Shape::Custom { inertia_kg_m2 }, position_m)
                .expect("valid rocket hardware component")
        };
        let frame = custom("frame", frame_mass, Vector3::zeros(), frame_moi);
        let mut assembly = Assembly::new(frame).expect("frame at the assembly origin");
        assembly.add_component(custom(
            "nitrogen tank shell", nitrogen_tank_empty_mass, nitrogen_tank_offset, dry_nitrogen_moi,
        )).expect("valid nitrogen tank shell mass");
        assembly.add_component(custom(
            "nitrous tank shell", nitrous_tank_empty_mass, nitrous_tank_offset, dry_nitrous_moi,
        )).expect("valid nitrous tank shell mass");
        let dry_engine = custom(
            "engine hardware", tvc_module_empty_mass, frame_com_to_gimbal + gimbal_to_tvc_com, dry_tvc_moi,
        );

        let mut rocket = Self {
            position,
            velocity,
            accel,
            attitude,
            ang_vel,
            ang_accel,
            nitrogen_mass: starting_nitrogen_mass,
            starting_nitrogen_mass,
            nitrogen_tank_offset,
            pressurizing_nitrogen_mass: starting_pressurizing_nitrogen_mass,
            nitrous_mass: starting_nitrous_mass,
            nitrous_tank_offset,
            fuel_grain_mass: starting_fuel_grain_mass,
            starting_fuel_grain_mass,
            frame_com_to_gimbal,
            gimbal_to_tvc_com,
            nitrous_tank_radius,
            nitrous_tank_length,
            nitrous_level,
            assembly,
            dry_engine,
            nitrogen_inertia_at_start: wet_nitrogen_moi - dry_nitrogen_moi,
            fuel_inertia_at_start: wet_tvc_moi - dry_tvc_moi,
            mass_properties: MassProperties {
                mass_kg: 0.0,
                center_of_mass_m: Vector3::zeros(),
                inertia_kg_m2: Matrix3::zeros(),
            },
            tvc_range,
            tvc,
            rcs,
            fill_mv,
            r_mv,
            rcs1_mv,
            rcs2_mv,
            o_iso,
            o_vnt,
            thrust_vector: Vector3::zeros(),
            imu,
            gps,
            uwb,
            m2_pt,
            o_pt,
            oa_pt,
            sloshing_model,
            thermo_fluid_solver,
            nitrous_m_dot: 0.0,
            com_to_ground,
            wind_model,
            aero_table,
            nose_offset,
            system_time: 0.0,
            contact_events: Vec::new(),
            simulation_stop_reason: None,
            debug_info: RocketDebugInfo::default(),
        };

        rocket.imu.update(rocket.accel, rocket.ang_vel, rocket.attitude, rocket.system_time);
        rocket.gps.update(rocket.position, rocket.system_time);
        rocket.uwb.update(rocket.position, rocket.system_time);

        rocket.mass_properties = rocket.calculate_mass_properties(
            UnitQuaternion::identity(),
            &PropellantState {
                nitrogen_kg: starting_nitrogen_mass,
                ullage_nitrogen_kg: starting_pressurizing_nitrogen_mass,
                nitrous_kg: starting_nitrous_mass,
                fuel_kg: starting_fuel_grain_mass,
                fill_height_m: nitrous_level,
            },
        ).expect("valid starting rocket mass properties");

        rocket
    }

    pub fn default() -> Self {
        let position = Vector3::new(0.0, 0.0, 0.0);
        let velocity = Vector3::new(0.0, 0.0, 0.0);
        let acceleration = Vector3::new(0.0, 0.0, 0.0);
        let attitude = UnitQuaternion::identity();
        let angular_velocity = Vector3::new(0.0, 0.0, 0.0);
        let angular_acceleration = Vector3::new(0.0, 0.0, 0.0);

        // The propellant state starts where the fluid model says it is: the run tank geometry,
        // liquid level, ullage N2 and fuel grain all come from ThermoFluidParameters.
        let thermo_fluid_solver = ThermoFluidSolver::default();
        let total_nitrogen_mass = 5.0;
        let starting_nitrous_mass = 16.0;

        let frame_mass = 15.66;
        let nitrogen_tank_empty_mass = 15.6;
        let nitrogen_tank_offset = Vector3::new(-0.02, -0.01, 0.76);
        let nitrous_tank_empty_mass = 15.86;
        // The run tank ullage is at the regulator set point before launch; the rest is in storage
        let ullage_volume = thermo_fluid_solver.parameters.runtank_vol
            - starting_nitrous_mass / thermo_fluid_solver.n2o_density();
        let starting_pressurizing_nitrogen_mass = ullage_volume * thermo_fluid_solver.n2_density();
        let starting_nitrogen_mass = total_nitrogen_mass - starting_pressurizing_nitrogen_mass;
        let nitrous_tank_offset = Vector3::new(-0.02, -0.01, 0.592);
        let tvc_module_empty_mass = 8.76;
        let starting_fuel_grain_mass = thermo_fluid_solver.fuel_grain_mass();
        let frame_com_to_gimbal = Vector3::new(-0.02, -0.01, -0.24);
        let gimbal_to_tvc_com = Vector3::new(0.0, 0.0, -0.25);
        
        let frame_moi = Matrix3::new(6.65, 0.35, -0.02,
                                    0.35, 6.65, -0.02,
                                    -0.02, -0.02, 2.3);
        let dry_nitrogen_moi = Matrix3::new(0.9275, 0.0, 0.0,
                                            0.0, 0.9275, 0.0,
                                            0.0, 0.0, 1.055);
        let wet_nitrogen_moi = Matrix3::new(1.0075, 0.0, 0.0,
                                            0.0, 1.0075, 0.0,
                                            0.0, 0.0, 1.055);
        let nitrous_tank_radius = thermo_fluid_solver.parameters.tank_radius();
        let nitrous_tank_length = thermo_fluid_solver.parameters.tank_length();
        let nitrous_level = thermo_fluid_solver.n2o_level(starting_nitrous_mass);
        let dry_nitrous_moi = Matrix3::new(1.31, 0.0, 0.0,
                                            0.0, 1.31, 0.0,
                                            0.0, 0.0, 0.21);
        let dry_tvc_moi = Matrix3::new(0.64, 0.0, 0.0,
                                        0.0, 0.64, 0.0,
                                        0.0, 0.0, 0.06);
        let wet_tvc_moi = Matrix3::new(0.84, 0.0, 0.0,
                                        0.0, 0.84, 0.0,
                                        0.0, 0.0, 0.07);
        let tvc_range = 15_f64.to_radians();

        
        let tvc = TVC::default();

        let rcs = RCS::default();

        let imu = IMU::default();
        
        let gps = GPS::default();

        let uwb = UWB::default();

        // Pressure Transducers
        let m2_pt = PressureTransducer::default_with_label("m2-pt");
        let o_pt = PressureTransducer::default_with_label("o-pt");
        let oa_pt = PressureTransducer::default_with_label("oa-pt");

        // Propellant Feed System Valves — default operational states for flight
        let fill_mv = Valve::new(false);   // Closed in flight (only used during ground fill)
        let r_mv = Valve::new(true);       // Open: allows N2 to pressurize the N2O tank
        let rcs1_mv = Valve::new(false);   // Closed by default: responsive to roll commands
        let rcs2_mv = Valve::new(false);   // Closed by default: responsive to roll commands
        let o_iso = Valve::new(true);      // Open: allows N2O to flow to engine
        let o_vnt = Valve::new(false);     // Closed: only opens to relieve excess pressure

        // Same run tank as the fluid model and mass properties
        let slosh_model = SloshModel::new(
            TankConfig::new(nitrous_tank_radius, nitrous_tank_length, thermo_fluid_solver.n2o_density(), vehicle::G0),
            SloshParams::default(),
            nitrous_level / nitrous_tank_length,
            SloshState::default(),
        );

        let com_to_ground = Vector3::new(0.0, 0.0, -1.5);

        // let wind_model = Some(WindModel::default());
        let wind_model = None;

        let aero_table = AeroTable::default();

        let nose_offset = Vector3::new(0.0, 0.0, 1.5); // TODO: change this to a proper value once frame is re-cadded

        Self::new(position, velocity, acceleration, attitude, angular_velocity, angular_acceleration, frame_mass, nitrogen_tank_empty_mass, starting_nitrogen_mass, nitrogen_tank_offset, nitrous_tank_empty_mass, starting_pressurizing_nitrogen_mass, starting_nitrous_mass, nitrous_tank_offset, tvc_module_empty_mass, starting_fuel_grain_mass, frame_com_to_gimbal, gimbal_to_tvc_com, frame_moi, dry_nitrogen_moi, wet_nitrogen_moi, nitrous_tank_radius, nitrous_tank_length, nitrous_level, dry_nitrous_moi, dry_tvc_moi, wet_tvc_moi, tvc_range, tvc, rcs, fill_mv, r_mv, rcs1_mv, rcs2_mv, o_iso, o_vnt, imu, gps, uwb, m2_pt, o_pt, oa_pt, slosh_model, thermo_fluid_solver, com_to_ground, wind_model, aero_table, nose_offset)
    }

    /// Update state based on applied forces and torques
    /// forces: Force vector in World Frame
    /// torques: Torque vector in Body Frame
    /// Returns false on ground contact. Invalid mass properties are reported separately.
    pub fn step(
        &mut self,
        control_input: Vector4<f64>,
        outside_forces: Vector3<f64>,
        outside_torques: Vector3<f64>,
        dt: f64,
    ) -> Result<bool, MassPropertiesError> {
        let start_state = self.truth_snapshot();
        let start_velocity = self.velocity;
        let step_start_time_s = self.system_time;
        let start_bottom = self.position + self.attitude.transform_vector(&self.com_to_ground);
        // Actuators first: the gimbal slews toward its command, the throttle valve toward the
        // angle the commanded thrust needs. The engine burns what the valve passes.
        let engine_rel_ang_accel =
            self.tvc.step_gimbal(Vector2::new(control_input.x, control_input.y), self.tvc_range, dt);
        let mtv_effect = self.tvc.mtv.update(control_input[2], &mut self.thermo_fluid_solver, dt, self.system_time);
        let thrust_command = mtv_effect.thrust_delivered;
        let n2o_mass = self.nitrous_mass;
        let n2_mass_runtank = self.pressurizing_nitrogen_mass;
        let n2_mass_total = self.nitrogen_mass + self.pressurizing_nitrogen_mass;
        let fluid_dynamics_dt = dt;
        let fluid_dynamics_output = self.thermo_fluid_solver.fluid_dynamics_update(
            thrust_command,
            self.o_iso.is_open,
            self.r_mv.is_open,
            self.o_vnt.is_open,
            n2o_mass,
            n2_mass_runtank,
            n2_mass_total,
            fluid_dynamics_dt,
        );

        let rcs_command = control_input.w;
        let rcs_effect = self.rcs.update(
            self.rcs1_mv.is_open || rcs_command > 0.0,
            self.rcs2_mv.is_open || rcs_command < 0.0,
            fluid_dynamics_output.new_n2_mass_storagetanks,
            dt,
            self.system_time,
        );
        let propellant = PropellantState {
            nitrogen_kg: rcs_effect.nitrogen_mass,
            ullage_nitrogen_kg: fluid_dynamics_output.new_n2_mass_runtank,
            nitrous_kg: fluid_dynamics_output.new_n2o_mass,
            fuel_kg: fluid_dynamics_output.new_fuel_mass,
            fill_height_m: fluid_dynamics_output.new_n2o_level,
        };
        let gimbal_rotation = self.tvc.actual_rotation();
        let properties = self.calculate_mass_properties(gimbal_rotation, &propellant)?;
        let engine_pivot_inertia = self.engine_pivot_inertia(gimbal_rotation, propellant.fuel_kg)?;
        let inertia = properties.inertia_kg_m2.cholesky().ok_or(
            MassPropertiesError::InvalidAssembly("flight inertia must be positive definite"),
        )?;

        self.mass_properties = properties;
        self.fuel_grain_mass = propellant.fuel_kg;
        self.nitrous_mass = propellant.nitrous_kg;
        self.nitrous_level = propellant.fill_height_m;
        self.nitrogen_mass = propellant.nitrogen_kg;
        self.pressurizing_nitrogen_mass = propellant.ullage_nitrogen_kg;
        self.nitrous_m_dot = fluid_dynamics_output.mdot_ox;

        // Sample the pre-integration kinematics and record the mass properties used by this tick.
        self.debug_info.times.push(self.system_time);
        self.debug_info.attitudes.push(self.attitude);
        let imu_reading = self.imu.update(self.accel, self.ang_vel, self.attitude, self.system_time);
        let gps_reading = self.gps.update(self.position, self.system_time);
        let uwb_reading = self.uwb.update(self.position, self.system_time);
        self.debug_info.imu_readings.push(imu_reading);
        self.debug_info.gps_readings.push(gps_reading);
        self.debug_info.uwb_readings.push(uwb_reading);

        let com_offset = properties.center_of_mass_m;
        self.debug_info.com_offsets.push(com_offset);
        self.debug_info.mois.push(properties.inertia_kg_m2);
        self.debug_info.nitrous_m_dots.push(self.nitrous_m_dot);
        self.debug_info.valve_angles.push(mtv_effect.angle);
        self.debug_info.chamber_pressures.push(fluid_dynamics_output.pc_bar);
        self.debug_info.of_ratios.push(fluid_dynamics_output.of_ratio_realized);
        self.debug_info.isps.push(fluid_dynamics_output.isp_realized);
        self.debug_info.cstars.push(fluid_dynamics_output.cstar_realized);
        self.debug_info.port_ds.push(self.thermo_fluid_solver.parameters.port_d);
        self.debug_info.fuel_masses.push(self.fuel_grain_mass);
        self.debug_info.nitrous_masses.push(self.nitrous_mass);
        self.debug_info.nitrogen_n2_tank_masses.push(self.nitrogen_mass);
        self.debug_info.nitrogen_n2o_tank_masses.push(self.pressurizing_nitrogen_mass);

        // Update Pressure Transducers with true pressures from the fluid solver
        let m2_pt_reading = self.m2_pt.update(fluid_dynamics_output.p_downstream_mtv_bar, self.system_time);
        let o_pt_reading = self.o_pt.update(fluid_dynamics_output.p_runtank_bar, self.system_time);
        let oa_pt_reading = self.oa_pt.update(fluid_dynamics_output.p_upstream_runtank_bar, self.system_time);
        self.debug_info.m2_pt_readings.push(m2_pt_reading);
        self.debug_info.o_pt_readings.push(o_pt_reading);
        self.debug_info.oa_pt_readings.push(oa_pt_reading);

        let tvc_effect = self.tvc.effect(
            fluid_dynamics_output.thrust_realized,
            self.frame_com_to_gimbal - com_offset,
            engine_pivot_inertia,
            engine_rel_ang_accel,
        );
        self.system_time += dt;
        let mass = properties.mass_kg;

        let slosh_force = self.sloshing_model.step(dt, self.accel, self.attitude, self.nitrous_mass);
        // let slosh_force = Vector3::zeros();

        // Translational Dynamics
        let gravity = Vector3::new(0.0, 0.0, -vehicle::G0);
        self.thrust_vector = self.attitude.transform_vector(&tvc_effect.thrust);
        let slosh_force_world = self.attitude.transform_vector(&slosh_force);

        // Step the wind model to get current wind in world frame [m/s].
        // Drag depends on velocity relative to the airmass, not the ground.
        // A headwind feels like faster flight; a tailwind reduces drag.
        let wind_vel_world = self.wind_model
            .as_mut()
            .map(|w| w.step(self.position.z, dt, self.system_time))
            .unwrap_or_default();
        self.debug_info.wind_vels.push(wind_vel_world);

        // Relative velocity: how fast we're moving through the air (not the ground)
        let relative_vel_world = self.velocity - wind_vel_world;
        // Rotate into body frame so we can decompose into axial vs. lateral components.
        let body_vel = self.attitude.inverse_transform_vector(&relative_vel_world);

        // --- Atmospheric Model ---
        // ISA barometric formula: rho(h) = 1.225 * exp(-h / 8500)  [kg/m^3]
        // Clamp altitude to zero so rho doesn't blow up underground.
        let h = self.position.z.max(0.0);
        let rho = 1.225_f64 * (-h / 8500.0_f64).exp();

        let speed = body_vel.norm();  // magnitude of the relative wind in body frame [m/s]

        // --- Drag & Aerodynamic Moment ---
        //
        // Everything below lives in the BODY FRAME until we explicitly rotate.
        // Body frame convention (Z-up sim):
        //   +X = rocket starboard (right when looking from aft)
        //   +Y = rocket "up" in the lateral plane
        //   +Z = nose direction (body axis)
        //
        // We use a single lookup point (alpha, Mach) rather than per-axis Cd*A because
        // real aero data is parameterised this way and it naturally handles cross-coupling.
        let (drag_body, aero_moment_body) = if let Some(table) = &self.aero_table {
            // Compute Mach number — speed of sound is ISA sea-level (343 m/s).
            // A proper ISA model would make this altitude-dependent; left as a TODO.
            let speed_of_sound = 343.0_f64;
            let mach = speed / speed_of_sound;

            // Angle of attack: angle between the relative wind vector and the body Z axis.
            // lateral = crossflow component (sqrt of x^2 + y^2); axial = along-axis component.
            // alpha=0 means the wind is perfectly head-on; alpha=90 means pure crossflow.
            let lateral = (body_vel.x.powi(2) + body_vel.y.powi(2)).sqrt();
            let alpha_deg = lateral.atan2(-body_vel.z).to_degrees();

            // Bilinear lookup — both axes are clamped inside lookup() so no panic here.
            let rec = table.lookup(alpha_deg, mach);

            let q_dyn = 0.5 * rho * speed * speed;   // dynamic pressure [Pa]
            let drag_mag = q_dyn * rec.cd * rec.area_ref; // scalar drag force magnitude [N]

            // Drag force vector opposes the relative wind direction, in body frame.
            let drag_body = if speed > 1e-6 {
                -(body_vel / speed) * drag_mag
            } else {
                Vector3::zeros()
            };

            // Lever arm from current CoM to the centre of pressure, body frame.
            // r_lever = r_cp_from_nose - r_com_from_nose (per the design spec).
            // This sim uses Z-UP in world; body +Z = nose direction.
            // cp_z_from_nose is measured aft from nose along body Z, so is a positive number.
            // r_com_from_nose is the nose-to-CoM distance (also positive, nose is forward).
            // Subtracting gives a signed offset: positive = CP is aft of CoM (stable config).
            let r_com_to_nose = self.nose_offset - com_offset;
            let r_lever = r_com_to_nose - Vector3::new(0.0, 0.0, rec.cp_z_from_nose); // TODO: in actual mode, make cp_from_nose a 3d vector

            // M_aero = r_lever × F_drag  (torque about CoM in body frame [N·m])
            // This stays in body frame — Euler's equations operate there directly.
            let aero_moment = r_lever.cross(&drag_body);

            (drag_body, aero_moment)
        } else {
            // Fallback: hard-coded Cd*A per axis (original behaviour).
            // We still use the altitude-corrected rho to improve accuracy vs. before.
            let drag_fallback = Vector3::new(
                -body_vel.x.signum() * 0.5 * rho * 2.0  * 1.2  * body_vel.x.powi(2),
                -body_vel.y.signum() * 0.5 * rho * 2.0  * 1.2  * body_vel.y.powi(2),
                -body_vel.z.signum() * 0.5 * rho * 0.85 * 0.25 * body_vel.z.powi(2),
            );
            (drag_fallback, Vector3::zeros())  // no moment term in the simple model
        };

        // Rotate the body-frame drag into world frame for Newton's second law.
        let drag_world = self.attitude.transform_vector(&drag_body);

        let total_force = outside_forces + (gravity * mass) + self.thrust_vector + slosh_force_world + drag_world;
        self.debug_info.total_force = total_force;
        self.debug_info.thrusts.push(tvc_effect.thrust);
        self.debug_info.slosh_forces.push(slosh_force);
        self.debug_info.aero_drags.push(drag_body);
        self.debug_info.aero_moments.push(aero_moment_body);

        self.accel = total_force / mass;
        self.velocity += self.accel * dt;
        self.position += self.velocity * dt;

        // 2. Rotational Dynamics (Euler's rotation equations)
        // Torque = I * alpha + omega x (I * omega)
        // alpha = I_inv * (Torque - omega x (I * omega))
        
        let i_omega = properties.inertia_kg_m2 * self.ang_vel;

        let gyro_torque = self.ang_vel.cross(&i_omega);
        let slosh_lever_arm = self.nitrous_tank_offset - com_offset;
        let slosh_torque = slosh_lever_arm.cross(&slosh_force);
        // aero_moment_body is in body frame — add it directly here alongside TVC and slosh.
        // DO NOT rotate to world frame first; Euler's equations already operate in body frame.
        let net_torque = outside_torques - gyro_torque + tvc_effect.torque + rcs_effect.torque + slosh_torque + aero_moment_body;
        self.debug_info.thrust_torque = tvc_effect.torque;
        self.debug_info.total_torque = net_torque;

        // Angular acceleration (alpha)
        let alpha = inertia.solve(&net_torque);

        // Update Angular Velocity
        self.ang_vel += alpha * dt;

        // 3. Update Attitude (Quaternion Integration)
        // q_dot = 0.5 * quaternion(0, omega) * q
        let omega_quat = Quaternion::new(
            0.0, 
            self.ang_vel.x, 
            self.ang_vel.y, 
            self.ang_vel.z
        );
        
        // Standard approach: q_new = q_old + (0.5 * omega * q_old) * dt
        // nalgebra handles the multiplication logic for us
        let delta_q = UnitQuaternion::from_quaternion(omega_quat); 
        
        // Note: For small timesteps, we approximate the integration.
        // A common robust method is integrating the angle axis directly:
        let angle = self.ang_vel.norm() * dt;
        if angle > 1e-6 {
            let axis = UnitQuaternion::from_axis_angle(&nalgebra::Unit::new_normalize(self.ang_vel), angle);
            // Apply rotation: new_attitude = old_attitude * delta_rotation
            self.attitude = self.attitude * axis;
        }

        // Floor check
        let rotated_offset = self.attitude.transform_vector(&self.com_to_ground);
        let rocket_bottom = self.position + rotated_offset;
        if rocket_bottom.z < 0.0 {
            self.contact_events.push(PhysicalContactEvent {
                step_index: self.debug_info.times.len() - 1,
                step_start_time_s,
                step_end_time_s: self.system_time,
                dt_s: dt,
                start_state,
                pre_clamp_state: self.truth_snapshot(),
                start_bottom_position_world_m: [start_bottom.x, start_bottom.y, start_bottom.z],
                bottom_position_world_m: [rocket_bottom.x, rocket_bottom.y, rocket_bottom.z],
                started_penetrating: start_bottom.z < 0.0,
                control_input: [control_input.x, control_input.y, control_input.z, control_input.w],
                termination_reason: PhysicalContactReason::GroundPlanePenetration,
            });
            // Rigid, high-friction pad: put the legs back on the surface and let the ground
            // carry whatever the engine does not. The acceleration is the velocity change over the
            // step, ground included: the stop itself on the first contact step (the accelerometer
            // feels the hit), then zero at rest, where it reads 1 g up and the gyro reads zero.
            self.position.z -= rocket_bottom.z;
            self.velocity.x = 0.0;
            self.velocity.y = 0.0;
            if self.velocity.z < 0.0 {
                self.velocity.z = 0.0;
            }
            self.accel = (self.velocity - start_velocity) / dt;
            self.ang_vel = Vector3::zeros();
            self.ang_accel = Vector3::zeros();
            return Ok(false);
        }

        Ok(true)
    }

    pub fn contact_events(&self) -> &[PhysicalContactEvent] {
        &self.contact_events
    }

    pub fn truth_snapshot(&self) -> PhysicalTruthState {
        let q = self.attitude.coords;
        PhysicalTruthState {
            position_world_m: [self.position.x, self.position.y, self.position.z],
            velocity_world_mps: [self.velocity.x, self.velocity.y, self.velocity.z],
            orientation_xyzw: [q[0], q[1], q[2], q[3]],
            angular_velocity_body_radps: [self.ang_vel.x, self.ang_vel.y, self.ang_vel.z],
            acceleration_world_mps2: [self.accel.x, self.accel.y, self.accel.z],
            mass_kg: self.get_mass(),
        }
    }

    /// Additive API: constructors/update signatures and default entropy behavior stay intact.
    /// Set before stepping; None restores the legacy sensor RNG path without resetting clocks.
    pub fn set_sensor_noise_seed(&mut self, seed: Option<u64>) {
        use crate::noise::*;
        self.imu.set_noise_seed(seed.map(|s| sensor_seed(s, IMU)));
        self.gps.set_noise_seed(seed.map(|s| sensor_seed(s, GPS)));
        self.uwb.set_noise_seed(seed.map(|s| sensor_seed(s, UWB)));
        self.m2_pt.set_noise_seed(seed.map(|s| sensor_seed(s, M2_PRESSURE)));
        self.o_pt.set_noise_seed(seed.map(|s| sensor_seed(s, O_PRESSURE)));
        self.oa_pt.set_noise_seed(seed.map(|s| sensor_seed(s, OA_PRESSURE)));
    }

    pub(crate) fn record_simulation_stop(&mut self, reason: Option<SimulationStopReason>) {
        self.simulation_stop_reason = reason;
    }

    pub(crate) fn simulation_stop_reason(&self) -> Option<&SimulationStopReason> {
        self.simulation_stop_reason.as_ref()
    }

    pub fn get_mass(&self) -> f64 {
        self.mass_properties.mass_kg
    }

    /// Mass, CoM (from the frame origin, body axes) and inertia about the CoM used by the last tick.
    /// For a start in the air: put the throttle valve where hovering needs it and the gimbal
    /// at center, both at rest, so the first ticks are not spent opening the valve.
    pub fn preset_hover_throttle(&mut self, dt: f64) {
        let hover_thrust = self.get_mass() * vehicle::G0;
        self.tvc.mtv.preset(hover_thrust, &mut self.thermo_fluid_solver, dt);
        self.tvc.angles = Vector2::zeros();
        self.tvc.rates = Vector2::zeros();
    }

    pub fn mass_properties(&self) -> MassProperties {
        self.mass_properties
    }

    pub fn get_dry_mass(&self) -> f64 {
        self.assembly.mass_kg() + self.dry_engine.mass_kg()
    }

    fn calculate_mass_properties(
        &self,
        gimbal_rotation: UnitQuaternion<f64>,
        propellant: &PropellantState,
    ) -> Result<MassProperties, MassPropertiesError> {
        let height = self.nitrous_tank_length;
        let liquid_height = propellant.fill_height_m;
        if !height.is_finite() || height <= 0.0 || !(0.0..=height).contains(&liquid_height) {
            return Err(MassPropertiesError::InvalidAssembly("invalid nitrous tank fill height"));
        }
        let gas_height = height - liquid_height;
        let [engine, fuel_grain] = self.engine_components(gimbal_rotation, propellant.fuel_kg)?;
        let nitrogen_inertia = self.nitrogen_inertia_at_start
            * mass_fraction(propellant.nitrogen_kg, self.starting_nitrogen_mass);

        let tank_contents = |name, mass_kg, height_m, center_z| {
            let shape = if mass_kg == 0.0 && height_m == 0.0 {
                Shape::PointMass
            } else {
                Shape::Cylinder { radius_m: self.nitrous_tank_radius, height_m }
            };
            let center = self.nitrous_tank_offset + Vector3::z() * center_z;
            Component::new(name, mass_kg, shape, center)
        };

        self.assembly.mass_properties_with(&[
            engine,
            Component::new(
                "storage nitrogen",
                propellant.nitrogen_kg,
                Shape::Custom { inertia_kg_m2: nitrogen_inertia },
                self.nitrogen_tank_offset,
            )?,
            // The liquid fills upward from the bottom. The gas occupies the space above it.
            tank_contents("liquid nitrous", propellant.nitrous_kg, liquid_height, -gas_height / 2.0)?,
            tank_contents("ullage nitrogen", propellant.ullage_nitrogen_kg, gas_height, liquid_height / 2.0)?,
            fuel_grain,
        ])
    }

    /// The parts that swing with the gimbal: the engine hardware and its fuel grain.
    fn engine_components(
        &self,
        gimbal_rotation: UnitQuaternion<f64>,
        fuel_kg: f64,
    ) -> Result<[Component; 2], MassPropertiesError> {
        let engine_center = self.frame_com_to_gimbal + gimbal_rotation * self.gimbal_to_tvc_com;
        let fuel_inertia = self.fuel_inertia_at_start * mass_fraction(fuel_kg, self.starting_fuel_grain_mass);
        Ok([
            self.dry_engine.clone().with_pose(engine_center, gimbal_rotation)?,
            Component::new("fuel grain", fuel_kg, Shape::Custom { inertia_kg_m2: fuel_inertia }, engine_center)?
                .with_pose(engine_center, gimbal_rotation)?,
        ])
    }

    /// Inertia of the swinging engine about the gimbal pivot, body frame [kg m^2].
    pub fn engine_pivot_inertia(
        &self,
        gimbal_rotation: UnitQuaternion<f64>,
        fuel_kg: f64,
    ) -> Result<Matrix3<f64>, MassPropertiesError> {
        let [engine, fuel_grain] = self.engine_components(gimbal_rotation, fuel_kg)?;
        let origin = Component::new("engine reference", 0.0, Shape::PointMass, Vector3::zeros())?;
        let about_com = Assembly::new(origin)?.mass_properties_with(&[engine, fuel_grain])?;
        let d = about_com.center_of_mass_m - self.frame_com_to_gimbal;
        Ok(about_com.inertia_kg_m2
            + about_com.mass_kg * (d.norm_squared() * Matrix3::identity() - d * d.transpose()))
    }

    // State vector: [x, y, z, qx, qy, qz, qw, x_dot, y_dot, z_dot, wx, wy, wz]
    // This is formatted for use in the MPC controller
    pub fn get_state(&self) -> Array1<f64> {
        let mut state = Array1::zeros(13);
        state[0] = self.position.x;
        state[1] = self.position.y;
        state[2] = self.position.z;
        state[3] = self.attitude.i;
        state[4] = self.attitude.j;
        state[5] = self.attitude.k;
        state[6] = self.attitude.w;
        state[7] = self.velocity.x;
        state[8] = self.velocity.y;
        state[9] = self.velocity.z;
        state[10] = self.ang_vel.x;
        state[11] = self.ang_vel.y;
        state[12] = self.ang_vel.z;

        state
    }

    pub fn get_moi_mpc(&self) -> Array2<f64> {
        let moi = self.mass_properties.inertia_kg_m2;
        array![
            [moi[(0, 0)], moi[(0, 1)], moi[(0, 2)]],
            [moi[(1, 0)], moi[(1, 1)], moi[(1, 2)]],
            [moi[(2, 0)], moi[(2, 1)], moi[(2, 2)]],
        ]
    }

    pub fn save_debug_to_csv(&self, file_path: &str) -> Result<(), Box<dyn Error>> {
        let file = File::create(file_path)?;
        let mut wtr = csv::Writer::from_writer(file);

        // 1. Write the flattened CSV Header
        wtr.write_record(&[
            "time",
            // COM Offset (Vector3)
            "com_x", "com_y", "com_z",
            // MOI Tensor (Matrix3 - Symmetric 6 values)
            "i_xx", "i_yy", "i_zz", "i_xy", "i_xz", "i_yz",
            // Thrust (Vector3)
            "thrust_x", "thrust_y", "thrust_z",
            // Slosh Force (Vector3)
            "slosh_x", "slosh_y", "slosh_z",
            // Thermodynamic & Mass Scalars
            "nitrous_m_dot", "valve_angle", "chamber_pressure",
            "of_ratio", "isp", "cstar", "port_d",
            "fuel_mass", "nitrous_mass", "n2_tank_mass", "n2o_tank_mass",
            // Wind velocity [m/s], world frame
            "wind_x", "wind_y", "wind_z",
            // Aero Drag [N], body frame
            "aero_drag_x", "aero_drag_y", "aero_drag_z",
            // Aero Moment [N*m], body frame
            "aero_moment_x", "aero_moment_y", "aero_moment_z",
            // Pressure Transducer readings [bar]
            "m2_pt_bar", "o_pt_bar", "oa_pt_bar"
        ])?;

        let num_records = self.debug_info.times.len();

        // 2. Loop through every time step and write the row
        for i in 0..num_records {
            // Safety check: Prevents a crash if one array forgot to push a value during a tick!
            if i >= self.debug_info.com_offsets.len() || i >= self.debug_info.mois.len() || i >= self.debug_info.thrusts.len() {
                eprintln!("Warning: Data arrays out of sync at row {}. Stopping export early.", i);
                break;
            }

            let com = self.debug_info.com_offsets[i];
            let moi = self.debug_info.mois[i];
            let thrust = self.debug_info.thrusts[i];
            let slosh = self.debug_info.slosh_forces[i];
            let aero_drag = self.debug_info.aero_drags[i];
            let aero_moment = self.debug_info.aero_moments[i];

            // 3. Write the row data
            wtr.write_record(&[
                self.debug_info.times[i].to_string(),
                
                com.x.to_string(), com.y.to_string(), com.z.to_string(),
                
                moi[(0,0)].to_string(), moi[(1,1)].to_string(), moi[(2,2)].to_string(),
                moi[(0,1)].to_string(), moi[(0,2)].to_string(), moi[(1,2)].to_string(),
                
                thrust.x.to_string(), thrust.y.to_string(), thrust.z.to_string(),
                
                slosh.x.to_string(), slosh.y.to_string(), slosh.z.to_string(),
                
                self.debug_info.nitrous_m_dots[i].to_string(),
                self.debug_info.valve_angles[i].to_string(),
                self.debug_info.chamber_pressures[i].to_string(),
                self.debug_info.of_ratios[i].to_string(),
                self.debug_info.isps[i].to_string(),
                self.debug_info.cstars[i].to_string(),
                self.debug_info.port_ds[i].to_string(),
                self.debug_info.fuel_masses[i].to_string(),
                self.debug_info.nitrous_masses[i].to_string(),
                self.debug_info.nitrogen_n2_tank_masses[i].to_string(),
                self.debug_info.nitrogen_n2o_tank_masses[i].to_string(),
                self.debug_info.wind_vels[i].x.to_string(),
                self.debug_info.wind_vels[i].y.to_string(),
                self.debug_info.wind_vels[i].z.to_string(),
                aero_drag.x.to_string(),
                aero_drag.y.to_string(),
                aero_drag.z.to_string(),
                aero_moment.x.to_string(),
                aero_moment.y.to_string(),
                aero_moment.z.to_string(),
                self.debug_info.m2_pt_readings[i].pressure_bar.to_string(),
                self.debug_info.o_pt_readings[i].pressure_bar.to_string(),
                self.debug_info.oa_pt_readings[i].pressure_bar.to_string(),
            ])?;
        }

        wtr.flush()?;
        println!("Successfully exported {} rows of telemetry to '{}'", num_records, file_path);
        
        Ok(())
    }
}

#[cfg(test)]
mod mass_property_tests {
    use super::*;

    #[test]
    fn default_vehicle_has_expected_mass() {
        let rocket = Rocket::default();
        let fuel = ThermoFluidSolver::default().fuel_grain_mass();
        assert!((fuel - 3.0216).abs() < 1e-3, "fuel grain {fuel}");
        // 5 kg N2 (storage plus run-tank ullage), 16 kg N2O, the fuel grain
        assert!((rocket.get_mass() - (55.88 + 5.0 + 16.0 + fuel)).abs() < 1e-10);
        assert!((rocket.get_dry_mass() - 55.88).abs() < 1e-10);
        assert!((rocket.nitrogen_mass + rocket.pressurizing_nitrogen_mass - 5.0).abs() < 1e-12);
        assert!(rocket.pressurizing_nitrogen_mass > 0.0);
    }

    /// Hand-rolled parallel-axis sum over every part, independent of mass_properties.rs:
    /// I = sum(I_i + m_i (|d_i|^2 E - d_i d_i^T)) with d_i = r_i - CoM.
    #[test]
    fn inertia_is_the_parallel_axis_sum_of_every_part_about_the_combined_com() {
        let rocket = Rocket::default();
        let solver = ThermoFluidSolver::default();
        let cylinder = |m: f64, r: f64, h: f64| {
            Matrix3::from_diagonal(&Vector3::new(m * (3.0 * r * r + h * h) / 12.0, m * (3.0 * r * r + h * h) / 12.0, 0.5 * m * r * r))
        };
        let diag = |x: f64, y: f64, z: f64| Matrix3::from_diagonal(&Vector3::new(x, y, z));
        let n2_offset = Vector3::new(-0.02, -0.01, 0.76);
        let n2o_offset = Vector3::new(-0.02, -0.01, 0.592);
        let engine = Vector3::new(-0.02, -0.01, -0.24) + Vector3::new(0.0, 0.0, -0.25);
        let (radius, height) = (solver.parameters.tank_radius(), solver.parameters.tank_length());
        let liquid_h = rocket.nitrous_level;
        let gas_h = height - liquid_h;
        let storage_fraction = 1.0; // nothing used yet
        let parts: Vec<(f64, Vector3<f64>, Matrix3<f64>)> = vec![
            (15.66, Vector3::zeros(), Matrix3::new(6.65, 0.35, -0.02, 0.35, 6.65, -0.02, -0.02, -0.02, 2.3)),
            (15.6, n2_offset, diag(0.9275, 0.9275, 1.055)),
            (15.86, n2o_offset, diag(1.31, 1.31, 0.21)),
            (8.76, engine, diag(0.64, 0.64, 0.06)),
            (rocket.nitrogen_mass, n2_offset, diag(0.08, 0.08, 0.0) * storage_fraction),
            (rocket.nitrous_mass, n2o_offset - Vector3::z() * gas_h / 2.0, cylinder(rocket.nitrous_mass, radius, liquid_h)),
            (rocket.pressurizing_nitrogen_mass, n2o_offset + Vector3::z() * liquid_h / 2.0, cylinder(rocket.pressurizing_nitrogen_mass, radius, gas_h)),
            (rocket.fuel_grain_mass, engine, diag(0.2, 0.2, 0.01)),
        ];
        let mass: f64 = parts.iter().map(|p| p.0).sum();
        let com = parts.iter().map(|p| p.1 * p.0).sum::<Vector3<f64>>() / mass;
        let mut inertia = Matrix3::zeros();
        for (m, r, local) in &parts {
            let d = r - com;
            inertia += local + *m * (d.norm_squared() * Matrix3::identity() - d * d.transpose());
        }
        let properties = rocket.mass_properties();
        assert!((properties.mass_kg - mass).abs() < 1e-10);
        assert!((properties.center_of_mass_m - com).norm() < 1e-12);
        assert!((properties.inertia_kg_m2 - inertia).amax() < 1e-9, "{} vs {}", properties.inertia_kg_m2, inertia);
        // The old sum shifted by (offset + CoM) and left out the frame shift and the liquid:
        // with the CoM 0.3 m up the stack, Ixx about the CoM is well under the frame-origin value.
        let about_origin: Matrix3<f64> = parts.iter().map(|(m, r, local)| local + *m * (r.norm_squared() * Matrix3::identity() - r * r.transpose())).sum();
        assert!(inertia[(0, 0)] < about_origin[(0, 0)] - 1.0);
    }

    #[test]
    fn fill_height_moves_liquid_and_ullage_centers() {
        let rocket = Rocket::default();
        let mut propellant = PropellantState {
            nitrogen_kg: 5.0,
            ullage_nitrogen_kg: 1.0,
            nitrous_kg: 8.0,
            fuel_kg: 3.0,
            fill_height_m: 0.25,
        };
        let rotation = UnitQuaternion::identity();
        let before = rocket
            .calculate_mass_properties(rotation, &propellant)
            .unwrap();
        propellant.fill_height_m = 0.5;
        let after = rocket
            .calculate_mass_properties(rotation, &propellant)
            .unwrap();

        // Raising the liquid level by 0.25 m moves both fluid centroids up by 0.125 m.
        let expected_z_shift =
            (propellant.nitrous_kg + propellant.ullage_nitrogen_kg) * 0.125 / before.mass_kg;
        assert_eq!(after.mass_kg, before.mass_kg);
        assert!(
            (after.center_of_mass_m.z - before.center_of_mass_m.z - expected_z_shift).abs() < 1e-12
        );
        assert!((after.inertia_kg_m2[(0, 0)] - before.inertia_kg_m2[(0, 0)]).abs() > 1e-3);
    }

    #[test]
    fn gimbal_pose_changes_mass_properties_with_zero_thrust() {
        let mut upright = Rocket::default();
        upright.position.z = 10.0;
        upright.o_iso.close();
        let mut gimballed = upright.clone();
        let zero = Vector3::zeros();
        assert!(upright.step(Vector4::zeros(), zero, zero, 0.01).unwrap());
        assert!(
            gimballed
                .step(Vector4::new(0.2, 0.0, 0.0, 0.0), zero, zero, 0.01)
                .unwrap()
        );
        assert_eq!(gimballed.thrust_vector, zero);
        assert_eq!(gimballed.get_mass(), upright.get_mass());
        // One tick of slewing toward 0.2 rad
        let angle = gimballed.tvc.angles.x;
        assert!((angle - gimballed.tvc.max_slew_rate.x * 0.01).abs() < 1e-5);
        // The engine hardware and the fuel grain inside it both swing with the actual gimbal
        let expected_shift = (8.76 + gimballed.fuel_grain_mass) / gimballed.get_mass()
            * (TVC::gimbal_rotation(Vector3::new(angle, 0.0, 0.0)) * gimballed.gimbal_to_tvc_com
                - upright.gimbal_to_tvc_com);
        let actual_shift =
            gimballed.mass_properties.center_of_mass_m - upright.mass_properties.center_of_mass_m;
        assert!((actual_shift - expected_shift).norm() < 1e-12);
        assert!(
            (gimballed.mass_properties.inertia_kg_m2 - upright.mass_properties.inertia_kg_m2)
                .amax()
                > 1e-3
        );
    }

    #[test]
    fn tick_uses_and_logs_properties_after_mass_flow() {
        let mut rocket = Rocket::default();
        rocket.position.z = 10.0;
        rocket.system_time = 0.2;
        let starting = rocket.mass_properties;
        let starting_nitrous = rocket.nitrous_mass;
        let dt = 0.01;
        let command = Vector4::new(0.15, -0.07, 800.0, 1.0);
        let zero = Vector3::zeros();
        assert!(rocket.step(command, zero, zero, dt).unwrap());

        let properties = rocket.mass_properties;
        let wet_mass = rocket.get_dry_mass()
            + rocket.nitrogen_mass
            + rocket.nitrous_mass
            + rocket.pressurizing_nitrogen_mass
            + rocket.fuel_grain_mass;
        assert!((properties.mass_kg - wet_mass).abs() < 1e-12);
        assert!(rocket.nitrous_mass < starting_nitrous);
        assert!((properties.inertia_kg_m2 - starting.inertia_kg_m2).amax() > 1e-3);
        assert_eq!(rocket.debug_info.mois[0], properties.inertia_kg_m2);
        assert_eq!(
            rocket.debug_info.com_offsets[0],
            properties.center_of_mass_m
        );
        assert_eq!(
            rocket.debug_info.nitrogen_n2_tank_masses[0],
            rocket.nitrogen_mass
        );
        let thrust_body = rocket.debug_info.thrusts[0];
        let expected_force = thrust_body - Vector3::z() * (vehicle::G0 * wet_mass);
        assert!((rocket.accel * wet_mass - expected_force).norm() < 1e-10);
        // Thrust about the CoM plus the reaction to starting the engine swinging from rest
        let (angles, rates) = (rocket.tvc.angles, rocket.tvc.rates);
        let engine_ang_accel = Vector3::new(-rates.y * angles.x.cos(), rates.x, rates.y * angles.x.sin()) / dt;
        let pivot_inertia = rocket
            .engine_pivot_inertia(rocket.tvc.actual_rotation(), rocket.fuel_grain_mass)
            .unwrap();
        let expected_thrust_torque =
            (rocket.frame_com_to_gimbal - properties.center_of_mass_m).cross(&thrust_body)
                - pivot_inertia * engine_ang_accel;
        assert!((rocket.debug_info.thrust_torque - expected_thrust_torque).norm() < 1e-10);
        assert!(
            (properties.inertia_kg_m2 * (rocket.ang_vel / dt) - rocket.debug_info.total_torque)
                .norm()
                < 1e-10
        );
    }

    #[test]
    fn invalid_mass_properties_leave_rigid_body_and_telemetry_at_last_tick() {
        let mut rocket = Rocket::default();
        rocket.position.z = 10.0;
        rocket.nitrous_tank_length = -1.0; // no valid fill height exists
        let position = rocket.position;
        let zero = Vector3::zeros();
        assert!(
            rocket
                .step(Vector4::new(0.0, 0.0, 800.0, 0.0), zero, zero, 0.01)
                .is_err()
        );
        assert_eq!(rocket.position, position);
        assert_eq!(rocket.velocity, zero);
        assert_eq!(rocket.system_time, 0.0);
        assert!(rocket.debug_info.times.is_empty());
    }

    #[test]
    fn nitrous_never_goes_negative_and_thrust_stops_when_it_runs_out() {
        let mut rocket = Rocket::default();
        rocket.position.z = 500.0;
        rocket.nitrous_mass = 0.02; // a few ticks of flow
        let zero = Vector3::zeros();
        let mut saw_thrust = false;
        for _ in 0..100 {
            rocket.step(Vector4::new(0.0, 0.0, 800.0, 0.0), zero, zero, 0.01).unwrap();
            assert!(rocket.nitrous_mass >= 0.0);
            assert!(rocket.nitrous_level >= 0.0);
            saw_thrust |= rocket.debug_info.thrusts.last().unwrap().norm() > 0.0;
        }
        assert!(saw_thrust, "the engine should fire while N2O remains");
        assert!(rocket.nitrous_mass < 0.01);
        // Out of oxidizer: no thrust and no oxidizer flow, while still commanding 800 N
        assert_eq!(*rocket.debug_info.thrusts.last().unwrap(), zero);
        assert_eq!(*rocket.debug_info.nitrous_m_dots.last().unwrap(), 0.0);
    }

    #[test]
    fn propellant_mass_is_conserved_through_a_burn_and_shutdown() {
        let mut rocket = Rocket::default();
        rocket.position.z = 1000.0;
        let zero = Vector3::zeros();
        let dt = 0.01;
        let n2_total = rocket.nitrogen_mass + rocket.pressurizing_nitrogen_mass;
        let start_nitrous = rocket.nitrous_mass;
        let mut oxidizer_flowed = 0.0;
        let mut last_fuel = rocket.fuel_grain_mass;
        let mut last_mass = rocket.get_mass();
        for tick in 0..300 {
            let thrust = if tick < 200 { 700.0 } else { 0.0 };
            rocket.step(Vector4::new(0.0, 0.0, thrust, 0.0), zero, zero, dt).unwrap();
            oxidizer_flowed += rocket.nitrous_m_dot * dt;
            // N2 only moves between storage and the run tank (RCS and vent stay closed)
            assert!((rocket.nitrogen_mass + rocket.pressurizing_nitrogen_mass - n2_total).abs() < 1e-9);
            // The grain only ever loses mass, and keeps it when the flow stops
            assert!(rocket.fuel_grain_mass <= last_fuel + 1e-12);
            if tick >= 200 {
                assert_eq!(rocket.fuel_grain_mass, last_fuel);
            }
            // Total mass never jumps up and is the sum of its parts
            let mass = rocket.get_mass();
            assert!(mass <= last_mass + 1e-12);
            let parts = rocket.get_dry_mass() + rocket.nitrogen_mass + rocket.pressurizing_nitrogen_mass
                + rocket.nitrous_mass + rocket.fuel_grain_mass;
            assert!((mass - parts).abs() < 1e-10);
            last_fuel = rocket.fuel_grain_mass;
            last_mass = mass;
        }
        assert!((start_nitrous - rocket.nitrous_mass - oxidizer_flowed).abs() < 1e-9);
        // The port regressed, so the grain burned
        assert!(rocket.thermo_fluid_solver.parameters.port_d > ThermoFluidParameters::default().port_d);
        assert!(rocket.fuel_grain_mass < Rocket::default().fuel_grain_mass - 0.01);
    }
}
