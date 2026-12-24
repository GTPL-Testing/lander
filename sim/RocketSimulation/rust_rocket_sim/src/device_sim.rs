use nalgebra::{Matrix3, Vector2, Vector3, UnitQuaternion};
use rand::prelude::*;
use rand_distr::{Normal, Distribution};
use crate::fluid_dynamics::*;
use vehicle::{GimbalLinkages, Linkage};

#[derive(Debug, Clone)]
pub struct RefreshUpdater {
    pub overhead: f64, // overhead on startup of process, in seconds
    pub overhead_sigma: f64, // standard deviation of overhead, in seconds
    pub iteration_time: f64, // time each iteration takes, in seconds
    pub iteration_sigma: f64, // standard deviation of iteration time, in seconds
    pub iterations: f64,
    pub start_time: f64,
    current_overhead: f64,
    current_total_iteration_time: f64,
}

impl RefreshUpdater {
    pub fn new(overhead: f64, overhead_sigma: f64, iteration_time: f64, iteration_sigma: f64) -> Self {
        let mut refresh_updater = Self {
            overhead,
            overhead_sigma,
            iteration_time,
            iteration_sigma,
            iterations: 1.0,
            start_time: 0.0,
            current_overhead: overhead,
            current_total_iteration_time: iteration_time,
        };

        refresh_updater.reset(1.0, 0.0);

        refresh_updater
    }

    pub fn reset(&mut self, iterations: f64, system_time: f64) {
        self.iterations = iterations;
        self.start_time = system_time;

        let mut rng = rand::rng();
        self.current_overhead = self.overhead + noise_1_d(self.overhead_sigma, &mut rng);
        self.current_total_iteration_time = self.iteration_time * self.iterations + noise_1_d(self.iteration_sigma * (self.iterations as f64).sqrt(), &mut rng);
    }

    pub fn update(&mut self, system_time: f64) -> bool {
        if system_time - self.start_time > self.current_overhead + self.current_total_iteration_time {
            return true;
        } else {
            return false;
        }
    }
}

/// A simple on/off valve used throughout the propellant feed system.
/// These model actuated valves (solenoid or pneumatic) that are either
/// fully open or fully closed — no partial opening or transition dynamics.
///
/// Valves in the system:
///   - fill_mv : Fill valve (entry to lander tanks, irrelevant in flight)
///   - r_mv    : Regulator isolation valve (N2 storage → N2O run tank)
///   - rcs1_mv : RCS thruster pair 1 (controls one roll direction)
///   - rcs2_mv : RCS thruster pair 2 (controls opposite roll direction)
///   - o_iso   : Oxidizer isolation valve (N2O run tank → MTV/engine)
///   - o_vnt   : Oxidizer vent valve (relieves run tank pressure)
///
/// TODO: Consider integrating valve commands into the control_input vector
///       when we want the GNC algorithms to drive these valves directly.
#[derive(Debug, Clone)]
pub struct Valve {
    pub is_open: bool,
}

impl Valve {
    pub fn new(is_open: bool) -> Self {
        Self { is_open }
    }

    pub fn open(&mut self) {
        self.is_open = true;
    }

    pub fn close(&mut self) {
        self.is_open = false;
    }
}


/*
Acceleration units are in m/s^2
Gyro units are in rad/s
Mag units are in teslas
*/
#[derive(Debug, Clone)]
pub struct IMU {
    noise_seed: Option<u64>,
    /// Noise density, (m/s^2)/sqrt(Hz): divided by sqrt(sample interval) per sample.
    pub accel_noise_sigma: Vector3<f64>,
    pub accel_offset: Vector3<f64>,

    /// Noise density, (rad/s)/sqrt(Hz): divided by sqrt(sample interval) per sample.
    pub gyro_noise_sigma: Vector3<f64>,
    pub gyro_drift: Vector3<f64>,

    /// Per-sample 1-sigma [T], matching the navigator's magnetometer R.
    pub mag_noise_sigma: Vector3<f64>,
    pub mag_offset: Vector3<f64>,
    pub earth_mag: Vector3<f64>,

    pub last_reading: IMUReading,

    pub update_rate: f64, // This is in updates per second
    system_time: f64,
}

// These readings are in the body frame
#[derive(Debug, Clone)]
pub struct IMUReading {
    pub accel: Vector3<f64>,
    pub gyro: Vector3<f64>,
    pub mag: Vector3<f64>,
}

impl IMU {
    pub fn set_noise_seed(&mut self, seed: Option<u64>) {
        self.noise_seed = seed;
    }

    pub fn new(accel_noise_sigma: Vector3<f64>, accel_offset: Vector3<f64>, gyro_noise_sigma: Vector3<f64>, gyro_drift: Vector3<f64>, mag_noise_sigma: Vector3<f64>, mag_offset: Vector3<f64>, earth_mag: Vector3<f64>, update_rate: f64) -> Self {
        Self {
            noise_seed: None,
            accel_noise_sigma,
            accel_offset,
            gyro_noise_sigma,
            gyro_drift,
            mag_noise_sigma,
            mag_offset,
            earth_mag,
            last_reading: IMUReading {
                accel: Vector3::zeros(),
                gyro: Vector3::zeros(),
                mag: Vector3::zeros(),
            },
            update_rate,
            system_time: 0.0,
        }
    }

    pub fn default() -> Self {
        let imu_accel_noise_sigma = Vector3::new(0.00137, 0.00137, 0.00137);
        let imu_accel_offset = Vector3::new(0.0, 0.0, 0.0);
        let imu_gyro_noise_sigma = Vector3::new(0.000061, 0.000061, 0.000061    );
        let imu_gyro_drift = Vector3::new(0.0, 0.0, 0.0);
        let imu_mag_noise_sigma = Vector3::new(14.0e-9, 14.0e-9, 14.0e-9);
        let imu_mag_offset = Vector3::new(0.0, 0.0, 0.0);
        let imu_earth_magnetic_field = Vector3::new(
                                                    -0.0000020,  // -2.0 microTesla East
                                                    0.0000220,  // +22.0 microTesla North
                                                    -0.0000443); // -44.3 microTesla Up (Pointing Down!)
        let imu_update_rate = 300.0;

        Self::new(imu_accel_noise_sigma, imu_accel_offset, imu_gyro_noise_sigma, imu_gyro_drift, imu_mag_noise_sigma, imu_mag_offset, imu_earth_magnetic_field, imu_update_rate)
    }

    /// Time the current `last_reading` was taken [s].
    pub fn sample_time(&self) -> f64 {
        self.system_time
    }

    pub fn update(&mut self, accel: Vector3<f64>, ang_vel: Vector3<f64>, attitude: UnitQuaternion<f64>, system_time: f64) -> IMUReading {
        let elapsed_time = system_time - self.system_time;
        if elapsed_time < 1.0 / self.update_rate {
            return self.last_reading.clone();
        }

        let dt_sqrt = elapsed_time.sqrt();

        self.system_time = system_time;

        let mut rng = rand::rng();

        // 1. ACCELEROMETER
        // Accelerometers measure "Proper Acceleration" (Acceleration - Gravity).
        // If the rocket is sitting on the pad, accel is 0, but the sensor feels 1g UP.
        // Gravity is -G0 in Z, the same value the plant uses.
        let gravity = Vector3::new(0.0, 0.0, -vehicle::G0);
        let proper_accel = accel - gravity;
        
        // Rotate into Body Frame: q_inverse * vector
        let proper_accel_body = attitude.inverse_transform_vector(&proper_accel);
        
        // Add Bias + Noise
        let measured_accel = proper_accel_body 
            + self.accel_offset 
            + sensor_noise_3d(&(self.accel_noise_sigma / dt_sqrt), self.noise_seed, system_time, 0, &mut rng);


        // 2. GYROSCOPE
        // `ang_vel` is already the body rate (Rocket integrates attitude * exp(w dt)), so no rotation.
        let measured_gyro = ang_vel 
            + self.gyro_drift 
            + sensor_noise_3d(&(self.gyro_noise_sigma / dt_sqrt), self.noise_seed, system_time, 1, &mut rng);


        // 3. MAGNETOMETER
        // Rotates the known Earth magnetic vector (World) into the Body frame.
        let mag_body = attitude.inverse_transform_vector(&self.earth_mag);
        
        // mag_noise_sigma is a per-sample standard deviation (what the navigator's R assumes),
        // not a density like the accel and gyro sigmas, so it is not scaled by the sample interval.
        let measured_mag = mag_body 
            + self.mag_offset 
            + sensor_noise_3d(&self.mag_noise_sigma, self.noise_seed, system_time, 2, &mut rng);

        self.last_reading = IMUReading {
            accel: measured_accel,
            gyro: measured_gyro,
            mag: measured_mag,
        };

        self.last_reading.clone()
    }
}


#[derive(Debug, Clone)]
pub struct GPS {
    noise_seed: Option<u64>,
    pub pos_noise_sigma: Vector3<f64>,
    pub pos_offset: Vector3<f64>,
    pub last_reading: GPSReading,

    pub update_rate: f64, // This is in updates per second
    system_time: f64,
}

#[derive(Debug, Clone)]
pub struct GPSReading {
    pub position: Vector3<f64>,
}

impl GPS {
    pub fn set_noise_seed(&mut self, seed: Option<u64>) {
        self.noise_seed = seed;
    }

    pub fn new(pos_noise_sigma: Vector3<f64>, pos_offset: Vector3<f64>, update_rate: f64) -> Self {
        Self {
            noise_seed: None,
            pos_noise_sigma,
            pos_offset,
            last_reading: GPSReading {
                position: Vector3::zeros(),
            },
            update_rate,
            system_time: 0.0,
        }
    }

    pub fn default() -> Self {
        // Per-axis 1-sigma [m]. sqrt(0.2): the variance vehicles/monarch/flight-software's navigator assumes for GPS.
        // A standalone receiver is worse (1-3 m); RTK is better (cm).
        let gps_position_noise_sigma = Vector3::repeat(0.2_f64.sqrt());
        let gps_position_offset = Vector3::zeros();
        let gps_update_rate = 5.0;

        Self::new(gps_position_noise_sigma, gps_position_offset, gps_update_rate)
    }

    /// Time the current `last_reading` was taken [s].
    pub fn sample_time(&self) -> f64 {
        self.system_time
    }

    pub fn update(&mut self, position: Vector3<f64>, system_time: f64) -> GPSReading {
        let elapsed_time = system_time - self.system_time;
        if elapsed_time < 1.0 / self.update_rate {
            return self.last_reading.clone();
        }
        
        self.system_time = system_time;

        let mut rng = rand::rng();

        let noisy_position = position + self.pos_offset + sensor_noise_3d(&self.pos_noise_sigma, self.noise_seed, system_time, 0, &mut rng);

        self.last_reading = GPSReading {
            position: noisy_position,
        };

        self.last_reading.clone()
    }
}


#[derive(Debug, Clone)]
pub struct UWB {
    noise_seed: Option<u64>,
    pub pos_noise_sigma: Vector3<f64>,
    pub pos_offset: Vector3<f64>,
    pub origin: Vector3<f64>,
    pub range: f64,
    pub last_reading: UWBReading,

    pub update_rate: f64, // This is in updates per second
    system_time: f64,
    pub acquired_at: Option<f64>,
}

#[derive(Debug, Clone)]
pub struct UWBReading {
    pub position: Vector3<f64>,
}

impl UWB {
    pub fn set_noise_seed(&mut self, seed: Option<u64>) {
        self.noise_seed = seed;
    }

    pub fn new(pos_noise_sigma: Vector3<f64>, pos_offset: Vector3<f64>, origin: Vector3<f64>, range: f64, update_rate: f64) -> Self {
        Self {
            noise_seed: None,
            pos_noise_sigma,
            pos_offset,
            origin,
            range,
            last_reading: UWBReading {
                position: origin.clone(),
            },
            update_rate,
            system_time: 0.0,
            acquired_at: None,
        }
    }

    pub fn default() -> Self {
        // Per-axis 1-sigma [m]. sqrt(0.01): the variance vehicles/monarch/flight-software's navigator assumes for UWB,
        // about what DW1000-class ranging gives after multilateration.
        let uwb_position_noise_sigma = Vector3::repeat(0.01_f64.sqrt());
        let uwb_position_offset = Vector3::zeros();
        let uwb_origin = Vector3::zeros();
        let uwb_range = 8.0;
        let uwb_update_rate = 5.0;

        Self::new(uwb_position_noise_sigma, uwb_position_offset, uwb_origin, uwb_range, uwb_update_rate)
    }

    pub fn update(&mut self, position: Vector3<f64>, system_time: f64) -> UWBReading {
        let elapsed_time = system_time - self.system_time;
        if elapsed_time < 1.0 / self.update_rate {
            return self.last_reading.clone();
        }
        
        self.system_time = system_time;

        if (position - self.origin).norm() > self.range {
            // Out of range behavior simply returns the last valid read. Check with Avionics for actual behavior
            return self.last_reading.clone();
        } else {
            let mut rng = rand::rng();

            let noisy_position = position + self.pos_offset + sensor_noise_3d(&self.pos_noise_sigma, self.noise_seed, system_time, 0, &mut rng);

            self.acquired_at = Some(system_time);
            self.last_reading = UWBReading {
                position: noisy_position,
            };

            return self.last_reading.clone();
        }
    }
}


/// Main throttle valve: a geared motor that slews the valve toward the angle the fluid model
/// says the commanded thrust needs. The engine only gets what the valve passes.
#[derive(Debug, Clone)]
pub struct MTV {
    /// Valve angle [deg], 0 = closed, 90 = wide open
    pub angle: f64,
    /// Valve angular rate [deg/s]
    pub ang_vel: f64,
    /// Valve angular acceleration [deg/s^2]
    pub ang_accel: f64,
    /// Angle the valve is driving toward [deg]
    pub target_angle: f64,

    /// Motor no-load speed [deg/s]
    pub unloaded_speed: f64,
    /// Motor stall torque [same units as valve_torque]
    pub stall_torque: f64,
    pub p_gain: f64,

    /// Torque the valve needs to turn; the speed limit falls linearly with it
    pub valve_torque: f64,

    pub update_rate: f64,
    system_time: f64,
}

#[derive(Debug, Clone)]
pub struct MTVEffect {
    pub angle: f64,
    pub ang_vel: f64,
    pub ang_accel: f64,
    /// Thrust the valve passes at its current angle [N]: the command once the valve has
    /// arrived, the thrust at the actual angle while it is still moving
    pub thrust_delivered: f64,
}

/// Within this many degrees the valve counts as settled on its target
const MTV_SETTLED_DEG: f64 = 0.1;

impl MTV {
    pub fn new(angle: f64, ang_vel: f64, ang_accel: f64, unloaded_speed: f64, stall_torque: f64, p_gain: f64, valve_torque: f64, update_rate: f64) -> Self {
        Self {
            angle,
            ang_vel,
            ang_accel,
            target_angle: angle,
            unloaded_speed,
            stall_torque,
            p_gain,
            valve_torque,
            update_rate,
            system_time: 0.0,
        }
    }

    pub fn default() -> Self {
        let mtv_angle = 0.0; // closed on the pad
        let mtv_ang_vel = 0.0;
        let mtv_ang_accel = 0.0;
        let mtv_unloaded_speed = 60.0;
        let mtv_stall_torque = 70.0;
        let mtv_p_gain = 1000.0;
        let mtv_valve_torque = 30.0;
        let mtv_update_rate = 200.0;

        Self::new(mtv_angle, mtv_ang_vel, mtv_ang_accel, mtv_unloaded_speed, mtv_stall_torque, mtv_p_gain, mtv_valve_torque, mtv_update_rate)
    }

    /// Slew rate limit with the valve's load on the motor [deg/s]
    pub fn speed_limit(&self) -> f64 {
        let load_factor = (self.valve_torque / self.stall_torque).min(1.0);
        self.unloaded_speed * (1.0 - load_factor)
    }

    /// Valve angle the fluid model needs for `thrust` [deg]. A thrust beyond what the valve can
    /// restrict to opens it wide; one below its closed-valve leak closes it.
    pub fn angle_for_thrust(thrust: f64, thermo_fluid_solver: &mut ThermoFluidSolver, dt: f64) -> f64 {
        if thrust <= 0.0 {
            return 0.0;
        }
        match thermo_fluid_solver.thrust_to_valve_angle(thrust, dt) {
            Ok(angle) => angle.clamp(0.0, 90.0),
            Err("TooLow") => 0.0,
            Err(_) => 90.0,
        }
    }

    /// Put the valve where `thrust` needs it, at rest (for starts in the air)
    pub fn preset(&mut self, thrust: f64, thermo_fluid_solver: &mut ThermoFluidSolver, dt: f64) {
        self.angle = Self::angle_for_thrust(thrust, thermo_fluid_solver, dt);
        self.target_angle = self.angle;
        self.ang_vel = 0.0;
        self.ang_accel = 0.0;
    }

    pub fn update(&mut self, target_thrust: f64, thermo_fluid_solver: &mut ThermoFluidSolver, dt: f64, system_time: f64) -> MTVEffect {
        let elapsed_time = system_time - self.system_time;
        if elapsed_time < 1.0 / self.update_rate {
            // angular velocity stays constant, therefore angular acceleration is zero, but angle does update
            self.ang_accel = 0.0;
            self.angle += self.ang_vel * dt;
            self.angle = nalgebra::clamp(self.angle, 0.0, 90.0);
        } else {
            self.system_time = system_time;
            self.target_angle = Self::angle_for_thrust(target_thrust, thermo_fluid_solver, dt);

            let error = self.target_angle - self.angle;
            // Never overshoot the target within one tick
            let command = (error * self.p_gain).clamp(-error.abs() / dt, error.abs() / dt);
            let speed_limit = self.speed_limit();

            let prev_ang_vel = self.ang_vel;
            self.ang_vel = command.clamp(-speed_limit, speed_limit);
            self.ang_accel = (self.ang_vel - prev_ang_vel) / dt;
            self.angle += self.ang_vel * dt;
            self.angle = nalgebra::clamp(self.angle, 0.0, 90.0);
        }

        // No command, no flow (the engine is shut down). Otherwise the engine gets what the
        // valve passes: the command once the valve is there, else the thrust at the actual angle.
        let thrust_delivered = if target_thrust <= 0.0 {
            0.0
        } else if (self.angle - self.target_angle).abs() < MTV_SETTLED_DEG {
            target_thrust
        } else {
            thermo_fluid_solver.valve_angle_to_thrust(self.angle, 2.0 * target_thrust.max(1000.0), dt).thrust_realized
        };

        MTVEffect {
            angle: self.angle,
            ang_vel: self.ang_vel,
            ang_accel: self.ang_accel,
            thrust_delivered,
        }
    }
}

/// Thrust vector control: a two-axis gimbal driven by linear actuators, plus the throttle valve.
///
/// Gimbal angles follow the controller's convention, `[x, y]` with the thrust direction
/// `gimbal_rotation([x, y]) * z = (cos y sin x, sin y, cos y cos x)`. Each axis slews toward
/// its command as fast as its actuator moves, and stops at `range`.
#[derive(Debug, Clone)]
pub struct TVC {
    pub mtv: MTV,
    /// Actual gimbal angles [rad]
    pub angles: Vector2<f64>,
    /// Gimbal angle rates [rad/s]
    pub rates: Vector2<f64>,
    /// Slew limit per axis with the gimbal centred [rad/s]
    pub max_slew_rate: Vector2<f64>,
    /// How each actuator is connected: the slew limit then changes with the angle, because it is the
    /// actuator whose speed is limited. None: the same limit at every angle.
    pub linkage: Option<GimbalLinkages>,
    /// Engine angular velocity relative to the body last tick, body frame [rad/s]
    engine_rel_ang_vel: Vector3<f64>,
}

#[derive(Debug, Clone)]
pub struct TVCEffect {
    pub thrust: Vector3<f64>,
    pub torque: Vector3<f64>,
}

impl TVC {
    pub fn new(mtv: MTV, max_slew_rate: Vector2<f64>, linkage: Option<GimbalLinkages>) -> Self {
        Self {
            mtv,
            angles: Vector2::zeros(),
            rates: Vector2::zeros(),
            max_slew_rate,
            linkage,
            engine_rel_ang_vel: Vector3::zeros(),
        }
    }

    /// The actuators of `vehicles/monarch/vehicle.toml`.
    pub fn default() -> Self {
        let tvc = vehicle::full_scale().tvc;
        let linkage = tvc.linkage.expect("vehicle.toml describes the gimbal linkages");
        let speed = tvc.actuator_speed.expect("vehicle.toml gives the gimbal actuator speed");
        let rate = |axis: Linkage| {
            let travel = if matches!(axis, Linkage::Servo(_)) { speed.to_radians() } else { speed };
            travel / axis.travel_per_rad(0.0)
        };
        Self::new(MTV::default(), Vector2::new(rate(linkage.theta), rate(linkage.phi)), Some(linkage))
    }

    /// Body-frame orientation the plant applies to both the engine and its thrust.
    pub fn gimbal_rotation(command: Vector3<f64>) -> UnitQuaternion<f64> {
        let y_rotation = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), command.x);
        let x_rotation = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), -command.y);
        y_rotation * x_rotation
    }

    /// Rotation of the engine at its actual gimbal angles
    pub fn actual_rotation(&self) -> UnitQuaternion<f64> {
        Self::gimbal_rotation(Vector3::new(self.angles.x, self.angles.y, 0.0))
    }

    /// Engine angular velocity relative to the body, body frame, for angles `a` and rates `r`:
    /// d/dt [Ry(a.x) Rx(-a.y)] = a.x' y + Ry(a.x) (-a.y' x)
    fn relative_ang_vel(a: Vector2<f64>, r: Vector2<f64>) -> Vector3<f64> {
        Vector3::new(-r.y * a.x.cos(), r.x, r.y * a.x.sin())
    }

    /// Slew the gimbal toward `command` (rad) within the rate limit and `range` (rad).
    /// Returns the engine's angular acceleration relative to the body this tick (body frame).
    pub fn step_gimbal(&mut self, command: Vector2<f64>, range: f64, dt: f64) -> Vector3<f64> {
        let target = command.map(|c| c.clamp(-range, range));
        let slew = |axis: Option<Linkage>, angle: f64, target: f64, rate: f64| match axis {
            Some(l) => l.step_toward(angle, target, rate * dt * l.travel_per_rad(0.0)) - angle,
            None => (target - angle).clamp(-rate * dt, rate * dt),
        };
        let step = Vector2::new(
            slew(self.linkage.map(|l| l.theta), self.angles.x, target.x, self.max_slew_rate.x),
            slew(self.linkage.map(|l| l.phi), self.angles.y, target.y, self.max_slew_rate.y),
        );
        self.angles += step;
        self.rates = step / dt;
        let rel = Self::relative_ang_vel(self.angles, self.rates);
        let rel_accel = (rel - self.engine_rel_ang_vel) / dt;
        self.engine_rel_ang_vel = rel;
        rel_accel
    }

    /// Thrust and torque on the body, body frame, about the vehicle CoM.
    ///
    /// `lever_arm` runs from the CoM to the gimbal pivot. Swinging the engine takes angular
    /// momentum from the body: the reaction is `-I_pivot * engine angular acceleration`, with
    /// `engine_pivot_inertia` the engine's inertia about the pivot (body frame).
    pub fn effect(&self, thrust_realized: f64, lever_arm: Vector3<f64>, engine_pivot_inertia: Matrix3<f64>, engine_rel_ang_accel: Vector3<f64>) -> TVCEffect {
        let thrust_vector = self.actual_rotation().transform_vector(&Vector3::new(0.0, 0.0, thrust_realized));
        let thrust_torque = lever_arm.cross(&thrust_vector);
        let reaction_torque = -(engine_pivot_inertia * engine_rel_ang_accel);
        TVCEffect {
            thrust: thrust_vector,
            torque: thrust_torque + reaction_torque,
        }
    }
}


#[derive(Debug, Clone)]
pub struct RCS {
    pub thrust: f64, // this is per thruster
    pub lever_arm: f64,
    last_command: f64,

    pub nitrogen_consumption_rate: f64, // this is in kg/s

    pub update_rate: f64, // This is in updates per second
    system_time: f64,
}

#[derive(Debug, Clone)]
pub struct RCSEffect {
    pub torque: Vector3<f64>,
    pub nitrogen_mass: f64,
}

impl RCS {
    pub fn new(thrust: f64, lever_arm: f64, nitrogen_consumption_rate: f64, update_rate: f64) -> Self{
        Self {
            thrust,
            lever_arm,
            last_command: 0.0,
            nitrogen_consumption_rate,
            update_rate,
            system_time: 0.0,
        }
    }

    pub fn default() -> Self {
        // TODO: Update these placeholder values with actual RCS hardware data
        //       once the team has better loadcell calibration numbers.
        let rcs_thrust = 10.0;
        let rcs_lever_arm = 0.15;
        let rcs_nitrogen_consumption_rate = 0.1;
        let rcs_update_rate = 10.0;

        Self::new(rcs_thrust, rcs_lever_arm, rcs_nitrogen_consumption_rate, rcs_update_rate)
    }

    // Each RCS valve controls a pair of thrusters for one roll direction.
    //   rcs1_mv open → clockwise roll  (negative Z torque)
    //   rcs2_mv open → counter-clockwise roll (positive Z torque)
    //
    // Both valves can be open simultaneously (each is independently controlled).
    // When both are open the torques cancel but N2 is consumed by both pairs.
    pub fn update(&mut self, rcs1_open: bool, rcs2_open: bool, nitrogen_mass: f64, dt: f64, system_time: f64) -> RCSEffect {
        let mut remaining_nitrogen_mass = nitrogen_mass;

        let elapsed_time = system_time - self.system_time;
        // Determine the effective valve states — hold previous state between update ticks
        // Encoding: 2.0 = both open, 1.0 = rcs1 only, -1.0 = rcs2 only, 0.0 = neither
        let (active_rcs1, active_rcs2) = if elapsed_time < 1.0 / self.update_rate {
            // Between update ticks: hold previous command
            let prev_rcs1 = self.last_command == 1.0 || self.last_command == 2.0;
            let prev_rcs2 = self.last_command == -1.0 || self.last_command == 2.0;
            (prev_rcs1, prev_rcs2)
        } else {
            self.system_time = system_time;
            // Encode the current valve state into last_command for hold logic
            if rcs1_open && rcs2_open {
                self.last_command = 2.0;
            } else if rcs1_open {
                self.last_command = 1.0;
            } else if rcs2_open {
                self.last_command = -1.0;
            } else {
                self.last_command = 0.0;
            }
            (rcs1_open, rcs2_open)
        };
        
        let torque_per_pair = 2.0 * self.thrust * self.lever_arm;
        let mut torque = Vector3::zeros();
        // A pair fires only while there is nitrogen to feed it; the tank never goes below empty.
        let mut fire = |remaining: &mut f64| -> bool {
            if *remaining <= 0.0 {
                return false;
            }
            *remaining = (*remaining - self.nitrogen_consumption_rate * dt).max(0.0);
            true
        };

        if active_rcs1 && fire(&mut remaining_nitrogen_mass) {
            // rcs1_mv open → Negative Z Torque (clockwise from top view)
            torque.z -= torque_per_pair;
        }
        if active_rcs2 && fire(&mut remaining_nitrogen_mass) {
            // rcs2_mv open → Positive Z Torque (counter-clockwise from top view)
            torque.z += torque_per_pair;
        }

        RCSEffect {
            torque,
            nitrogen_mass: remaining_nitrogen_mass,
        }
    }
}

/// A simulated pressure transducer (PT) that measures static pressure at a
/// specific point in the propellant feed system.
///
/// Unlike inertial sensors (IMU) or radio-based sensors (GPS, UWB), pressure
/// transducers are direct-measurement devices and are extremely stable.
/// Aerospace piezoresistive PTs typically achieve ±0.1–0.5% of Full Scale
/// Output (FSO) total accuracy, with the dominant error source being a fixed
/// calibration offset (bias) rather than random noise.  For a 100 bar FS
/// sensor, actual measurement noise is on the order of ±0.005 bar — effectively
/// negligible step-to-step.
///
/// Each PT outputs a scalar pressure reading [bar] with a small Gaussian noise
/// component and an optional fixed bias.  A configurable update rate models
/// the real sensor's sample-and-hold behaviour.
///
/// PTs on this vehicle:
///   - m2_pt  : Downstream of the MTV, before the check valve.
///              Reads the line pressure between the throttle valve and engine.
///   - o_pt   : Immediately downstream of the N2O run tank, before o_vnt.
///              Used by the vent controller to decide whether/how long to
///              open the oxidizer vent valve.
///   - oa_pt  : Upstream of the N2O run tank, downstream of r_mv.
///              Reads the regulated nitrogen supply pressure entering the
///              run tank.
#[derive(Debug, Clone)]
pub struct PressureTransducer {
    noise_seed: Option<u64>,
    /// Human-readable label for logging (e.g. "m2-pt")
    pub label: String,
    /// Standard deviation of the Gaussian measurement noise [bar].
    /// Typical value for a 100 bar FS piezoresistive PT is ~0.005 bar.
    pub noise_sigma: f64,
    /// Fixed measurement bias (calibration offset) [bar]
    pub bias: f64,
    /// Most recent output (held between update ticks)
    pub last_reading: PTReading,
    /// Sensor sample rate [Hz] — piezoresistive PTs commonly run at 1 kHz+
    pub update_rate: f64,
    /// Internal clock tracking when the last update was issued
    system_time: f64,
}

/// A single pressure transducer reading.
#[derive(Debug, Clone)]
pub struct PTReading {
    /// Measured pressure [bar], including noise and bias
    pub pressure_bar: f64,
}

impl PressureTransducer {
    pub fn set_noise_seed(&mut self, seed: Option<u64>) {
        self.noise_seed = seed;
    }

    pub fn new(label: &str, noise_sigma: f64, bias: f64, update_rate: f64) -> Self {
        Self {
            noise_seed: None,
            label: label.to_string(),
            noise_sigma,
            bias,
            last_reading: PTReading { pressure_bar: 0.0 },
            update_rate,
            system_time: 0.0,
        }
    }

    /// Convenience constructor with realistic defaults for a 0–100 bar
    /// aerospace piezoresistive PT:
    ///   - 0.005 bar noise sigma  (~0.005% FS — essentially negligible)
    ///   - Zero bias
    ///   - 1000 Hz sample rate
    pub fn default_with_label(label: &str) -> Self {
        Self::new(label, 0.005, 0.0, 1000.0)
    }

    /// Feed the sensor the true local pressure.  Returns a (possibly stale)
    /// reading.  Between update ticks the previous value is returned unchanged,
    /// matching sample-and-hold hardware behaviour.
    pub fn update(&mut self, true_pressure_bar: f64, system_time: f64) -> PTReading {
        let elapsed = system_time - self.system_time;
        if elapsed < 1.0 / self.update_rate {
            return self.last_reading.clone();
        }

        self.system_time = system_time;

        let mut rng = rand::rng();
        let noise = match self.noise_seed {
            Some(seed) => crate::noise::noise_1d(seed, system_time, self.noise_sigma),
            None => noise_1_d(self.noise_sigma, &mut rng),
        };

        self.last_reading = PTReading {
            pressure_bar: true_pressure_bar + self.bias + noise,
        };

        self.last_reading.clone()
    }
}


// Helper to generate 3D noise
fn sensor_noise_3d(sigma: &Vector3<f64>, seed: Option<u64>, time_s: f64, channel: u64, rng: &mut ThreadRng) -> Vector3<f64> {
    match seed {
        Some(seed) => crate::noise::noise_3d(seed, time_s, channel, sigma),
        None => noise_3_d(sigma, rng),
    }
}

// Existing public helper signature and default behavior are preserved.
pub fn noise_3_d(sigma: &Vector3<f64>, rng: &mut ThreadRng) -> Vector3<f64> {
    let n_x = Normal::new(0.0, sigma.x).unwrap().sample(rng);
    let n_y = Normal::new(0.0, sigma.y).unwrap().sample(rng);
    let n_z = Normal::new(0.0, sigma.z).unwrap().sample(rng);
    Vector3::new(n_x, n_y, n_z)
}

// Helper to generate 3D noise
pub fn noise_1_d(sigma: f64, rng: &mut ThreadRng) -> f64 {
    Normal::new(0.0, sigma).unwrap().sample(rng)
}

#[cfg(test)]
mod acquisition_tests {
 use super::*;
 #[test]
 fn timestamp_tracks_success_not_attempt_or_value_change() {
  let mut u=UWB::default(); assert_eq!(u.acquired_at,None);
  u.update(Vector3::zeros(),0.21); assert_eq!(u.acquired_at,Some(0.21));
  u.update(Vector3::new(0.0,0.0,20.0),0.42); assert_eq!(u.acquired_at,Some(0.21));
  u.update(Vector3::zeros(),0.43); assert_eq!(u.acquired_at,Some(0.21));
  u.update(Vector3::zeros(),0.64); assert_eq!(u.acquired_at,Some(0.64));
 }
}

#[cfg(test)]
mod imu_frame_tests {
    use super::*;

    fn quiet_imu() -> IMU {
        let mut imu = IMU::default();
        imu.accel_noise_sigma = Vector3::zeros();
        imu.gyro_noise_sigma = Vector3::zeros();
        imu.mag_noise_sigma = Vector3::zeros();
        imu
    }

    #[test]
    fn gyro_reports_the_body_rate_unrotated_at_any_attitude() {
        let mut imu = quiet_imu();
        // 90 deg about z, then tilted: any rotation of the body rate would show up here
        let attitude = UnitQuaternion::from_euler_angles(0.3, -0.4, std::f64::consts::FRAC_PI_2);
        let body_rate = Vector3::new(0.1, -0.2, 0.3);
        let reading = imu.update(Vector3::zeros(), body_rate, attitude, 1.0);
        assert!((reading.gyro - body_rate).norm() < 1e-12, "gyro {:?}", reading.gyro);
    }

    #[test]
    fn accelerometer_and_magnetometer_rotate_world_vectors_into_the_body() {
        let mut imu = quiet_imu();
        let attitude = UnitQuaternion::from_euler_angles(0.3, -0.4, 1.2);
        let reading = imu.update(Vector3::zeros(), Vector3::zeros(), attitude, 1.0);
        let expected_accel = attitude.inverse_transform_vector(&Vector3::new(0.0, 0.0, vehicle::G0));
        assert!((reading.accel - expected_accel).norm() < 1e-12);
        let expected_mag = attitude.inverse_transform_vector(&imu.earth_mag);
        assert!((reading.mag - expected_mag).norm() < 1e-18);
    }

    #[test]
    fn magnetometer_noise_is_per_sample_and_independent_of_rate() {
        let samples = 4000;
        let spread = |update_rate: f64| {
            let mut imu = IMU::default();
            imu.update_rate = update_rate;
            let mut sum_sq = 0.0;
            for k in 1..=samples {
                let t = k as f64 / update_rate;
                let reading = imu.update(Vector3::zeros(), Vector3::zeros(), UnitQuaternion::identity(), t);
                sum_sq += (reading.mag.x - imu.earth_mag.x).powi(2);
            }
            (sum_sq / samples as f64).sqrt()
        };
        let sigma = IMU::default().mag_noise_sigma.x;
        for rate in [100.0, 300.0, 1000.0] {
            let measured = spread(rate);
            assert!((measured / sigma - 1.0).abs() < 0.1, "rate {rate}: sigma {measured} vs {sigma}");
        }
    }

    #[test]
    fn position_sensors_default_to_nonzero_noise() {
        assert!(GPS::default().pos_noise_sigma.min() > 0.0);
        assert!(UWB::default().pos_noise_sigma.min() > 0.0);
        assert!(UWB::default().pos_noise_sigma.max() < GPS::default().pos_noise_sigma.min());
    }
}

#[cfg(test)]
mod actuator_tests {
    use super::*;

    #[test]
    fn throttle_valve_lags_the_command_and_the_engine_gets_what_it_passes() {
        let mut solver = ThermoFluidSolver::default();
        let mut mtv = MTV::default();
        let dt = 0.01;
        let target = MTV::angle_for_thrust(800.0, &mut solver, dt);
        assert!(target > 5.0 && target < 30.0, "800 N needs {target} deg");
        let first = mtv.update(800.0, &mut solver, dt, dt);
        // One tick of slewing from closed: far short of the angle and of 800 N
        assert!((first.angle - mtv.speed_limit() * dt).abs() < 1e-9);
        assert!(first.thrust_delivered < 400.0, "delivered {}", first.thrust_delivered);
        let mut t = dt;
        let mut last = first.thrust_delivered;
        while (mtv.angle - target).abs() >= MTV_SETTLED_DEG {
            t += dt;
            let effect = mtv.update(800.0, &mut solver, dt, t);
            assert!(effect.thrust_delivered >= last - 1.0, "thrust should rise as the valve opens");
            last = effect.thrust_delivered;
            assert!(t < 2.0, "valve never arrived");
        }
        // Arrival time is the slew: target / speed limit
        assert!((t - target / mtv.speed_limit()).abs() < 3.0 * dt);
        let settled = mtv.update(800.0, &mut solver, dt, t + dt);
        assert_eq!(settled.thrust_delivered, 800.0);
        // Shutdown: no flow
        assert_eq!(mtv.update(0.0, &mut solver, dt, t + 2.0 * dt).thrust_delivered, 0.0);
    }

    #[test]
    fn throttle_valve_opens_wide_for_thrust_it_cannot_restrict_to() {
        let mut solver = ThermoFluidSolver::default();
        let wide = MTV::angle_for_thrust(5000.0, &mut solver, 0.01);
        assert!(wide >= 19.0, "wide open is {wide}");
        assert_eq!(MTV::angle_for_thrust(0.0, &mut solver, 0.01), 0.0);
    }

    #[test]
    fn gimbal_slews_at_its_rate_limit_and_stops_at_its_range() {
        let mut tvc = TVC::default();
        let dt = 0.01;
        let range = 15_f64.to_radians();
        // The actuator covers the same length every tick, which turns the gimbal faster further out.
        let step = |tvc: &mut TVC| {
            let before = tvc.angles.x;
            tvc.step_gimbal(Vector2::new(0.5, -0.5), range, dt);
            assert_eq!(tvc.angles.x, -tvc.angles.y);
            (100.0 * (tvc.angles.x.sin() - before.sin()), tvc.angles.x - before)
        };
        let steps: Vec<_> = (0..15).map(|_| step(&mut tvc)).collect();
        assert!(steps.iter().all(|(mm, _)| (mm - 1.4986).abs() < 1e-6), "{steps:?}");
        assert!(steps[14].1 > 1.02 * steps[0].1);
        let mut constant = TVC { linkage: None, ..TVC::default() };
        constant.step_gimbal(Vector2::new(0.5, -0.5), range, dt);
        assert!((constant.angles.x - 0.014986).abs() < 1e-9 && constant.angles.y == -constant.angles.x);
        for _ in 0..100 {
            tvc.step_gimbal(Vector2::new(0.5, -0.5), range, dt);
        }
        assert!((tvc.angles.x - range).abs() < 1e-12);
        assert!((tvc.angles.y + range).abs() < 1e-12);
        assert_eq!(tvc.rates, Vector2::zeros());
        // A small step arrives in one tick without overshoot
        tvc.step_gimbal(Vector2::new(range - 0.001, -range), range, dt);
        assert!((tvc.angles.x - (range - 0.001)).abs() < 1e-12);
    }

    #[test]
    fn swinging_the_engine_pushes_back_on_the_body_and_thrust_follows_the_actual_angle() {
        let mut tvc = TVC::default();
        let dt = 0.01;
        let pivot_inertia = Matrix3::from_diagonal(&Vector3::new(1.5, 1.5, 0.1));
        // Start swinging about body y (positive x gimbal)
        let accel = tvc.step_gimbal(Vector2::new(0.2, 0.0), 0.3, dt);
        assert!(accel.y > 0.0 && accel.x.abs() < 1e-12);
        let effect = tvc.effect(0.0, Vector3::new(0.0, 0.0, -0.5), pivot_inertia, accel);
        assert!((effect.torque - (-(pivot_inertia * accel))).norm() < 1e-12);
        assert!(effect.torque.y < 0.0);
        // Angular momentum handed to the body over the whole swing is -I * final rate
        let mut momentum = effect.torque * dt;
        for _ in 0..50 {
            let accel = tvc.step_gimbal(Vector2::new(0.2, 0.0), 0.3, dt);
            momentum += tvc.effect(0.0, Vector3::zeros(), pivot_inertia, accel).torque * dt;
        }
        assert!(momentum.norm() < 1e-9, "engine came to rest, net momentum {momentum:?}");
        // Thrust points along the actual (not commanded) engine axis
        let effect = tvc.effect(1000.0, Vector3::zeros(), pivot_inertia, Vector3::zeros());
        let expected = TVC::gimbal_rotation(Vector3::new(0.2, 0.0, 0.0)) * Vector3::new(0.0, 0.0, 1000.0);
        assert!((effect.thrust - expected).norm() < 1e-9);
    }
}
