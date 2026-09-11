use monoprop_common::{ControlCommand, FlightMode, GpsSample, ImuSample, NavState, TelemetryFrame};

const GRAVITY_MPS2: f32 = 9.80665;
const GPS_POSITION_BLEND: f32 = 0.15;
const GPS_VELOCITY_BLEND: f32 = 0.25;

#[derive(Debug, Clone, Copy, Default)]
pub struct ControlLoopInputs {
    pub nav: NavState,
    pub mode: FlightMode,
}

#[derive(Default)]
pub struct OnboardEstimator {
    state: NavState,
    home_fix: Option<GpsSample>,
    last_update_us: u64,
}

impl OnboardEstimator {
    pub fn update(&mut self, imu: ImuSample, gps: Option<GpsSample>) -> NavState {
        let dt = self.compute_dt_s(imu.timestamp_us);

        for axis in 0..3 {
            self.state.attitude_rpy_rad[axis] += imu.gyro_rps[axis] * dt;
            self.state.angular_rate_rps[axis] = imu.gyro_rps[axis];
        }

        let accel_world = [
            imu.accel_mps2[0],
            imu.accel_mps2[1],
            imu.accel_mps2[2] - GRAVITY_MPS2,
        ];

        for axis in 0..3 {
            self.state.velocity_mps[axis] += accel_world[axis] * dt;
            self.state.position_m[axis] += self.state.velocity_mps[axis] * dt;
        }

        if let Some(fix) = gps {
            self.fuse_gps(fix);
        }

        self.state
    }

    fn compute_dt_s(&mut self, now_us: u64) -> f32 {
        let dt = if self.last_update_us == 0 {
            0.01
        } else {
            let delta_us = now_us.saturating_sub(self.last_update_us);
            (delta_us as f32) * 1.0e-6
        };
        self.last_update_us = now_us;
        dt
    }

    fn fuse_gps(&mut self, gps: GpsSample) {
        if !gps.fix_valid {
            return;
        }

        let home = match self.home_fix {
            Some(home) => home,
            None => {
                self.home_fix = Some(gps);
                self.state.position_m = [0.0; 3];
                self.state.velocity_mps = gps.ground_speed_ned_mps;
                return;
            }
        };

        let north_m = ((gps.latitude_deg - home.latitude_deg) as f32) * 111_132.0;
        let avg_lat_rad = (((gps.latitude_deg + home.latitude_deg) * 0.5) as f32).to_radians();
        let east_m =
            ((gps.longitude_deg - home.longitude_deg) as f32) * 111_320.0 * avg_lat_rad.cos();
        let up_m = gps.altitude_m - home.altitude_m;

        let gps_position = [north_m, east_m, up_m];

        for axis in 0..3 {
            self.state.position_m[axis] = blend(
                self.state.position_m[axis],
                gps_position[axis],
                GPS_POSITION_BLEND,
            );
            self.state.velocity_mps[axis] = blend(
                self.state.velocity_mps[axis],
                gps.ground_speed_ned_mps[axis],
                GPS_VELOCITY_BLEND,
            );
        }
    }
}

pub struct FlightComputer {
    mode: FlightMode,
    estimator: OnboardEstimator,
    latest_command: ControlCommand,
    telemetry_sequence: u32,
}

impl FlightComputer {
    pub fn new() -> Self {
        Self {
            mode: FlightMode::Boot,
            estimator: OnboardEstimator::default(),
            latest_command: ControlCommand::default(),
            telemetry_sequence: 0,
        }
    }

    pub fn mode(&self) -> FlightMode {
        self.mode
    }

    pub fn update(&mut self, imu: ImuSample, gps: Option<GpsSample>) -> NavState {
        let nav = self.estimator.update(imu, gps);
        if self.mode == FlightMode::Boot {
            self.mode = FlightMode::Safe;
        }
        nav
    }

    pub fn apply_command(&mut self, command: ControlCommand) {
        self.mode = command.mode;
        self.latest_command = clamp_command(command);
    }

    pub fn control_loop_inputs(&self) -> ControlLoopInputs {
        ControlLoopInputs {
            nav: self.estimator.state,
            mode: self.mode,
        }
    }

    pub fn build_telemetry(
        &mut self,
        imu: ImuSample,
        gps_fix: bool,
        nav: NavState,
    ) -> TelemetryFrame {
        let frame = TelemetryFrame {
            sequence: self.telemetry_sequence,
            mode: self.mode,
            gps_fix,
            link_ok: matches!(
                self.mode,
                FlightMode::Safe | FlightMode::Armed | FlightMode::Flight | FlightMode::Land
            ),
            imu,
            nav,
        };
        self.telemetry_sequence = self.telemetry_sequence.wrapping_add(1);
        frame
    }
}

fn clamp_command(mut command: ControlCommand) -> ControlCommand {
    command.thrust_norm = command.thrust_norm.clamp(0.0, 1.0);
    command.gimbal_rad[0] = command.gimbal_rad[0].clamp(-0.75, 0.75);
    command.gimbal_rad[1] = command.gimbal_rad[1].clamp(-0.75, 0.75);
    command
}

fn blend(current: f32, measurement: f32, alpha: f32) -> f32 {
    (1.0 - alpha) * current + alpha * measurement
}
