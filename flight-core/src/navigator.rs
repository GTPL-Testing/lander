#[cfg(feature = "external-navigation")]
mod implementation {
    use crate::state::{ImuData, SensorData, VehicleState};
    use crate::traits::Navigator;
    use ndarray::{Array2, arr1};
    use rust_ekf::UpdateOutcome;
    use rust_ekf::es_ekf::filter::ErrorStateKalmanFilter;
    use rust_ekf::models::full_state_esekf::RocketState;

    const ERROR_STATE_DIM: usize = 15;
    const GRAVITY_MPS2: f64 = 9.80665;
    const POSITION_GATE: f64 = 20.0;
    const VELOCITY_GATE: f64 = 20.0;
    const ATTITUDE_GATE: f64 = 12.0;
    const DEFAULT_DT_S: f64 = 0.01;

    #[derive(Debug, Clone, Copy)]
    pub struct MonopropNavigatorConfig {
        pub gps_position_std_m: f64,
        pub gps_velocity_std_mps: f64,
        pub uwb_position_std_m: f64,
        pub accel_tilt_std: f64,
        pub accel_stationary_gate_mps2: f64,
        pub gyro_stationary_gate_rps: f64,
        pub mass_kg: f32,
        pub dry_mass_kg: f32,
    }

    impl Default for MonopropNavigatorConfig {
        fn default() -> Self {
            Self {
                gps_position_std_m: 2.5,
                gps_velocity_std_mps: 0.75,
                uwb_position_std_m: 0.2,
                accel_tilt_std: 0.08,
                accel_stationary_gate_mps2: 0.75,
                gyro_stationary_gate_rps: 0.35,
                mass_kg: 0.7,
                dry_mass_kg: 0.55,
            }
        }
    }

    pub struct MonopropNavigator {
        pub ekf_es: ErrorStateKalmanFilter<RocketState>,
        config: MonopropNavigatorConfig,
        last_update_s: Option<f64>,
        initialized_tilt: bool,
    }

    impl Default for MonopropNavigator {
        fn default() -> Self {
            Self::new(MonopropNavigatorConfig::default())
        }
    }

    impl MonopropNavigator {
        pub fn new(config: MonopropNavigatorConfig) -> Self {
            let initial_nominal = arr1(&[
                0.0, 0.0, 0.0, // position
                0.0, 0.0, 0.0, // velocity
                1.0, 0.0, 0.0, 0.0, // quaternion
                0.0, 0.0, 0.0, // accel bias
                0.0, 0.0, 0.0, // gyro bias
            ]);
            let initial_p = RocketState::initial_covariance();
            let q = RocketState::process_noise(DEFAULT_DT_S);

            Self {
                ekf_es: ErrorStateKalmanFilter::new(initial_nominal, initial_p, q, RocketState),
                config,
                last_update_s: None,
                initialized_tilt: false,
            }
        }

        pub fn filter(&self) -> &ErrorStateKalmanFilter<RocketState> {
            &self.ekf_es
        }

        fn sync_process_noise(&mut self, dt_s: f64) {
            self.ekf_es.process_noise = RocketState::process_noise(dt_s);
        }

        fn initialize_tilt_from_accel(&mut self, accel_mps2: [f32; 3]) {
            let accel = [
                accel_mps2[0] as f64,
                accel_mps2[1] as f64,
                accel_mps2[2] as f64,
            ];
            let gravity_body = normalize3(accel);
            if gravity_body == [0.0, 0.0, 0.0] {
                return;
            }

            let roll = gravity_body[1].atan2(gravity_body[2]);
            let pitch = (-gravity_body[0]).atan2(
                (gravity_body[1] * gravity_body[1] + gravity_body[2] * gravity_body[2]).sqrt(),
            );
            let quat = quaternion_from_euler(roll, pitch, 0.0);
            self.ekf_es.nominal_state[6] = quat[0];
            self.ekf_es.nominal_state[7] = quat[1];
            self.ekf_es.nominal_state[8] = quat[2];
            self.ekf_es.nominal_state[9] = quat[3];
        }

        fn update_position(&mut self, position_m: [f32; 3], std_m: f64) -> UpdateOutcome {
            let measurement = arr1(&[
                position_m[0] as f64,
                position_m[1] as f64,
                position_m[2] as f64,
            ]);
            let prediction = arr1(&[
                self.ekf_es.nominal_state[0],
                self.ekf_es.nominal_state[1],
                self.ekf_es.nominal_state[2],
            ]);
            let mut h = Array2::<f64>::zeros((3, ERROR_STATE_DIM));
            h[[0, 0]] = 1.0;
            h[[1, 1]] = 1.0;
            h[[2, 2]] = 1.0;

            self.ekf_es.update_gated(
                &measurement,
                &prediction,
                &h,
                &(Array2::eye(3) * std_m.powi(2)),
                Some(POSITION_GATE),
            )
        }

        fn update_velocity(&mut self, velocity_mps: [f32; 3]) -> UpdateOutcome {
            let measurement = arr1(&[
                velocity_mps[0] as f64,
                velocity_mps[1] as f64,
                velocity_mps[2] as f64,
            ]);
            let prediction = arr1(&[
                self.ekf_es.nominal_state[3],
                self.ekf_es.nominal_state[4],
                self.ekf_es.nominal_state[5],
            ]);
            let mut h = Array2::<f64>::zeros((3, ERROR_STATE_DIM));
            h[[0, 3]] = 1.0;
            h[[1, 4]] = 1.0;
            h[[2, 5]] = 1.0;

            self.ekf_es.update_gated(
                &measurement,
                &prediction,
                &h,
                &(Array2::eye(3) * self.config.gps_velocity_std_mps.powi(2)),
                Some(VELOCITY_GATE),
            )
        }

        fn maybe_update_tilt(&mut self, imu: &ImuData) -> UpdateOutcome {
            let accel = [
                imu.accel_mps2[0] as f64,
                imu.accel_mps2[1] as f64,
                imu.accel_mps2[2] as f64,
            ];
            let gyro = [
                imu.gyro_rps[0] as f64,
                imu.gyro_rps[1] as f64,
                imu.gyro_rps[2] as f64,
            ];

            if (norm3(accel) - GRAVITY_MPS2).abs() > self.config.accel_stationary_gate_mps2
                || norm3(gyro) > self.config.gyro_stationary_gate_rps
            {
                return UpdateOutcome::RejectedGate { nis: f64::INFINITY };
            }

            let measurement = normalize3(accel);
            if measurement == [0.0, 0.0, 0.0] {
                return UpdateOutcome::RejectedNonFinite;
            }

            let quat = [
                self.ekf_es.nominal_state[6],
                self.ekf_es.nominal_state[7],
                self.ekf_es.nominal_state[8],
                self.ekf_es.nominal_state[9],
            ];
            let gravity_body = normalize3(rotate_world_to_body(quat, [0.0, 0.0, 1.0]));
            let mut h = Array2::<f64>::zeros((3, ERROR_STATE_DIM));
            let skew_g = skew(gravity_body);
            for row in 0..3 {
                for col in 0..3 {
                    h[[row, 6 + col]] = skew_g[row][col];
                }
            }

            self.ekf_es.update_gated(
                &arr1(&measurement),
                &arr1(&gravity_body),
                &h,
                &(Array2::eye(3) * self.config.accel_tilt_std.powi(2)),
                Some(ATTITUDE_GATE),
            )
        }

        fn into_vehicle_state(&self, sensor_data: &SensorData) -> VehicleState {
            let state = &self.ekf_es.nominal_state;
            let gyro_bias = [state[13] as f32, state[14] as f32, state[15] as f32];
            let measured_gyro = sensor_data
                .imu_data
                .map(|imu| imu.gyro_rps)
                .unwrap_or([0.0, 0.0, 0.0]);

            VehicleState {
                position_m: [state[0] as f32, state[1] as f32, state[2] as f32],
                velocity_mps: [state[3] as f32, state[4] as f32, state[5] as f32],
                attitude_quat: [
                    state[6] as f32,
                    state[7] as f32,
                    state[8] as f32,
                    state[9] as f32,
                ],
                angular_velocity_rps: [
                    measured_gyro[0] - gyro_bias[0],
                    measured_gyro[1] - gyro_bias[1],
                    measured_gyro[2] - gyro_bias[2],
                ],
                mass_kg: self.config.mass_kg,
                dry_mass_kg: self.config.dry_mass_kg,
            }
        }
    }

    impl Navigator for MonopropNavigator {
        fn update(
            &mut self,
            sensor_data: &SensorData,
            dt_s: f32,
            _in_prelaunch: bool,
        ) -> Option<VehicleState> {
            let now_s = sensor_data.timestamp_s as f64;
            let dt_s = dt_s as f64;

            if let Some(last_update_s) = self.last_update_s {
                if now_s - last_update_s < dt_s - 1.0e-6 {
                    return None;
                }
            }
            self.last_update_s = Some(now_s);

            let imu = sensor_data.imu_data?;

            if !self.initialized_tilt {
                self.initialize_tilt_from_accel(imu.accel_mps2);
                self.initialized_tilt = true;
            }

            self.sync_process_noise(dt_s);

            let imu_input = [
                imu.accel_mps2[0] as f64,
                imu.accel_mps2[1] as f64,
                imu.accel_mps2[2] as f64,
                imu.gyro_rps[0] as f64,
                imu.gyro_rps[1] as f64,
                imu.gyro_rps[2] as f64,
            ];
            if !self.ekf_es.predict(&imu_input, dt_s) {
                return None;
            }

            if let Some(uwb_position) = sensor_data.uwb_data {
                let _ = self.update_position(uwb_position, self.config.uwb_position_std_m);
            } else if let Some(gps_position) = sensor_data.gps_data {
                let _ = self.update_position(gps_position, self.config.gps_position_std_m);
            }

            if let Some(gps_velocity) = sensor_data.gps_velocity_mps {
                let _ = self.update_velocity(gps_velocity);
            }

            let _ = self.maybe_update_tilt(&imu);

            Some(self.into_vehicle_state(sensor_data))
        }
    }

    fn norm3(v: [f64; 3]) -> f64 {
        (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
    }

    fn normalize3(v: [f64; 3]) -> [f64; 3] {
        let norm = norm3(v);
        if !norm.is_finite() || norm <= f64::EPSILON {
            [0.0, 0.0, 0.0]
        } else {
            [v[0] / norm, v[1] / norm, v[2] / norm]
        }
    }

    fn skew(v: [f64; 3]) -> [[f64; 3]; 3] {
        [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]]
    }

    fn quaternion_from_euler(roll: f64, pitch: f64, yaw: f64) -> [f64; 4] {
        let (sr, cr) = (0.5 * roll).sin_cos();
        let (sp, cp) = (0.5 * pitch).sin_cos();
        let (sy, cy) = (0.5 * yaw).sin_cos();

        [
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        ]
    }

    fn rotate_world_to_body(quat: [f64; 4], vector: [f64; 3]) -> [f64; 3] {
        let conjugate = [quat[0], -quat[1], -quat[2], -quat[3]];
        let vector_quat = [0.0, vector[0], vector[1], vector[2]];
        let rotated = quaternion_multiply(quaternion_multiply(conjugate, vector_quat), quat);
        [rotated[1], rotated[2], rotated[3]]
    }

    fn quaternion_multiply(lhs: [f64; 4], rhs: [f64; 4]) -> [f64; 4] {
        [
            lhs[0] * rhs[0] - lhs[1] * rhs[1] - lhs[2] * rhs[2] - lhs[3] * rhs[3],
            lhs[0] * rhs[1] + lhs[1] * rhs[0] + lhs[2] * rhs[3] - lhs[3] * rhs[2],
            lhs[0] * rhs[2] - lhs[1] * rhs[3] + lhs[2] * rhs[0] + lhs[3] * rhs[1],
            lhs[0] * rhs[3] + lhs[1] * rhs[2] - lhs[2] * rhs[1] + lhs[3] * rhs[0],
        ]
    }
}

#[cfg(not(feature = "external-navigation"))]
mod implementation {
    use crate::state::{SensorData, VehicleState};
    use crate::traits::Navigator;

    #[derive(Debug, Clone, Copy, Default)]
    pub struct MonopropNavigatorConfig;

    #[derive(Default)]
    pub struct MonopropNavigator {
        vehicle_state: VehicleState,
    }

    impl MonopropNavigator {
        pub fn new(_config: MonopropNavigatorConfig) -> Self {
            Self::default()
        }
    }

    impl Navigator for MonopropNavigator {
        fn update(
            &mut self,
            sensor_data: &SensorData,
            _dt_s: f32,
            _in_prelaunch: bool,
        ) -> Option<VehicleState> {
            if let Some(position) = sensor_data.uwb_data.or(sensor_data.gps_data) {
                self.vehicle_state.position_m = position;
            }

            if let Some(velocity) = sensor_data.gps_velocity_mps {
                self.vehicle_state.velocity_mps = velocity;
            }

            if let Some(imu) = sensor_data.imu_data {
                self.vehicle_state.angular_velocity_rps = imu.gyro_rps;
            }

            Some(self.vehicle_state)
        }
    }
}

pub use implementation::{MonopropNavigator, MonopropNavigatorConfig};
