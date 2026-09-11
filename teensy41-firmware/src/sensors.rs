use monoprop_common::{ImuData, SensorData};

pub trait SensorSuite {
    fn read(&mut self, now_s: f32) -> SensorData;
}

#[derive(Default)]
pub struct NullSensors {
    ticks: u32,
}

impl SensorSuite for NullSensors {
    fn read(&mut self, now_s: f32) -> SensorData {
        self.ticks = self.ticks.wrapping_add(1);
        let gps_due = self.ticks.is_multiple_of(20);

        SensorData {
            timestamp_s: now_s,
            imu_data: Some(ImuData {
                accel_mps2: [0.0, 0.0, 9.80665],
                gyro_rps: [0.0, 0.0, 0.0],
                mag_ut: [15.0, 0.0, 40.0],
            }),
            gps_data: gps_due.then_some([0.0, 0.0, 0.0]),
            gps_velocity_mps: gps_due.then_some([0.0, 0.0, 0.0]),
            uwb_data: None,
            chamber_pressure_pa: None,
            tank_pressure_pa: None,
        }
    }
}
