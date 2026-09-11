use monoprop_common::{GpsSample, ImuSample};

pub trait ImuSensor {
    fn read(&mut self, now_us: u64) -> ImuSample;
}

pub trait GpsReceiver {
    fn read(&mut self, now_us: u64) -> Option<GpsSample>;
}

#[derive(Default)]
pub struct NullImu;

impl ImuSensor for NullImu {
    fn read(&mut self, now_us: u64) -> ImuSample {
        ImuSample {
            timestamp_us: now_us,
            accel_mps2: [0.0, 0.0, 9.80665],
            gyro_rps: [0.0, 0.0, 0.0],
        }
    }
}

pub struct NullGps {
    publish_divider: u32,
    ticks: u32,
    latitude_deg: f64,
    longitude_deg: f64,
    altitude_m: f32,
}

impl Default for NullGps {
    fn default() -> Self {
        Self {
            publish_divider: 20,
            ticks: 0,
            latitude_deg: 33.7490,
            longitude_deg: -84.3880,
            altitude_m: 300.0,
        }
    }
}

impl GpsReceiver for NullGps {
    fn read(&mut self, now_us: u64) -> Option<GpsSample> {
        self.ticks = self.ticks.wrapping_add(1);
        if !self.ticks.is_multiple_of(self.publish_divider) {
            return None;
        }

        Some(GpsSample {
            timestamp_us: now_us,
            latitude_deg: self.latitude_deg,
            longitude_deg: self.longitude_deg,
            altitude_m: self.altitude_m,
            ground_speed_ned_mps: [0.0; 3],
            fix_valid: true,
        })
    }
}
