// SPDX-License-Identifier: MPL-2.0
// Adapted from monoprop-flight-software 7a956b6, Monoprop/Drone/src/sensors.rs.
//! Sensor samples on the firmware's monotonic microsecond clock. IMU readings are
//! in sensor axes (ImuPair applies mounting rotations). Magnetic fields use body
//! axes; GPS positions and uncertainties use navigation axes.

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuSample {
    pub t_us: u64,
    pub accel: [f64; 3], // specific force, m/s^2 (about +9.81 on z at rest)
    pub gyro: [f64; 3],  // rad/s
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MagSample {
    pub t_us: u64,
    pub field: [f64; 3], // any consistent unit: only the direction is used
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LidarSample {
    pub t_us: u64,
    pub range: f64, // m, along the beam
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GpsSample {
    pub t_us: u64,
    pub position: [f64; 3], // m, navigation frame from home (launch-relative unless mag enabled)
    pub sigma: [f64; 3],    // m, along the same navigation axes
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GpsVelocitySample {
    pub t_us: u64,
    pub velocity: [f64; 3], // m/s, navigation frame, measured at the antenna
    pub sigma: f64,         // m/s
}

/// The newest sample of each sensor, None if nothing new arrived.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SensorData {
    pub imu_a: Option<ImuSample>,
    pub imu_b: Option<ImuSample>,
    pub mag: Option<MagSample>,
    pub lidar: Option<LidarSample>,
    pub gps: Option<GpsSample>,
    pub gps_velocity: Option<GpsVelocitySample>,
}
