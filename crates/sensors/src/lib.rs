//! What a lidar, a GNSS receiver and a UWB receiver give the flight software, whatever the model.
//! IMUs have the same in `crates/imu`.
//!
//! # Conventions
//!
//! - SI units, and degrees for latitude and longitude.
//! - Times are on the caller's clock [s], the one it passes to `read` as `now_s`.
//! - `read` does not wait. It gives each measurement out once, and `Ok(None)` when there is no new
//!   one or the sensor itself calls it invalid. Navigation decides what else to refuse.
//! - A driver knows nothing about the vehicle: where a sensor sits and where the pad is belong to
//!   the vehicle's navigation.
//!
//! # Who uses it
//!
//! | | Drivers | Goes to navigation as |
//! |---|---|---|
//! | Monarch | VN-300's receiver (`imu::vn300`) | [`GnssFix`], [`LidarSample`], [`UwbFix`] |
//! | Monoprop | VL53L1 lidar, M10 GNSS (`teensy41-firmware/src/sensors`) | its own types (`flight-core/src/nav_inputs.rs`) |
//!
//! Monoprop's estimator keeps its own input types, for the IMU too. It runs on whole microseconds,
//! takes IMU readings in each sensor's own axes because it aligns and compares two IMUs itself, and
//! its GNSS checks depend on the M10's accuracy fields. Changing that would change tested flight code
//! and gain nothing.
//!
//! No UWB receiver has been chosen for any vehicle, and no lidar for Monarch, so those have no driver.
#![no_std]

/// One distance along a lidar's beam.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize))]
pub struct LidarSample {
    /// When it was measured [s].
    pub measured_s: f64,
    /// Along the beam, not height [m].
    pub range_m: f64,
    /// The sensor's own uncertainty, if it gives one [m].
    pub sigma_m: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LidarInfo {
    pub model: &'static str,
    pub min_range_m: f64,
    pub max_range_m: f64,
}

/// A lidar: a hardware driver or a simulator.
pub trait Lidar {
    type Error;

    fn info(&self) -> LidarInfo;

    fn read(&mut self, now_s: f64) -> Result<Option<LidarSample>, Self::Error>;
}

/// One position fix of a GNSS receiver, at its antenna.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize))]
pub struct GnssFix {
    /// When it arrived [s].
    pub received_s: f64,
    /// How old the fix already was when it was sent [s]. None if the receiver does not tell.
    pub age_s: Option<f64>,
    /// GPS time of week of the measurement [ns].
    pub tow_ns: u64,
    /// 3D position fix, not 2D, time only or none.
    pub is_3d: bool,
    /// Used in the solution.
    pub num_sats: Option<u8>,
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    /// Above the WGS-84 ellipsoid, not sea level [m].
    pub height_m: f64,
    /// North, east, down [m/s].
    pub velocity_ned: Option<[f64; 3]>,
    /// The receiver's own uncertainty: north, east, down [m].
    pub sigma_ned_m: Option<[f64; 3]>,
    /// The same for its velocity [m/s].
    pub velocity_sigma_mps: Option<f64>,
}

/// A GNSS receiver. One that shares its port with an IMU gives out the fixes the IMU's `read` found.
pub trait Gnss {
    type Error;

    fn read(&mut self, now_s: f64) -> Result<Option<GnssFix>, Self::Error>;
}

/// One position from ultra-wideband ranging to anchors around the pad.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize))]
pub struct UwbFix {
    /// When it was measured [s].
    pub measured_s: f64,
    /// East, north, up from the pad, as the anchors were surveyed [m].
    pub position_m: [f64; 3],
    /// Per axis, if the receiver gives it [m].
    pub sigma_m: Option<[f64; 3]>,
}

pub trait Uwb {
    type Error;

    fn read(&mut self, now_s: f64) -> Result<Option<UwbFix>, Self::Error>;
}
