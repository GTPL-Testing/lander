//! From GNSS fixes (latitude, longitude, height) to positions relative to the pad.
//!
//! GPS is metres off in an absolute sense, but the error changes slowly. The vehicle stands on the
//! pad before launch, so `PadGps` averages the fixes there and calls the average the pad. What is
//! left in flight is the receiver's noise and how far its error drifts between arming and landing,
//! which can still be a metre in height. Nothing on the vehicle checks that.
//!
//! Positions are of the antenna, in the navigation frame (east, north, up, origin on the pad); the
//! navigator takes the antenna's offset from the CoM off.

use crate::state::PAD_COM_HEIGHT_M;
use sensors::GnssFix;
use nalgebra::{UnitQuaternion, Vector3};

/// Fixes averaged before the first position is given out (about 5 s at 5 Hz).
const MIN_FIXES: u32 = 25;
/// From then on the average follows the last this many fixes (about 30 s).
const AVERAGE_FIXES: u32 = 150;
/// A fix is dropped if the receiver itself gives a larger uncertainty on any axis [m].
const MAX_SIGMA_M: f64 = 5.0;
/// A fix that moved further than this from the average on the pad is not of the same place [m].
const MAX_JUMP_M: f64 = 10.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PadFix {
    /// Antenna position when the fix was read, navigation frame [m].
    pub position: [f64; 3],
    /// When it was measured, on the clock of `GnssFix::received_s` [s].
    pub measured_s: f64,
}

/// What the vehicle is doing, as far as the average is concerned.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PadPhase {
    /// Being moved or not aligned: there is nothing to average yet.
    NotReady,
    /// Standing on the pad with this attitude.
    Standing(UnitQuaternion<f64>),
    /// Armed or flying: the pad stays where it is.
    Frozen,
}

#[derive(Debug, Clone, Default)]
pub struct PadGps {
    /// Average antenna position on the pad (earth-centred), and how many fixes are in it.
    average: Vector3<f64>,
    count: u32,
    /// Where the antenna is with the vehicle standing on the pad, navigation frame [m].
    antenna_on_pad: Vector3<f64>,
    antenna_offset_body: Vector3<f64>,
}

impl PadGps {
    /// `antenna_offset_body`: antenna relative to the CoM, body axes [m] (`NavigatorConfig::gps_antenna_offset_m`).
    pub fn new(antenna_offset_body: [f64; 3]) -> Self {
        Self { antenna_offset_body: antenna_offset_body.into(), ..Self::default() }
    }

    /// None for an unusable fix, and until enough fixes have been averaged on the pad.
    pub fn update(&mut self, fix: &GnssFix, phase: PadPhase) -> Option<PadFix> {
        if phase == PadPhase::NotReady {
            self.count = 0;
        }
        let lla = [fix.latitude_deg, fix.longitude_deg, fix.height_m];
        let precise = fix.sigma_ned_m.map_or(true, |s| s.iter().all(|v| *v <= MAX_SIGMA_M));
        if !fix.is_3d || !precise || !lla.iter().all(|v| v.is_finite()) || fix.latitude_deg.abs() > 90.0 {
            return None;
        }
        let ecef = lla_to_ecef(lla);
        if let PadPhase::Standing(attitude) = phase {
            if self.count > 0 && (ecef - self.average).norm() > MAX_JUMP_M {
                self.count = 0;
            }
            self.count = (self.count + 1).min(AVERAGE_FIXES);
            self.average += (ecef - self.average) / self.count as f64;
            self.antenna_on_pad = Vector3::new(0.0, 0.0, PAD_COM_HEIGHT_M) + attitude * self.antenna_offset_body;
        }
        if self.count < MIN_FIXES {
            return None;
        }

        // The vehicle has moved on since the measurement.
        let age = fix.age_s.unwrap_or(0.0);
        let moved = match fix.velocity_ned {
            Some([north, east, down]) if [north, east, down].iter().all(|v| v.is_finite()) => Vector3::new(east, north, -down) * age,
            _ => Vector3::zeros(),
        };
        let position = ecef_to_enu(ecef - self.average, fix.latitude_deg, fix.longitude_deg) + self.antenna_on_pad + moved;
        Some(PadFix { position: position.into(), measured_s: fix.received_s - age })
    }
}

/// WGS-84 latitude [deg], longitude [deg], ellipsoid height [m] to earth-centred axes [m].
fn lla_to_ecef([latitude, longitude, height]: [f64; 3]) -> Vector3<f64> {
    const A: f64 = 6_378_137.0;
    const F: f64 = 1.0 / 298.257_223_563;
    const E2: f64 = F * (2.0 - F);
    let ((sin_lat, cos_lat), (sin_lon, cos_lon)) = (latitude.to_radians().sin_cos(), longitude.to_radians().sin_cos());
    let n = A / (1.0 - E2 * sin_lat * sin_lat).sqrt();
    Vector3::new((n + height) * cos_lat * cos_lon, (n + height) * cos_lat * sin_lon, (n * (1.0 - E2) + height) * sin_lat)
}

fn ecef_to_enu(d: Vector3<f64>, latitude: f64, longitude: f64) -> Vector3<f64> {
    let ((sin_lat, cos_lat), (sin_lon, cos_lon)) = (latitude.to_radians().sin_cos(), longitude.to_radians().sin_cos());
    Vector3::new(
        -sin_lon * d.x + cos_lon * d.y,
        -sin_lat * cos_lon * d.x - sin_lat * sin_lon * d.y + cos_lat * d.z,
        cos_lat * cos_lon * d.x + cos_lat * sin_lon * d.y + sin_lat * d.z,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use imu::vn300::{emulator, protocol::Packet, Vn300};
    use imu::{Imu, Mounting};

    const PAD: [f64; 3] = [33.7756, -84.3963, 290.0];

    fn fix(k: u32, lla: [f64; 3]) -> GnssFix {
        GnssFix {
            received_s: k as f64 * 0.2,
            age_s: Some(0.1),
            tow_ns: k as u64 * 200_000_000,
            is_3d: true,
            num_sats: Some(15),
            latitude_deg: lla[0],
            longitude_deg: lla[1],
            height_m: lla[2],
            velocity_ned: None,
            sigma_ned_m: Some([1.0, 1.0, 2.0]),
            velocity_sigma_mps: None,
        }
    }

    /// `PAD` displaced east, north and up, with the local radii of the ellipsoid.
    fn displaced(east: f64, north: f64, up: f64) -> [f64; 3] {
        let s = PAD[0].to_radians().sin();
        let w = 1.0 - 0.006_694_379_990_14 * s * s;
        let (n, m) = (6_378_137.0 / w.sqrt(), 6_378_137.0 * (1.0 - 0.006_694_379_990_14) / w.powf(1.5));
        [
            PAD[0] + (north / (m + PAD[2])).to_degrees(),
            PAD[1] + (east / ((n + PAD[2]) * PAD[0].to_radians().cos())).to_degrees(),
            PAD[2] + up,
        ]
    }

    #[test]
    fn known_point_on_the_equator_and_at_the_pole() {
        assert!((lla_to_ecef([0.0, 90.0, 10.0]) - Vector3::new(0.0, 6_378_147.0, 0.0)).norm() < 1e-6);
        assert!((lla_to_ecef([90.0, 0.0, 0.0]) - Vector3::new(0.0, 0.0, 6_356_752.314)).norm() < 1e-3);
    }

    #[test]
    fn positions_are_east_north_up_from_the_averaged_pad() {
        let offset = [0.1, 0.0, 0.8];
        let attitude = UnitQuaternion::from_euler_angles(0.0, 0.0, std::f64::consts::FRAC_PI_2);
        let mut gps = PadGps::new(offset);
        for k in 0..MIN_FIXES - 1 {
            assert_eq!(gps.update(&fix(k, PAD), PadPhase::Standing(attitude)), None);
        }
        let on_pad = gps.update(&fix(MIN_FIXES, PAD), PadPhase::Standing(attitude)).unwrap();
        assert!((Vector3::from(on_pad.position) - Vector3::new(0.0, 0.1, PAD_COM_HEIGHT_M + 0.8)).norm() < 1e-6);
        assert!((on_pad.measured_s - (MIN_FIXES as f64 * 0.2 - 0.1)).abs() < 1e-9);

        // Flying: 3 m east, 4 m north, 50 m up, climbing at 10 m/s, 0.1 s ago.
        let mut flying = fix(100, displaced(3.0, 4.0, 50.0));
        flying.velocity_ned = Some([0.0, 0.0, -10.0]);
        let p = Vector3::from(gps.update(&flying, PadPhase::Frozen).unwrap().position);
        assert!((p - Vector3::new(3.0, 4.1, 50.0 + 1.0 + PAD_COM_HEIGHT_M + 0.8)).norm() < 0.01, "{p:?}");
        // The pad did not follow the vehicle.
        let back = Vector3::from(gps.update(&fix(101, PAD), PadPhase::Frozen).unwrap().position);
        assert!((back - Vector3::from(on_pad.position)).norm() < 1e-6);
    }

    #[test]
    fn unusable_fixes_and_a_moved_vehicle_give_nothing() {
        let standing = PadPhase::Standing(UnitQuaternion::identity());
        let mut gps = PadGps::default();
        // Armed without an average: nothing to be relative to.
        assert_eq!(gps.update(&fix(0, PAD), PadPhase::Frozen), None);
        for k in 0..40 {
            gps.update(&fix(k, PAD), standing);
        }
        assert!(gps.update(&fix(41, PAD), standing).is_some());
        assert_eq!(gps.update(&GnssFix { is_3d: false, ..fix(42, PAD) }, standing), None);
        assert_eq!(gps.update(&GnssFix { sigma_ned_m: Some([1.0, 1.0, 9.0]), ..fix(43, PAD) }, standing), None);
        assert_eq!(gps.update(&GnssFix { sigma_ned_m: Some([f64::NAN; 3]), ..fix(43, PAD) }, standing), None);
        assert_eq!(gps.update(&GnssFix { height_m: f64::NAN, ..fix(44, PAD) }, standing), None);
        // Carried 50 m away: start over.
        assert_eq!(gps.update(&fix(45, displaced(50.0, 0.0, 0.0)), standing), None);
        assert_eq!(gps.update(&fix(46, PAD), PadPhase::NotReady), None);
    }

    /// Bytes as the VN-300 would send them, through its driver, to a position.
    #[test]
    fn from_the_serial_port_to_a_position() {
        let mut vn300 = Vn300::new(emulator::LoopbackPort::<1024>::new(), Mounting::Z_DOWN_TO_Z_UP);
        let mut gps = PadGps::default();
        let mut send = |k: u64, lla: [f64; 3], phase| {
            let tow = k * 200_000_000;
            vn300.source_mut().push(emulator::encode(&Packet {
                time_gps_ns: Some(tow + 50_000_000),
                gnss_tow_ns: Some(tow),
                gnss_fix: Some(3),
                gnss_lla: Some(lla),
                gnss_vel_ned: Some([0.0; 3]),
                gnss_pos_sigma_ned: Some([1.0; 3]),
                ..Packet::default()
            }).as_bytes());
            assert_eq!(vn300.read(k as f64 * 0.2), Ok(None), "no IMU data in a GNSS packet");
            gps.update(&vn300.take_gnss().expect("a new fix"), phase)
        };
        for k in 1..=30 {
            send(k, PAD, PadPhase::Standing(UnitQuaternion::identity()));
        }
        let p = send(31, displaced(-2.0, 1.0, 20.0), PadPhase::Frozen).unwrap();
        assert!((Vector3::from(p.position) - Vector3::new(-2.0, 1.0, 20.0 + PAD_COM_HEIGHT_M)).norm() < 0.01, "{p:?}");
    }
}
