//! Holybro M10 UART protocol. No allocation, receiver reconfiguration, or EKF coupling.
//!
//! UBX-NAV-PVT layout: u-blox M10 SPG 5.10 interface description, section 3.15.11.
//! https://content.u-blox.com/sites/default/files/u-blox-M10-SPG-5.10_InterfaceDescription_UBX-21035062.pdf
//! Coordinates are geodetic WGS84, NOT the flight loop's launch-relative meters.

/// Holybro's module default (also used by the Micro M10), not a bare-chip default.
pub const HOLYBRO_M10_BAUD: u32 = 115_200;
/// Read the current navigation solution without changing persistent configuration.
pub const POLL_NAV_PVT: [u8; 8] = [0xB5, 0x62, 0x01, 0x07, 0, 0, 0x08, 0x19];
const NAV_PVT_LEN: usize = 92;
const MAX_UBX_PAYLOAD: usize = 1024;
const NMEA_CAPACITY: usize = 128;
const INTERBYTE_TIMEOUT_MS: u32 = 250;

/// Raw receiver units are preserved; check validity before using position or velocity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NavPvt {
    pub time_of_week_ms: u32,
    pub year: u16,
    pub month: u8,
    pub day: u8,
    pub hour: u8,
    pub minute: u8,
    pub second: u8,
    pub utc_valid: bool,
    /// 0=no fix, 1=dead reckoning, 2=2D, 3=3D, 4=GNSS+DR, 5=time only.
    pub fix_type: u8,
    pub fix_ok: bool,
    pub invalid_llh: bool,
    /// Satellites USED in the solution, not all satellites visible.
    pub satellites: u8,
    pub longitude_deg_e7: i32,
    pub latitude_deg_e7: i32,
    pub height_ellipsoid_mm: i32,
    pub height_msl_mm: i32,
    pub horizontal_accuracy_mm: u32,
    pub vertical_accuracy_mm: u32,
    /// North, east, DOWN, in mm/s. Not the vehicle's ENU frame.
    pub velocity_ned_mm_s: [i32; 3],
    pub ground_speed_mm_s: i32,
    pub speed_accuracy_mm_s: u32,
    pub position_dop_centi: u16,
}

impl NavPvt {
    /// Only a valid GNSS 3D fix may feed position and velocity into navigation.
    pub fn navigation_fix(&self, received_us: u64) -> Option<monoprop_flight_core::gps::GpsFix> {
        if !self.solution_3d_valid() || self.fix_type != 3 {
            return None;
        }
        let fix = monoprop_flight_core::gps::GpsFix {
            received_us,
            time_of_week_ms: self.time_of_week_ms,
            latitude_deg: self.latitude_deg_e7 as f64 * 1e-7,
            longitude_deg: self.longitude_deg_e7 as f64 * 1e-7,
            ellipsoid_height_m: self.height_ellipsoid_mm as f64 * 0.001,
            velocity_ned_mps: self.velocity_ned_mm_s.map(|v| v as f64 * 0.001),
            horizontal_accuracy_m: self.horizontal_accuracy_mm as f64 * 0.001,
            vertical_accuracy_m: self.vertical_accuracy_mm as f64 * 0.001,
            speed_accuracy_mps: self.speed_accuracy_mm_s as f64 * 0.001,
        };
        fix.valid().then_some(fix)
    }

    /// The solution as every vehicle's navigation could take it, valid or not.
    pub fn gnss_fix(&self, received_s: f64) -> sensors::GnssFix {
        let horizontal = self.horizontal_accuracy_mm as f64 * 0.001;
        sensors::GnssFix {
            received_s,
            age_s: None,
            tow_ns: u64::from(self.time_of_week_ms) * 1_000_000,
            is_3d: self.solution_3d_valid() && self.fix_type == 3,
            num_sats: Some(self.satellites),
            latitude_deg: self.latitude_deg_e7 as f64 * 1e-7,
            longitude_deg: self.longitude_deg_e7 as f64 * 1e-7,
            height_m: self.height_ellipsoid_mm as f64 * 0.001,
            velocity_ned: Some(self.velocity_ned_mm_s.map(|v| v as f64 * 0.001)),
            // The receiver gives one figure for the plane: 1 sigma of the distance, not per axis.
            sigma_ned_m: Some([
                horizontal,
                horizontal,
                self.vertical_accuracy_mm as f64 * 0.001,
            ]),
            velocity_sigma_mps: Some(self.speed_accuracy_mm_s as f64 * 0.001),
        }
    }

    pub fn horizontal_position_valid(&self) -> bool {
        self.fix_ok
            && matches!(self.fix_type, 2..=4)
            && !self.invalid_llh
            && (-900_000_000..=900_000_000).contains(&self.latitude_deg_e7)
            && (-1_800_000_000..=1_800_000_000).contains(&self.longitude_deg_e7)
    }

    /// A 2D fix does not supply a measured altitude or full 3D velocity.
    pub fn solution_3d_valid(&self) -> bool {
        self.horizontal_position_valid() && matches!(self.fix_type, 3 | 4)
    }

    fn decode(p: &[u8; NAV_PVT_LEN]) -> Self {
        let u16_at = |i| u16::from_le_bytes([p[i], p[i + 1]]);
        let u32_at = |i| u32::from_le_bytes([p[i], p[i + 1], p[i + 2], p[i + 3]]);
        let i32_at = |i| u32_at(i) as i32;
        Self {
            time_of_week_ms: u32_at(0),
            year: u16_at(4),
            month: p[6],
            day: p[7],
            hour: p[8],
            minute: p[9],
            second: p[10],
            utc_valid: p[11] & 0x07 == 0x07,
            fix_type: p[20],
            fix_ok: p[21] & 1 != 0,
            invalid_llh: p[78] & 1 != 0,
            satellites: p[23],
            longitude_deg_e7: i32_at(24),
            latitude_deg_e7: i32_at(28),
            height_ellipsoid_mm: i32_at(32),
            height_msl_mm: i32_at(36),
            horizontal_accuracy_mm: u32_at(40),
            vertical_accuracy_mm: u32_at(44),
            velocity_ned_mm_s: [i32_at(48), i32_at(52), i32_at(56)],
            ground_speed_mm_s: i32_at(60),
            speed_accuracy_mm_s: u32_at(68),
            position_dop_centi: u16_at(76),
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct NmeaSentence {
    bytes: [u8; NMEA_CAPACITY],
    len: usize,
}

impl NmeaSentence {
    /// Includes $ and checksum; excludes CR/LF. Emitted only after checksum validation.
    pub fn as_str(&self) -> &str {
        core::str::from_utf8(&self.bytes[..self.len]).unwrap_or("")
    }

    pub fn is_gga(&self) -> bool {
        self.len >= 7 && &self.bytes[3..7] == b"GGA,"
    }
}

#[derive(Clone, Copy, Debug)]
pub enum GpsMessage {
    NavPvt(NavPvt),
    Nmea(NmeaSentence),
}

#[derive(Clone, Copy, Debug, Default)]
pub struct GpsParserStats {
    pub received_bytes: u32,
    pub ubx_packets: u32,
    pub nav_pvt_packets: u32,
    pub nmea_sentences: u32,
    pub checksum_errors: u32,
    pub framing_errors: u32,
    pub oversized_packets: u32,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum State {
    Search,
    Sync2,
    Header(usize),
    Payload(usize),
    CheckA,
    CheckB,
    Nmea,
}

/// Feed each UART byte with a local wrapping millisecond timestamp. UBX and NMEA
/// may be interleaved, but binary payload bytes are never treated as NMEA text.
pub struct M10Parser {
    state: State,
    header: [u8; 4],
    payload: [u8; NAV_PVT_LEN],
    payload_len: usize,
    checksum: [u8; 2],
    checksum_a_ok: bool,
    nmea: NmeaSentence,
    last_byte_ms: u32,
    stats: GpsParserStats,
}

impl Default for M10Parser {
    fn default() -> Self {
        Self::new()
    }
}

impl M10Parser {
    pub const fn new() -> Self {
        Self {
            state: State::Search,
            header: [0; 4],
            payload: [0; NAV_PVT_LEN],
            payload_len: 0,
            checksum: [0; 2],
            checksum_a_ok: false,
            nmea: NmeaSentence {
                bytes: [0; NMEA_CAPACITY],
                len: 0,
            },
            last_byte_ms: 0,
            stats: GpsParserStats {
                received_bytes: 0,
                ubx_packets: 0,
                nav_pvt_packets: 0,
                nmea_sentences: 0,
                checksum_errors: 0,
                framing_errors: 0,
                oversized_packets: 0,
            },
        }
    }

    pub fn stats(&self) -> GpsParserStats {
        self.stats
    }

    /// Abandon an incomplete frame after a UART error or baud-rate change.
    pub fn reset_stream(&mut self) {
        self.state = State::Search;
    }

    fn search(&mut self, byte: u8) {
        self.state = match byte {
            0xB5 => State::Sync2,
            b'$' => {
                self.nmea.bytes[0] = b'$';
                self.nmea.len = 1;
                State::Nmea
            }
            _ => State::Search,
        };
    }

    fn checksum_byte(&mut self, byte: u8) {
        self.checksum[0] = self.checksum[0].wrapping_add(byte);
        self.checksum[1] = self.checksum[1].wrapping_add(self.checksum[0]);
    }

    pub fn feed(&mut self, byte: u8, now_ms: u32) -> Option<GpsMessage> {
        self.stats.received_bytes = self.stats.received_bytes.wrapping_add(1);
        if self.state != State::Search
            && now_ms.wrapping_sub(self.last_byte_ms) >= INTERBYTE_TIMEOUT_MS
        {
            self.stats.framing_errors = self.stats.framing_errors.wrapping_add(1);
            self.reset_stream();
        }
        self.last_byte_ms = now_ms;
        match self.state {
            State::Search => self.search(byte),
            State::Sync2 => {
                if byte == 0x62 {
                    self.checksum = [0; 2];
                    self.state = State::Header(0);
                } else {
                    self.search(byte);
                }
            }
            State::Header(index) => {
                self.header[index] = byte;
                self.checksum_byte(byte);
                if index == 3 {
                    self.payload_len =
                        u16::from_le_bytes([self.header[2], self.header[3]]) as usize;
                    self.state = if self.payload_len > MAX_UBX_PAYLOAD {
                        self.stats.oversized_packets = self.stats.oversized_packets.wrapping_add(1);
                        State::Search
                    } else if self.payload_len == 0 {
                        State::CheckA
                    } else {
                        State::Payload(0)
                    };
                } else {
                    self.state = State::Header(index + 1);
                }
            }
            State::Payload(index) => {
                if index < NAV_PVT_LEN {
                    self.payload[index] = byte;
                }
                self.checksum_byte(byte);
                self.state = if index + 1 == self.payload_len {
                    State::CheckA
                } else {
                    State::Payload(index + 1)
                };
            }
            State::CheckA => {
                self.checksum_a_ok = byte == self.checksum[0];
                self.state = State::CheckB;
            }
            State::CheckB => {
                self.reset_stream();
                if !self.checksum_a_ok || byte != self.checksum[1] {
                    self.stats.checksum_errors = self.stats.checksum_errors.wrapping_add(1);
                    self.search(byte);
                } else {
                    self.stats.ubx_packets = self.stats.ubx_packets.wrapping_add(1);
                    if self.header[..2] == [0x01, 0x07] {
                        if self.payload_len == NAV_PVT_LEN {
                            self.stats.nav_pvt_packets = self.stats.nav_pvt_packets.wrapping_add(1);
                            return Some(GpsMessage::NavPvt(NavPvt::decode(&self.payload)));
                        }
                        self.stats.framing_errors = self.stats.framing_errors.wrapping_add(1);
                    }
                }
            }
            State::Nmea => {
                if byte == b'$' || byte == 0xB5 {
                    self.stats.framing_errors = self.stats.framing_errors.wrapping_add(1);
                    self.search(byte);
                } else if byte == b'\n' {
                    self.reset_stream();
                    if self.nmea.len > 0 && self.nmea.bytes[self.nmea.len - 1] == b'\r' {
                        self.nmea.len -= 1;
                    }
                    let bytes = &self.nmea.bytes[..self.nmea.len];
                    if bytes.len() >= 9 && bytes[bytes.len() - 3] == b'*' {
                        let end = bytes.len() - 3;
                        let expected = hex_digit(bytes[end + 1])
                            .zip(hex_digit(bytes[end + 2]))
                            .map(|(hi, lo)| hi * 16 + lo);
                        let actual = bytes[1..end].iter().fold(0, |sum, b| sum ^ b);
                        if expected == Some(actual) {
                            self.stats.nmea_sentences = self.stats.nmea_sentences.wrapping_add(1);
                            return Some(GpsMessage::Nmea(self.nmea));
                        }
                        self.stats.checksum_errors = self.stats.checksum_errors.wrapping_add(1);
                    } else {
                        self.stats.framing_errors = self.stats.framing_errors.wrapping_add(1);
                    }
                } else if self.nmea.len == NMEA_CAPACITY {
                    self.stats.oversized_packets = self.stats.oversized_packets.wrapping_add(1);
                    self.reset_stream();
                } else if byte == b'\r' || (0x20..=0x7E).contains(&byte) {
                    self.nmea.bytes[self.nmea.len] = byte;
                    self.nmea.len += 1;
                } else {
                    self.stats.framing_errors = self.stats.framing_errors.wrapping_add(1);
                    self.reset_stream();
                }
            }
        }
        None
    }
}

fn hex_digit(byte: u8) -> Option<u8> {
    match byte {
        b'0'..=b'9' => Some(byte - b'0'),
        b'A'..=b'F' => Some(byte - b'A' + 10),
        b'a'..=b'f' => Some(byte - b'a' + 10),
        _ => None,
    }
}

#[cfg(test)]
#[path = "m10_tests.rs"]
mod tests;
