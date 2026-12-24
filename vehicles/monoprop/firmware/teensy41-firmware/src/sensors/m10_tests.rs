extern crate std;

use super::*;
use std::vec::Vec;

fn packet(class: u8, id: u8, payload: &[u8]) -> Vec<u8> {
    let len = payload.len() as u16;
    let mut bytes = std::vec![0xB5, 0x62, class, id, len as u8, (len >> 8) as u8];
    bytes.extend_from_slice(payload);
    let mut ck = [0_u8; 2];
    for byte in &bytes[2..] {
        ck[0] = ck[0].wrapping_add(*byte);
        ck[1] = ck[1].wrapping_add(ck[0]);
    }
    bytes.extend_from_slice(&ck);
    bytes
}

fn fixture() -> [u8; 92] {
    // Synthetic NAV-PVT fixture using the M10 SPG 5.10 field layout.
    let mut p = [0; 92];
    p[..4].copy_from_slice(&345_678_000_u32.to_le_bytes());
    p[4..6].copy_from_slice(&2026_u16.to_le_bytes());
    p[6..12].copy_from_slice(&[10, 24, 18, 32, 59, 7]);
    p[20] = 3;
    p[21] = 1;
    p[23] = 17;
    for (offset, value) in [
        (24, -843_960_000_i32),
        (28, -337_750_000),
        (32, 270_123),
        (36, 300_456),
        (40, 1234),
        (44, 2345),
        (48, -1200),
        (52, 2300),
        (56, -400),
        (60, 2594),
        (68, 150),
    ] {
        p[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
    }
    p[76..78].copy_from_slice(&127_u16.to_le_bytes());
    p
}

fn feed(parser: &mut M10Parser, bytes: &[u8], time: u32) -> Vec<GpsMessage> {
    bytes
        .iter()
        .filter_map(|byte| parser.feed(*byte, time))
        .collect()
}

fn decode(p: &[u8]) -> NavPvt {
    match feed(&mut M10Parser::new(), &packet(1, 7, p), 0)[0] {
        GpsMessage::NavPvt(sample) => sample,
        _ => panic!("expected NAV-PVT"),
    }
}

#[test]
fn poll_is_the_documented_zero_payload_ubx_request() {
    assert_eq!(POLL_NAV_PVT.as_slice(), packet(1, 7, &[]));
}

#[test]
fn flight_gps_mailbox_preserves_units_consumes_once_and_handles_counter_wrap() {
    use crate::sensors::gps::GpsStream;
    let mut stream = GpsStream::new();
    let mut payload = fixture();
    // A realistic 3D fix with useful accuracy; fixture h/v accuracy is < 5/10m.
    let bytes = packet(1, 7, &payload);
    let received_tick = u32::MAX - 200;
    for byte in &bytes {
        stream.feed(*byte, received_tick);
    }
    // Snapshotting cannot drain the mailbox or replay a previously drained fix.
    assert_eq!(stream.diagnostics().parser.nav_pvt_packets, 1);
    assert!(stream.diagnostics().last_pvt.is_none());
    let fix = stream.take_fix(2_000_000, 299).unwrap(); // elapsed 500 us, through wrap
    assert_eq!(fix.received_us, 1_999_500);
    assert!((fix.latitude_deg + 33.775).abs() < 1e-7);
    assert!((fix.longitude_deg + 84.396).abs() < 1e-7);
    assert!((fix.ellipsoid_height_m - 270.123).abs() < 1e-8);
    assert_eq!(fix.velocity_ned_mps, [-1.2, 2.3000000000000003, -0.4]);
    assert!(stream.take_fix(2_000_001, 300).is_none());
    assert_eq!(stream.diagnostics().eligible_fixes, 1);
    assert_eq!(stream.diagnostics().last_pvt.unwrap().1, 1_999_500);

    for byte in &bytes {
        stream.feed(*byte, 500);
    }
    assert!(stream.take_fix(10_000_000, 5_000_000).is_none());
    assert_eq!(stream.diagnostics().stale_fixes, 1);
    for byte in &bytes {
        stream.feed(*byte, 5_000_001);
    }
    stream.uart_error();
    assert!(stream.take_fix(10_000_001, 5_000_001).is_none());
    assert_eq!(stream.diagnostics().uart_errors, 1);

    payload[20] = 2; // 2D fixes do not supply a complete position/velocity observation.
    for byte in packet(1, 7, &payload) {
        stream.feed(byte, 6_000_000);
    }
    assert!(stream.take_fix(11_000_000, 6_000_001).is_none());
    let diagnostic = stream.diagnostics();
    assert_eq!(diagnostic.invalid_fixes, 1);
    assert_eq!(diagnostic.eligible_fixes, 1);
    assert_eq!(diagnostic.last_pvt.unwrap().0.fix_type, 2);
    assert_eq!(diagnostic.last_pvt.unwrap().1, 10_999_999);
    payload[20] = 3;
    payload[21] = 0; // fix-ok flag absent
    assert!(decode(&payload).navigation_fix(1).is_none());
    payload[21] = 1;
    payload[78] = 1; // invalid LLH flag
    assert!(decode(&payload).navigation_fix(1).is_none());
    payload[78] = 0;
    payload[40..44].copy_from_slice(&50_000_u32.to_le_bytes());
    assert!(decode(&payload).navigation_fix(1).is_none());
}

#[test]
fn fragmented_pvt_retains_signed_coordinates_units_and_validity() {
    let bytes = packet(1, 7, &fixture());
    let mut parser = M10Parser::new();
    assert!(feed(&mut parser, &bytes[..30], 10).is_empty());
    assert!(feed(&mut parser, &bytes[30..99], 20).is_empty());
    let Some(GpsMessage::NavPvt(sample)) = parser.feed(bytes[99], 21) else {
        panic!("checksum completion must emit exactly one sample");
    };
    assert_eq!(sample.time_of_week_ms, 345_678_000);
    assert_eq!((sample.year, sample.month, sample.day), (2026, 10, 24));
    assert_eq!((sample.hour, sample.minute, sample.second), (18, 32, 59));
    assert!(sample.utc_valid && sample.solution_3d_valid());
    assert_eq!(sample.satellites, 17);
    assert_eq!(sample.longitude_deg_e7, -843_960_000);
    assert_eq!(sample.latitude_deg_e7, -337_750_000);
    assert_eq!(
        (sample.height_ellipsoid_mm, sample.height_msl_mm),
        (270_123, 300_456)
    );
    assert_eq!(
        (sample.horizontal_accuracy_mm, sample.vertical_accuracy_mm),
        (1234, 2345)
    );
    assert_eq!(sample.velocity_ned_mm_s, [-1200, 2300, -400]);
    assert_eq!(sample.ground_speed_mm_s, 2594);
    assert_eq!(sample.speed_accuracy_mm_s, 150);
    assert_eq!(sample.position_dop_centi, 127);
    assert_eq!(parser.stats().nav_pvt_packets, 1);
}

#[test]
fn no_fix_time_only_invalid_llh_and_2d_are_not_3d_solutions() {
    for fix_type in 0..=6 {
        let mut p = fixture();
        p[20] = fix_type;
        let sample = decode(&p);
        assert_eq!(
            sample.horizontal_position_valid(),
            matches!(fix_type, 2..=4)
        );
        assert_eq!(sample.solution_3d_valid(), matches!(fix_type, 3 | 4));
    }
    for offset in [21, 78] {
        let mut p = fixture();
        p[offset] ^= 1;
        assert!(!decode(&p).horizontal_position_valid());
    }
    let mut p = fixture();
    p[28..32].copy_from_slice(&900_000_001_i32.to_le_bytes());
    assert!(!decode(&p).horizontal_position_valid());
    p = fixture();
    p[11] = 3; // Date/time known but not fully resolved.
    assert!(!decode(&p).utc_valid);
}

#[test]
fn bad_checksums_wrong_lengths_and_noise_never_emit_a_fix() {
    let valid = packet(1, 7, &fixture());
    for corrupt_at in [24, 98, 99] {
        let mut parser = M10Parser::new();
        let mut bad = valid.clone();
        bad[corrupt_at] ^= 1;
        assert!(feed(&mut parser, &bad, 0).is_empty());
        assert_eq!(parser.stats().checksum_errors, 1);
        assert_eq!(feed(&mut parser, &valid, 0).len(), 1);
    }
    let mut parser = M10Parser::new();
    assert!(feed(&mut parser, &[0xFF, 0xB5, 0xB5, 0x00], 0).is_empty());
    assert!(feed(&mut parser, &packet(1, 7, &[0; 91]), 0).is_empty());
    assert_eq!(parser.stats().framing_errors, 1);
    assert_eq!(feed(&mut parser, &valid, 0).len(), 1);
}

#[test]
fn mixed_nmea_ubx_and_unknown_binary_payloads_remain_separate() {
    // Published standard GGA example with its independently known checksum.
    let nmea = b"$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n";
    let mut parser = M10Parser::new();
    let messages = feed(&mut parser, nmea, 0);
    let GpsMessage::Nmea(sentence) = messages[0] else {
        panic!("expected NMEA");
    };
    assert_eq!(sentence.as_str().as_bytes(), &nmea[..nmea.len() - 2]);
    assert!(sentence.is_gga());
    assert!(feed(&mut parser, &packet(0x0A, 0x04, nmea), 1).is_empty());
    // Payload containing a complete, valid nested packet must not be decoded.
    assert!(
        feed(
            &mut parser,
            &packet(0x0A, 0x04, &packet(1, 7, &fixture())),
            2
        )
        .is_empty()
    );
    assert!(feed(&mut parser, &packet(0x05, 0x01, &[]), 3).is_empty());
    assert_eq!(feed(&mut parser, &packet(1, 7, &fixture()), 4).len(), 1);
    assert_eq!(parser.stats().nmea_sentences, 1);
    assert_eq!(parser.stats().ubx_packets, 4);
    let bad = b"$GPGGA,123519,,,,,0,00,,,,,,,*00\r\n";
    assert!(feed(&mut parser, bad, 5).is_empty());
    assert_eq!(parser.stats().checksum_errors, 1);
}

#[test]
fn truncation_timeout_wraparound_and_oversize_recover() {
    let valid = packet(1, 7, &fixture());
    let mut parser = M10Parser::new();
    assert!(feed(&mut parser, &valid[..20], u32::MAX - 20).is_empty());
    assert_eq!(feed(&mut parser, &valid[20..], 10).len(), 1);
    assert!(feed(&mut parser, &valid[..20], 11).is_empty());
    assert_eq!(feed(&mut parser, &valid, 300).len(), 1);
    assert_eq!(parser.stats().framing_errors, 1);
    assert!(feed(&mut parser, &[0xB5, 0x62, 1, 7, 0xFF, 0xFF], 301).is_empty());
    assert_eq!(feed(&mut parser, &valid, 302).len(), 1);
    parser.feed(b'$', 303);
    for _ in 0..200 {
        parser.feed(b'A', 303);
    }
    assert_eq!(feed(&mut parser, &valid, 304).len(), 1);
    assert_eq!(parser.stats().oversized_packets, 2);
    assert!(feed(&mut parser, &valid[..50], 305).is_empty());
    parser.reset_stream(); // UART overrun recovery.
    assert_eq!(feed(&mut parser, &valid, 306).len(), 1);
}

#[test]
fn m10_and_flight_fix_agree_through_the_shared_interface() {
    use crate::sensors::gps::GpsStream;
    use sensors::Gnss;
    let mut stream = GpsStream::new();
    for byte in packet(1, 7, &fixture()) {
        stream.feed(byte, u32::MAX - 200);
    }
    let shared = stream.at_tick(299).read(2.0).unwrap().unwrap();
    assert_eq!(stream.at_tick(300).read(2.1), Ok(None), "given out once");
    let ours = decode(&fixture()).navigation_fix(1_999_500).unwrap();
    assert!((shared.received_s - 1.9995).abs() < 1e-9 && shared.is_3d);
    assert_eq!(shared.tow_ns, 345_678_000_000_000);
    assert_eq!(
        (shared.latitude_deg, shared.longitude_deg, shared.height_m),
        (ours.latitude_deg, ours.longitude_deg, ours.ellipsoid_height_m)
    );
    assert_eq!(shared.velocity_ned, Some(ours.velocity_ned_mps));
    assert_eq!(shared.sigma_ned_m, Some([1.234, 1.234, 2.345]));
    assert_eq!(shared.velocity_sigma_mps, Some(0.15));

    let mut flat = fixture();
    flat[20] = 2;
    assert!(!decode(&flat).gnss_fix(0.0).is_3d);
}
