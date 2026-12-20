//! Integrity-checked link frames shared by the Teensy, the ESP32 bridge tools
//! and ground software:
//!
//! ```text
//! COBS( postcard(message) || CRC-16 little-endian ) || 0x00
//! ```
//!
//! The CRC is CRC-16/CCITT-FALSE (polynomial 0x1021, initial value 0xFFFF, no
//! reflection, no final XOR; check value 0x29B1 for the ASCII bytes
//! "123456789"). It covers the postcard bytes only, before COBS stuffing. A
//! frame whose CRC does not match is dropped whole, so a flipped bit on the
//! UART or a merged/partial frame can never be decoded as a different command.

use serde::{Deserialize, Serialize};

/// Bytes of CRC appended after the postcard payload.
pub const CRC_LEN: usize = 2;
/// Largest postcard payload (before the CRC) accepted or produced.
pub const MAX_PAYLOAD_BYTES: usize = 256;
/// Largest complete frame on the wire, including COBS overhead and the 0x00 delimiter.
pub const MAX_FRAME_BYTES: usize = cobs::max_encoding_length(MAX_PAYLOAD_BYTES + CRC_LEN) + 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameError {
    /// The message did not fit in `MAX_PAYLOAD_BYTES` or failed to serialize.
    Serialize,
    /// The output buffer cannot hold the encoded frame.
    BufferTooSmall,
    /// No bytes between delimiters.
    Empty,
    /// The bytes are not valid COBS.
    Cobs,
    /// Shorter than one payload byte plus the CRC.
    TooShort,
    /// CRC mismatch: corrupted or truncated frame.
    Crc,
    /// The verified payload is not the requested message type.
    Deserialize,
    /// The verified payload has bytes left over after the message.
    Trailing,
}

/// CRC-16/CCITT-FALSE.
pub fn crc16(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &byte in data {
        crc ^= u16::from(byte) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// Serialize `message`, append its CRC, COBS-encode into `out` and terminate
/// with 0x00. Returns the number of bytes written, delimiter included.
pub fn encode_frame<T: Serialize + ?Sized>(message: &T, out: &mut [u8]) -> Result<usize, FrameError> {
    let mut payload = [0u8; MAX_PAYLOAD_BYTES + CRC_LEN];
    let used = postcard::to_slice(message, &mut payload[..MAX_PAYLOAD_BYTES])
        .map_err(|_| FrameError::Serialize)?
        .len();
    let crc = crc16(&payload[..used]);
    payload[used..used + CRC_LEN].copy_from_slice(&crc.to_le_bytes());
    let len = used + CRC_LEN;
    if out.len() < cobs::max_encoding_length(len) + 1 {
        return Err(FrameError::BufferTooSmall);
    }
    let encoded = cobs::encode(&payload[..len], out);
    out[encoded] = 0;
    Ok(encoded + 1)
}

/// COBS-decode one frame in place and verify its CRC. `frame` holds the bytes
/// between two delimiters; a single trailing 0x00 is tolerated. Returns the
/// verified postcard payload (CRC removed), borrowed from `frame`.
pub fn verify_frame(frame: &mut [u8]) -> Result<&[u8], FrameError> {
    let end = match frame.last() {
        None => return Err(FrameError::Empty),
        Some(0) => frame.len() - 1,
        Some(_) => frame.len(),
    };
    let frame = &mut frame[..end];
    if frame.is_empty() {
        return Err(FrameError::Empty);
    }
    if frame.contains(&0) {
        return Err(FrameError::Cobs);
    }
    let len = cobs::decode_in_place(frame).map_err(|_| FrameError::Cobs)?;
    if len <= CRC_LEN {
        return Err(FrameError::TooShort);
    }
    let decoded: &[u8] = &frame[..len];
    let (body, crc) = decoded.split_at(len - CRC_LEN);
    if crc16(body).to_le_bytes() != [crc[0], crc[1]] {
        return Err(FrameError::Crc);
    }
    Ok(body)
}

/// Deserialize a payload already checked by `verify_frame`, rejecting
/// leftover bytes so one message type cannot be mistaken for a prefix of another.
pub fn decode_payload<'a, T: Deserialize<'a>>(payload: &'a [u8]) -> Result<T, FrameError> {
    let (message, rest) =
        postcard::take_from_bytes(payload).map_err(|_| FrameError::Deserialize)?;
    if !rest.is_empty() {
        return Err(FrameError::Trailing);
    }
    Ok(message)
}

/// `verify_frame` followed by `decode_payload`.
pub fn decode_frame<'a, T: Deserialize<'a>>(frame: &'a mut [u8]) -> Result<T, FrameError> {
    decode_payload(verify_frame(frame)?)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{ControlCommand, TextCommand};

    #[test]
    fn crc_matches_the_published_check_value() {
        assert_eq!(crc16(b"123456789"), 0x29B1);
        assert_eq!(crc16(b""), 0xFFFF);
    }

    #[test]
    fn round_trip_and_single_delimiter() {
        let command = ControlCommand {
            sequence: 77,
            ..ControlCommand::default()
        };
        let mut buffer = [0u8; MAX_FRAME_BYTES];
        let len = encode_frame(&command, &mut buffer).unwrap();
        assert_eq!(buffer[len - 1], 0);
        assert!(!buffer[..len - 1].contains(&0));
        let decoded: ControlCommand = decode_frame(&mut buffer[..len]).unwrap();
        assert_eq!(decoded.sequence, 77);
    }

    #[test]
    fn every_single_bit_flip_is_rejected() {
        let mut clean = [0u8; MAX_FRAME_BYTES];
        let len = encode_frame(&TextCommand::Kill, &mut clean).unwrap();
        for byte in 0..len - 1 {
            for bit in 0..8 {
                let mut frame = clean;
                frame[byte] ^= 1 << bit;
                assert!(
                    decode_frame::<TextCommand>(&mut frame[..len]).is_err(),
                    "flip at byte {byte} bit {bit} decoded"
                );
            }
        }
    }

    #[test]
    fn frames_without_crc_are_rejected() {
        // A legacy postcard+COBS frame (no CRC) must not be accepted.
        let mut legacy = [0u8; 64];
        let len = postcard::to_slice_cobs(&TextCommand::Arm, &mut legacy)
            .unwrap()
            .len();
        assert!(decode_frame::<TextCommand>(&mut legacy[..len]).is_err());
        assert_eq!(
            decode_frame::<TextCommand>(&mut [0u8][..]),
            Err(FrameError::Empty)
        );
    }

    #[test]
    fn oversized_output_is_refused() {
        let mut small = [0u8; 4];
        assert_eq!(
            encode_frame(&ControlCommand::default(), &mut small),
            Err(FrameError::BufferTooSmall)
        );
    }
}
