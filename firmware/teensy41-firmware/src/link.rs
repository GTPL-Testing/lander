pub use monoprop_common::TextCommand;
use monoprop_common::wire::{self, FrameError};
use monoprop_common::{ControlCommand, LegacyGroundCommand, TelemetryFrame};

/// COBS frame delimiter sentinel byte (`0x00`).
/// Both uplink (`Ground -> ESP32 -> Teensy`) and downlink (`Teensy -> ESP32 -> Ground`)
/// frames are `monoprop_common::wire` frames: postcard bytes plus a CRC-16,
/// COBS-encoded and terminated by `0x00`.
pub const COBS_SENTINEL_BYTE: u8 = 0x00;

/// Counters for frames the parser dropped, for link diagnostics.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ParserStats {
    pub frames_accepted: u32,
    pub crc_errors: u32,
    pub cobs_errors: u32,
    pub unknown_payloads: u32,
    pub oversized_frames: u32,
}

#[derive(Debug, Clone, Copy)]
pub enum LinkCommand {
    Control(ControlCommand),
    LegacyControl(LegacyGroundCommand),
    Text(TextCommand),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TelemetryFormat {
    Modern,
    Legacy,
}

pub struct CommandParser<const N: usize> {
    buffer: [u8; N],
    len: usize,
    last_was_text_cr: bool,
    discard_until_sentinel: bool,
    ascii_text: bool,
    stats: ParserStats,
}

impl<const N: usize> Default for CommandParser<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> CommandParser<N> {
    /// Binary-only parser for the ESP32 UART: CRC-checked frames only.
    /// Typed `TextCommand` frames are accepted; ASCII text lines are not,
    /// because a newline inside a binary frame could otherwise end it early
    /// and be read as a command.
    pub const fn new() -> Self {
        Self::with_ascii(false)
    }

    /// Parser that also accepts newline- or `0x00`-terminated ASCII commands
    /// (`ready`, `arm`, ...). For a USB serial console only, never the radio link.
    pub const fn with_ascii_text() -> Self {
        Self::with_ascii(true)
    }

    const fn with_ascii(ascii_text: bool) -> Self {
        Self {
            buffer: [0; N],
            len: 0,
            last_was_text_cr: false,
            discard_until_sentinel: false,
            ascii_text,
            stats: ParserStats {
                frames_accepted: 0,
                crc_errors: 0,
                cobs_errors: 0,
                unknown_payloads: 0,
                oversized_frames: 0,
            },
        }
    }

    pub fn stats(&self) -> ParserStats {
        self.stats
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn reset(&mut self) {
        self.len = 0;
        self.last_was_text_cr = false;
        self.discard_until_sentinel = false;
    }

    /// Ingests a single byte using COBS (`0x00` sentinel) framing for
    /// CRC-checked postcard packets (`LegacyGroundCommand`, `ControlCommand`,
    /// `TextCommand`). Only a parser built with `with_ascii_text` also accepts
    /// newline- or `0x00`-delimited ASCII commands and postcard strings.
    pub fn ingest(&mut self, byte: u8) -> Option<LinkCommand> {
        if self.discard_until_sentinel {
            if byte == COBS_SENTINEL_BYTE {
                self.discard_until_sentinel = false;
            }
            return None;
        }

        if self.last_was_text_cr {
            self.last_was_text_cr = false;
            if byte == b'\n' && self.len == 0 {
                return None;
            }
        }

        if byte == COBS_SENTINEL_BYTE {
            if self.len == 0 {
                return None;
            }
            let frame_len = self.len;
            self.len = 0;
            let command = self.decode_cobs_frame(frame_len);
            if command.is_some() {
                self.stats.frames_accepted = self.stats.frames_accepted.wrapping_add(1);
            }
            return command;
        }

        if self.ascii_text && matches!(byte, b'\n' | b'\r') && self.len > 0 {
            if let Some(cmd) = recognize_text_command(&self.buffer[..self.len]) {
                self.reset();
                self.last_was_text_cr = byte == b'\r';
                return Some(LinkCommand::Text(cmd));
            }
        }

        if self.len < N {
            self.buffer[self.len] = byte;
            self.len += 1;
        } else {
            // Oversized frame without seeing a `0x00` sentinel; discard the rest
            // of this frame through its `0x00` delimiter (matching `esp32Firmware`).
            self.len = 0;
            self.last_was_text_cr = false;
            self.discard_until_sentinel = true;
            self.stats.oversized_frames = self.stats.oversized_frames.wrapping_add(1);
        }

        None
    }

    #[inline]
    pub fn ingest_at(&mut self, byte: u8, _now_us: u64) -> Option<LinkCommand> {
        self.ingest(byte)
    }

    #[inline]
    pub fn poll_idle(&mut self, _now_us: u64) -> Option<LinkCommand> {
        None
    }

    fn decode_cobs_frame(&mut self, frame_len: usize) -> Option<LinkCommand> {
        // Raw ASCII terminated by `0x00` (USB console only).
        if self.ascii_text
            && let Some(cmd) = recognize_text_command(&self.buffer[..frame_len])
        {
            return Some(LinkCommand::Text(cmd));
        }

        // Decode a copy so the raw bytes survive for the text check above.
        let mut scratch = [0u8; N];
        scratch[..frame_len].copy_from_slice(&self.buffer[..frame_len]);
        let payload = match wire::verify_frame(&mut scratch[..frame_len]) {
            Ok(payload) => payload,
            Err(FrameError::Crc) => {
                self.stats.crc_errors = self.stats.crc_errors.wrapping_add(1);
                return None;
            }
            Err(_) => {
                self.stats.cobs_errors = self.stats.cobs_errors.wrapping_add(1);
                return None;
            }
        };

        // The CRC is verified; now identify the message. `decode_payload`
        // rejects trailing bytes, and the candidate types differ in length.
        if let Ok(command) = wire::decode_payload::<LegacyGroundCommand>(payload) {
            if command.is_valid() {
                return Some(LinkCommand::LegacyControl(command));
            }
        }
        if let Ok(command) = wire::decode_payload::<ControlCommand>(payload) {
            if command.is_valid() {
                return Some(LinkCommand::Control(command));
            }
        }
        if self.ascii_text
            && let Ok(text) = wire::decode_payload::<&str>(payload)
            && let Some(cmd) = recognize_text_command(text.as_bytes())
        {
            return Some(LinkCommand::Text(cmd));
        }
        if let Ok(cmd) = wire::decode_payload::<TextCommand>(payload) {
            return Some(LinkCommand::Text(cmd));
        }

        self.stats.unknown_payloads = self.stats.unknown_payloads.wrapping_add(1);
        None
    }
}

/// Serializes a telemetry frame into `buffer` as a CRC-checked wire frame.
/// The returned byte count includes the trailing `0x00` COBS sentinel delimiter byte.
pub fn encode_telemetry(
    frame: &TelemetryFrame,
    format: TelemetryFormat,
    buffer: &mut [u8],
) -> Result<usize, FrameError> {
    match format {
        TelemetryFormat::Modern => wire::encode_frame(frame, buffer),
        TelemetryFormat::Legacy => wire::encode_frame(&frame.as_legacy(), buffer),
    }
}

/// Encodes any uplink message the way ground software must: postcard, CRC-16,
/// COBS, `0x00`. Used by tests and host tools.
pub fn encode_uplink<T: serde::Serialize + ?Sized>(
    message: &T,
    buffer: &mut [u8],
) -> Result<usize, FrameError> {
    wire::encode_frame(message, buffer)
}

fn recognize_text_command(data: &[u8]) -> Option<TextCommand> {
    let trimmed = trim_ascii_whitespace(data);
    if trimmed.is_empty() || trimmed.len() > 24 {
        return None;
    }
    let mut lower = [0u8; 24];
    for (dst, &src) in lower.iter_mut().zip(trimmed.iter()) {
        *dst = src.to_ascii_lowercase();
    }
    match &lower[..trimmed.len()] {
        b"ready" => Some(TextCommand::Ready),
        b"arm" => Some(TextCommand::Arm),
        b"disarm" => Some(TextCommand::Disarm),
        b"launch" | b"go" => Some(TextCommand::Launch),
        b"hover" => Some(TextCommand::Hover),
        b"land" | b"descent" => Some(TextCommand::Land),
        b"abort" => Some(TextCommand::Abort),
        b"kill" => Some(TextCommand::Kill),
        b"ekf reset" => Some(TextCommand::ResetEkf),
        b"reset" => Some(TextCommand::ResetTermination),
        b"mission standard" | b"mission_standard" | b"standard" | b"mission full" => {
            Some(TextCommand::MissionStandard)
        }
        b"mission hover" | b"mission_hover" | b"tethered" | b"hover_only" | b"mission tethered" => {
            Some(TextCommand::MissionTetheredHover)
        }
        _ => None,
    }
}

fn trim_ascii_whitespace(mut data: &[u8]) -> &[u8] {
    while let Some((&first, rest)) = data.split_first() {
        if matches!(first, b' ' | b'\t' | b'\r' | b'\n') {
            data = rest;
        } else {
            break;
        }
    }
    while let Some((&last, rest)) = data.split_last() {
        if matches!(last, b' ' | b'\t' | b'\r' | b'\n') {
            data = rest;
        } else {
            break;
        }
    }
    data
}

#[cfg(test)]
mod tests {
    use super::*;
    use monoprop_common::ActuatorCommand;

    fn feed<const N: usize>(parser: &mut CommandParser<N>, bytes: &[u8]) -> Option<LinkCommand> {
        let mut out = None;
        for &byte in bytes {
            if let Some(command) = parser.ingest(byte) {
                assert!(out.is_none(), "one frame decoded twice");
                out = Some(command);
            }
        }
        out
    }

    fn control_frame(sequence: u32) -> ([u8; 128], usize) {
        let mut buffer = [0u8; 128];
        let len = encode_uplink(
            &ControlCommand {
                sequence,
                target_phase: monoprop_common::FlightPhase::Hover,
                actuator_command: ActuatorCommand {
                    thrust_norm: 0.5,
                    ..ActuatorCommand::default()
                },
            },
            &mut buffer,
        )
        .unwrap();
        (buffer, len)
    }

    #[test]
    fn corrupted_uplink_frame_is_dropped_and_counted() {
        let mut parser = CommandParser::<256>::new();
        let (mut frame, len) = control_frame(3);
        frame[5] ^= 0x01;
        assert!(feed(&mut parser, &frame[..len]).is_none());
        assert_eq!(parser.stats().crc_errors, 1);
        // The next clean frame still decodes: framing resynchronizes on 0x00.
        let (frame, len) = control_frame(4);
        match feed(&mut parser, &frame[..len]) {
            Some(LinkCommand::Control(command)) => assert_eq!(command.sequence, 4),
            other => panic!("unexpected {other:?}"),
        }
        assert_eq!(parser.stats().frames_accepted, 1);
    }

    #[test]
    fn ascii_text_is_ignored_on_the_binary_link() {
        let mut parser = CommandParser::<256>::new();
        assert!(feed(&mut parser, b"kill\n").is_none());
        assert!(feed(&mut parser, b"\0arm\0").is_none());
        // A newline byte inside a binary frame must not split it.
        let mut buffer = [0u8; 128];
        let len = encode_uplink(
            &ControlCommand {
                sequence: u32::from(b'\n') | (u32::from(b'\n') << 8),
                ..ControlCommand::default()
            },
            &mut buffer,
        )
        .unwrap();
        assert!(matches!(
            feed(&mut parser, &buffer[..len]),
            Some(LinkCommand::Control(_))
        ));
        // Typed, CRC-checked text commands still work.
        let len = encode_uplink(&TextCommand::Kill, &mut buffer).unwrap();
        assert!(matches!(
            feed(&mut parser, &buffer[..len]),
            Some(LinkCommand::Text(TextCommand::Kill))
        ));
    }

    #[test]
    fn usb_console_parser_still_accepts_ascii_lines() {
        let mut parser = CommandParser::<256>::with_ascii_text();
        assert!(matches!(
            feed(&mut parser, b"kill\r\n"),
            Some(LinkCommand::Text(TextCommand::Kill))
        ));
    }

    #[test]
    fn frames_without_crc_are_not_commands() {
        let mut parser = CommandParser::<256>::new();
        let mut buffer = [0u8; 64];
        let unchecked = postcard::to_slice_cobs(&TextCommand::Arm, &mut buffer).unwrap();
        assert!(feed(&mut parser, unchecked).is_none());
    }
}
