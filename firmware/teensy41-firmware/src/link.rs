pub use monoprop_common::TextCommand;
use monoprop_common::{ControlCommand, LegacyGroundCommand, TelemetryFrame};

/// COBS frame delimiter sentinel byte (`0x00`).
/// Both uplink (`Ground -> ESP32 -> Teensy`) and downlink (`Teensy -> ESP32 -> Ground`)
/// frames are COBS-encoded with `postcard` and terminated by `0x00`.
pub const COBS_SENTINEL_BYTE: u8 = 0x00;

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
}

impl<const N: usize> Default for CommandParser<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> CommandParser<N> {
    pub const fn new() -> Self {
        Self {
            buffer: [0; N],
            len: 0,
            last_was_text_cr: false,
            discard_until_sentinel: false,
        }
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

    /// Ingests a single byte from the UART stream using COBS (`0x00` sentinel)
    /// framing for `postcard`-encoded binary packets (`LegacyGroundCommand`,
    /// `ControlCommand`, `TextCommand`, and `&str`), while also supporting
    /// COBS-delimited or newline-delimited ASCII commands (`ready`, `arm`,
    /// `disarm`, `launch`, `hover`, `land`, `abort`, `kill`, `mission standard`,
    /// `mission hover`, `ekf reset`).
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
            return self.decode_cobs_frame(frame_len);
        }

        if matches!(byte, b'\n' | b'\r') && self.len > 0 {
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
        // Check if a raw ASCII text command was terminated by `0x00`
        if let Some(cmd) = recognize_text_command(&self.buffer[..frame_len]) {
            return Some(LinkCommand::Text(cmd));
        }

        // `take_from_bytes_cobs` decodes in-place and mutates the buffer, so keep a
        // copy in `scratch` in case we need to try multiple packet types.
        let mut scratch = [0u8; N];
        scratch[..frame_len].copy_from_slice(&self.buffer[..frame_len]);

        // 1. Try 10-step MPC `LegacyGroundCommand` (`GroundCommand`)
        if let Ok((command, rest)) =
            postcard::take_from_bytes_cobs::<LegacyGroundCommand>(&mut scratch[..frame_len])
        {
            if rest.is_empty() && command.is_valid() {
                return Some(LinkCommand::LegacyControl(command));
            }
        }

        // 2. Try single-step `ControlCommand`
        scratch[..frame_len].copy_from_slice(&self.buffer[..frame_len]);
        if let Ok((command, rest)) =
            postcard::take_from_bytes_cobs::<ControlCommand>(&mut scratch[..frame_len])
        {
            if rest.is_empty() && command.is_valid() {
                return Some(LinkCommand::Control(command));
            }
        }

        // 3. Try COBS + postcard encoded string command (e.g. `postcard::to_slice_cobs("ready", ...)`)
        scratch[..frame_len].copy_from_slice(&self.buffer[..frame_len]);
        if let Ok((text, rest)) = postcard::take_from_bytes_cobs::<&str>(&mut scratch[..frame_len])
        {
            if rest.is_empty() {
                if let Some(cmd) = recognize_text_command(text.as_bytes()) {
                    return Some(LinkCommand::Text(cmd));
                }
            }
        }

        // 4. Try COBS + postcard encoded `TextCommand` enum variant
        scratch[..frame_len].copy_from_slice(&self.buffer[..frame_len]);
        if let Ok((cmd, rest)) =
            postcard::take_from_bytes_cobs::<TextCommand>(&mut scratch[..frame_len])
        {
            if rest.is_empty() {
                return Some(LinkCommand::Text(cmd));
            }
        }

        None
    }
}

/// Serializes and COBS-encodes a telemetry frame into `buffer` using `postcard::to_slice_cobs`.
/// The returned byte count includes the trailing `0x00` COBS sentinel delimiter byte.
pub fn encode_telemetry(
    frame: &TelemetryFrame,
    format: TelemetryFormat,
    buffer: &mut [u8],
) -> Result<usize, postcard::Error> {
    let used = match format {
        TelemetryFormat::Modern => postcard::to_slice_cobs(frame, buffer)?,
        TelemetryFormat::Legacy => postcard::to_slice_cobs(&frame.as_legacy(), buffer)?,
    };
    Ok(used.len())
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
