use monoprop_common::{ControlCommand, LegacyGroundCommand, TelemetryFrame};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TextCommand {
    Go,
    Land,
    Kill,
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
}

impl<const N: usize> CommandParser<N> {
    pub const fn new() -> Self {
        Self {
            buffer: [0; N],
            len: 0,
        }
    }

    pub fn ingest(&mut self, byte: u8) -> Option<LinkCommand> {
        if matches!(byte, b'\n' | b'\r') {
            let command = recognize_text_command(&self.buffer[..self.len]).map(LinkCommand::Text);
            self.len = 0;
            return command;
        }

        if self.len < N {
            self.buffer[self.len] = byte;
            self.len += 1;
        } else {
            self.len = 0;
            return None;
        }

        if let Ok(command) = postcard::from_bytes::<ControlCommand>(&self.buffer[..self.len]) {
            self.len = 0;
            return Some(LinkCommand::Control(command));
        }

        if let Ok(command) = postcard::from_bytes::<LegacyGroundCommand>(&self.buffer[..self.len]) {
            self.len = 0;
            return Some(LinkCommand::LegacyControl(command));
        }

        None
    }
}

pub fn encode_telemetry(
    frame: &TelemetryFrame,
    format: TelemetryFormat,
    buffer: &mut [u8],
) -> Result<usize, postcard::Error> {
    let used = match format {
        TelemetryFormat::Modern => postcard::to_slice(frame, buffer)?,
        TelemetryFormat::Legacy => postcard::to_slice(&frame.as_legacy(), buffer)?,
    };
    Ok(used.len())
}

fn recognize_text_command(data: &[u8]) -> Option<TextCommand> {
    match data {
        b"go" => Some(TextCommand::Go),
        b"land" => Some(TextCommand::Land),
        b"kill" => Some(TextCommand::Kill),
        _ => None,
    }
}
