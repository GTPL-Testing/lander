use monoprop_common::{ControlCommand, TelemetryFrame};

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

    pub fn ingest(&mut self, byte: u8) -> Option<ControlCommand> {
        if matches!(byte, b'\n' | b'\r') {
            self.len = 0;
            return None;
        }

        if self.len < N {
            self.buffer[self.len] = byte;
            self.len += 1;
        } else {
            self.len = 0;
            return None;
        }

        match postcard::from_bytes::<ControlCommand>(&self.buffer[..self.len]) {
            Ok(command) => {
                self.len = 0;
                Some(command)
            }
            Err(_) => None,
        }
    }
}

pub fn encode_telemetry(
    frame: &TelemetryFrame,
    buffer: &mut [u8],
) -> Result<usize, postcard::Error> {
    let used = postcard::to_slice(frame, buffer)?;
    Ok(used.len())
}
