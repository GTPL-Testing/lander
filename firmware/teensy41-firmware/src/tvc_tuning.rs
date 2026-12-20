//! Bench-only USB commands. Trims are absolute signed pulse offsets in microseconds.
use crate::actuators::TvcServoConfig;

#[derive(Debug, PartialEq, Eq)]
pub enum Command {
    Get { id: u32 },
    Set { id: u32, x: i16, y: i16 },
}
impl Command {
    pub fn parse(line: &[u8]) -> Option<Self> {
        let mut words = core::str::from_utf8(line).ok()?.split_ascii_whitespace();
        let verb = words.next()?;
        let id = words.next()?.parse().ok()?;
        let command = match verb {
            "GET" => Self::Get { id },
            "SET" => Self::Set {
                id,
                x: words.next()?.parse().ok()?,
                y: words.next()?.parse().ok()?,
            },
            _ => return None,
        };
        words.next().is_none().then_some(command)
    }
}

/// Reject rather than silently clamp trims outside the driver's pulse limits.
pub fn with_trims(mut config: TvcServoConfig, x: i16, y: i16) -> Option<TvcServoConfig> {
    for trim in [x, y] {
        let pulse = i32::from(config.neutral_pulse_us) + i32::from(trim);
        if pulse < i32::from(config.min_pulse_us) || pulse > i32::from(config.max_pulse_us) {
            return None;
        }
    }
    config.x_trim_us = x;
    config.y_trim_us = y;
    Some(config)
}

/// Discard an entire overlong line, never interpret its suffix as a command.
pub struct LineBuffer {
    bytes: [u8; 64],
    len: usize,
    overflow: bool,
}
impl LineBuffer {
    pub const fn new() -> Self {
        Self {
            bytes: [0; 64],
            len: 0,
            overflow: false,
        }
    }
    /// None = incomplete; Some(None) = invalid; Some(Some(..)) = command.
    pub fn push(&mut self, byte: u8) -> Option<Option<Command>> {
        if byte == b'\n' {
            let command = if self.overflow {
                None
            } else {
                Command::parse(&self.bytes[..self.len])
            };
            self.len = 0;
            self.overflow = false;
            return Some(command);
        }
        if self.len == self.bytes.len() {
            self.overflow = true;
        } else {
            self.bytes[self.len] = byte;
            self.len += 1;
        }
        None
    }
}
impl Default for LineBuffer {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn strict_commands_and_signed_offsets() {
        assert_eq!(
            Command::parse(b"SET 42 -12 +34\r"),
            Some(Command::Set {
                id: 42,
                x: -12,
                y: 34
            })
        );
        assert_eq!(Command::parse(b"GET 7"), Some(Command::Get { id: 7 }));
        for line in [
            b"SET 1 32768 0".as_slice(),
            b"SET 1 0",
            b"GET 1 extra",
            b"SET 1 NaN 0",
            b"SET -1 0 0",
            b"\xff",
        ] {
            assert_eq!(Command::parse(line), None);
        }
    }
    #[test]
    fn overlong_command_cannot_apply_its_suffix() {
        let mut buffer = LineBuffer::new();
        for _ in 0..65 {
            assert!(buffer.push(b' ').is_none());
        }
        for byte in b"SET 1 20 30" {
            assert!(buffer.push(*byte).is_none());
        }
        assert_eq!(buffer.push(b'\n'), Some(None));
        for byte in b"GET 2\r" {
            assert!(buffer.push(*byte).is_none());
        }
        assert_eq!(buffer.push(b'\n'), Some(Some(Command::Get { id: 2 })));
    }
    #[test]
    fn limits_are_absolute_pulses_and_neutral_is_exact() {
        let config = TvcServoConfig::default();
        let low = (i32::from(config.min_pulse_us) - i32::from(config.neutral_pulse_us)) as i16;
        let high = (i32::from(config.max_pulse_us) - i32::from(config.neutral_pulse_us)) as i16;
        assert!(with_trims(config, low - 1, 0).is_none());
        assert!(with_trims(config, 0, high + 1).is_none());
        assert!(with_trims(config, i16::MIN, i16::MAX).is_none());
        let trimmed = with_trims(config, low, high).unwrap();
        assert_eq!(trimmed.neutral_pulses().x_us, config.min_pulse_us);
        assert_eq!(trimmed.neutral_pulses().y_us, config.max_pulse_us);
        assert_eq!(
            trimmed.gimbal_deg_to_servo_deg(crate::actuators::TvcAnglesDeg::zero()),
            crate::actuators::TvcAnglesDeg::zero()
        );
    }
}
