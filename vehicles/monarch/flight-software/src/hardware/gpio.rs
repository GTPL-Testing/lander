//! Digital outputs through Linux's GPIO character device (`/dev/gpiochipN`, uAPI v2).
//!
//! The few structures it needs are written out here (from `linux/gpio.h`) rather than taken from a
//! crate, so that everything but the ioctl itself compiles and is tested on a development machine.
//!
//! The kernel does not promise what a line does after the program that holds it ends. A valve that
//! must close then needs a resistor on its driver input.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

use std::fs::File;
#[cfg(target_os = "linux")]
use std::os::fd::{AsRawFd, FromRawFd};

/// One on/off output. `true` is the electrically high level.
pub trait DigitalOutput: Send {
    fn set_high(&mut self, high: bool) -> Result<(), String>;
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct LineAttribute {
    id: u32,
    padding: u32,
    /// Union of flags, values and debounce period.
    value: u64,
    /// Lines it applies to (`gpio_v2_line_config_attribute::mask`).
    mask: u64,
}

#[repr(C)]
struct LineRequest {
    offsets: [u32; 64],
    consumer: [u8; 32],
    // gpio_v2_line_config
    flags: u64,
    num_attrs: u32,
    config_padding: [u32; 5],
    attrs: [LineAttribute; 10],
    // end of gpio_v2_line_config
    num_lines: u32,
    event_buffer_size: u32,
    padding: [u32; 5],
    fd: i32,
}

#[repr(C)]
struct LineValues {
    bits: u64,
    mask: u64,
}

const FLAG_OUTPUT: u64 = 1 << 3;
const ATTR_OUTPUT_VALUES: u32 = 2;

/// `_IOWR(0xB4, number, T)`.
const fn iowr<T>(number: u32) -> u32 {
    (3 << 30) | ((std::mem::size_of::<T>() as u32) << 16) | (0xB4 << 8) | number
}
const GET_LINE: u32 = iowr::<LineRequest>(0x07);
const SET_VALUES: u32 = iowr::<LineValues>(0x0F);

fn request(line: u32, high: bool) -> LineRequest {
    let mut offsets = [0; 64];
    offsets[0] = line;
    let mut consumer = [0; 32];
    consumer[..7].copy_from_slice(b"monarch");
    let mut attrs = [LineAttribute::default(); 10];
    // The level the line has from the moment it becomes an output.
    attrs[0] = LineAttribute { id: ATTR_OUTPUT_VALUES, padding: 0, value: high as u64, mask: 1 };
    LineRequest {
        offsets,
        consumer,
        flags: FLAG_OUTPUT,
        num_attrs: 1,
        config_padding: [0; 5],
        attrs,
        num_lines: 1,
        event_buffer_size: 0,
        padding: [0; 5],
        fd: -1,
    }
}

pub struct GpioLine {
    name: String,
    line: File,
    high: bool,
}

impl GpioLine {
    /// Claim `line` of `chip` (such as `/dev/gpiochip0`) as an output that starts at `high`.
    pub fn open(chip: &str, line: u32, high: bool) -> Result<Self, String> {
        Self::claim(format!("GPIO {chip} line {line}"), chip, line, high)
    }

    #[cfg(not(target_os = "linux"))]
    fn claim(name: String, _chip: &str, _line: u32, _high: bool) -> Result<Self, String> {
        Err(format!("{name}: GPIO needs Linux"))
    }

    #[cfg(target_os = "linux")]
    fn claim(name: String, chip: &str, line: u32, high: bool) -> Result<Self, String> {
        let device = std::fs::OpenOptions::new().read(true).write(true).open(chip).map_err(|e| format!("{name}: {e}"))?;
        let mut request = request(line, high);
        // SAFETY: the request is the structure GET_LINE expects and outlives the call.
        let result = unsafe { libc::ioctl(device.as_raw_fd(), GET_LINE as _, &mut request as *mut LineRequest) };
        if result < 0 || request.fd < 0 {
            return Err(format!("{name}: {}", std::io::Error::last_os_error()));
        }
        // SAFETY: the kernel just gave us this descriptor and nothing else owns it.
        let line = unsafe { File::from_raw_fd(request.fd) };
        Ok(Self { name, line, high })
    }
}

#[cfg(not(target_os = "linux"))]
impl DigitalOutput for GpioLine {
    fn set_high(&mut self, _high: bool) -> Result<(), String> {
        Err(format!("{}: GPIO needs Linux", self.name))
    }
}

#[cfg(target_os = "linux")]
impl DigitalOutput for GpioLine {
    fn set_high(&mut self, high: bool) -> Result<(), String> {
        if high == self.high {
            return Ok(());
        }
        let mut values = LineValues { bits: high as u64, mask: 1 };
        // SAFETY: as above.
        if unsafe { libc::ioctl(self.line.as_raw_fd(), SET_VALUES as _, &mut values as *mut LineValues) } < 0 {
            return Err(format!("{}: {}", self.name, std::io::Error::last_os_error()));
        }
        self.high = high;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::offset_of;

    /// Sizes and numbers of `linux/gpio.h`.
    #[test]
    fn structures_match_the_kernel_interface() {
        assert_eq!((std::mem::size_of::<LineRequest>(), std::mem::size_of::<LineValues>()), (592, 16));
        assert_eq!((offset_of!(LineRequest, flags), offset_of!(LineRequest, attrs)), (288, 320));
        assert_eq!((offset_of!(LineRequest, num_lines), offset_of!(LineRequest, fd)), (560, 588));
        assert_eq!((GET_LINE, SET_VALUES), (0xC250_B407, 0xC010_B40F));
    }

    #[test]
    fn a_line_starts_at_the_level_it_was_asked_for() {
        for high in [false, true] {
            let r = request(105, high);
            assert_eq!((r.offsets[0], r.num_lines, r.num_attrs), (105, 1, 1));
            assert_eq!((r.attrs[0].value, r.attrs[0].mask), (high as u64, 1));
        }
    }

    #[test]
    fn a_missing_chip_is_a_clear_error() {
        let error = GpioLine::open("/dev/no-such-gpiochip", 3, false).err().unwrap();
        assert!(error.contains("/dev/no-such-gpiochip line 3"), "{error}");
    }
}
