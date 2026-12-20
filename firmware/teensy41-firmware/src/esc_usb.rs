//! Bounded USB CDC command/status console for the ESC bench test.
//! USB initialization follows the working TVC tuning console.
use crate::link::{CommandParser, LinkCommand};
use core::fmt::Write;
use monoprop_common::{EscTestTelemetry, TextCommand};
use teensy4_bsp::hal::usbd::{BusAdapter, gpt::Instance::Gpt0};
use usb_device::device::{UsbDevice, UsbDeviceState};
use usbd_serial::SerialPort;

pub const STOP: u8 = 2;

pub struct UsbMailbox {
    pub commands: u8,
    pub status: Option<EscTestTelemetry>,
}

pub struct EscUsb {
    pub serial: SerialPort<'static, BusAdapter>,
    pub device: UsbDevice<'static, BusAdapter>,
    configured: bool,
    connected: bool,
    parser: CommandParser<64>,
    output: Output,
}

struct Output {
    bytes: [u8; 256],
    len: usize,
    sent: usize,
}
impl Output {
    const fn new() -> Self {
        Self {
            bytes: [0; 256],
            len: 0,
            sent: 0,
        }
    }
}
impl Write for Output {
    fn write_str(&mut self, text: &str) -> core::fmt::Result {
        let end = self.len + text.len();
        if end > self.bytes.len() {
            return Err(core::fmt::Error);
        }
        self.bytes[self.len..end].copy_from_slice(text.as_bytes());
        self.len = end;
        Ok(())
    }
}

impl EscUsb {
    pub fn new(
        serial: SerialPort<'static, BusAdapter>,
        device: UsbDevice<'static, BusAdapter>,
    ) -> Self {
        Self {
            serial,
            device,
            configured: false,
            connected: false,
            parser: CommandParser::with_ascii_text(),
            output: Output::new(),
        }
    }

    pub fn poll(&mut self, mailbox: &mut UsbMailbox) {
        self.device.bus().gpt_mut(Gpt0, |t| {
            while t.is_elapsed() {
                t.clear_elapsed();
            }
        });
        self.device.poll(&mut [&mut self.serial]);
        if self.device.state() != UsbDeviceState::Configured {
            self.device.bus().gpt_mut(Gpt0, |t| t.stop());
            self.configured = false;
            self.connected = false;
            self.parser.reset();
            self.output = Output::new();
            return;
        }
        if !self.configured {
            self.device.bus().configure();
            self.device.bus().gpt_mut(Gpt0, |t| t.run());
            self.configured = true;
        }
        if !self.serial.dtr() {
            self.connected = false;
            self.parser.reset();
            self.output = Output::new();
            let _ = self.serial.read(&mut [0; 64]);
            return;
        }
        if !self.connected {
            self.connected = true;
            self.parser.reset();
            self.output = Output::new();
            let _ = writeln!(
                self.output,
                "ESC USB console v9. Lower=p36 upper=p37. Automatic 15/17.5/20% PWM loop; 5s idle between cycles.\r\nStop: disarm, abort, kill + Enter. Reset restarts the test. No RPM/current sensing.\r"
            );
        }
        // Always drain commands, even if the host isn't reading status replies.
        let mut input = [0; 64];
        if let Ok(len) = self.serial.read(&mut input) {
            for &byte in &input[..len] {
                if let Some(LinkCommand::Text(command)) = self.parser.ingest(byte) {
                    match command {
                        TextCommand::Disarm | TextCommand::Abort | TextCommand::Kill => {
                            mailbox.commands |= STOP
                        }
                        _ => (),
                    }
                }
                // USB console is line-based; discard an unrecognized line.
                if matches!(byte, b'\r' | b'\n') {
                    self.parser.reset();
                }
            }
        }
        if self.output.sent == self.output.len {
            self.output = Output::new();
            if let Some(s) = mailbox.status.take() {
                let _ = writeln!(
                    self.output,
                    "ESC phase={:?} step={}/{} throttle={:.1}% PWM_lower36_upper37=[{},{}]us remaining={}ms stop={} UART_RX={} TX={}\r",
                    s.phase,
                    s.step,
                    s.steps_total,
                    s.commanded_throttle_norm * 100.0,
                    s.left_pulse_us,
                    s.right_pulse_us,
                    s.phase_remaining_ms,
                    s.stop_latched,
                    s.rx_bytes,
                    s.tx_bytes_queued
                );
            }
        }
        if self.output.sent < self.output.len {
            if let Ok(n) = self
                .serial
                .write(&self.output.bytes[self.output.sent..self.output.len])
            {
                self.output.sent += n;
            }
        }
        let _ = self.serial.flush();
    }
}
