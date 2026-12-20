#![no_std]
#![no_main]

use teensy4_panic as _;

#[rtic::app(device = teensy4_bsp, peripherals = true)]
mod app {
    use core::fmt::Write;
    use monoprop_teensy41_firmware::{
        actuators::{MonopropTvcActuators, monoprop_tvc_actuators},
        tvc_tuning::{Command, LineBuffer, with_trims},
    };
    use teensy4_bsp::{
        board,
        hal::usbd::{
            BusAdapter, EndpointMemory, EndpointState, Speed,
            gpt::{Instance::Gpt0, Mode},
        },
    };
    use usb_device::{
        bus::UsbBusAllocator,
        device::{UsbDevice, UsbDeviceBuilder, UsbDeviceState, UsbVidPid},
    };
    use usbd_serial::SerialPort;

    /// Retain partial writes across interrupts; never block on a host.
    struct Reply {
        bytes: [u8; 128],
        len: usize,
        sent: usize,
    }
    impl Reply {
        const fn new() -> Self {
            Self {
                bytes: [0; 128],
                len: 0,
                sent: 0,
            }
        }
    }
    impl Write for Reply {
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

    #[shared]
    struct Shared {}
    #[local]
    struct Local {
        serial: SerialPort<'static, BusAdapter>,
        device: UsbDevice<'static, BusAdapter>,
        tvc: MonopropTvcActuators,
        line: LineBuffer,
        reply: Reply,
        configured: bool,
        connected: bool,
    }

    #[init(local = [
        ep_memory: EndpointMemory<1024> = EndpointMemory::new(),
        ep_state: EndpointState = EndpointState::max_endpoints(),
        usb_bus: Option<UsbBusAllocator<BusAdapter>> = None,
    ])]
    fn init(cx: init::Context) -> (Shared, Local) {
        let board::Resources {
            usb,
            pins,
            flexpwm1,
            ..
        } = board::t41(cx.device);
        // Only TVC outputs are initialized. No ESC, sensors, or flight runtime.
        let mut tvc = monoprop_tvc_actuators(flexpwm1, pins.p8, pins.p7);
        tvc.neutral();
        let bus =
            BusAdapter::with_speed(usb, cx.local.ep_memory, cx.local.ep_state, Speed::LowFull);
        bus.set_interrupts(true);
        bus.gpt_mut(Gpt0, |timer| {
            timer.stop();
            timer.clear_elapsed();
            timer.set_interrupt_enabled(true);
            timer.set_mode(Mode::Repeat);
            timer.set_load(10_000);
            timer.reset();
        });
        let bus = cx.local.usb_bus.insert(UsbBusAllocator::new(bus));
        let serial = SerialPort::new(bus);
        let device = UsbDeviceBuilder::new(bus, UsbVidPid(0x5824, 0x27dd))
            .product("Monoprop TVC tuning")
            .device_class(usbd_serial::USB_CLASS_CDC)
            // Match the known-working Teensy USB logger's control endpoint size.
            .max_packet_size_0(64)
            .build();
        (
            Shared {},
            Local {
                serial,
                device,
                tvc,
                line: LineBuffer::new(),
                reply: Reply::new(),
                configured: false,
                connected: false,
            },
        )
    }

    #[task(binds = USB_OTG1, local = [serial, device, tvc, line, reply, configured, connected])]
    fn usb_interrupt(cx: usb_interrupt::Context) {
        let usb_interrupt::LocalResources {
            serial,
            device,
            tvc,
            line,
            reply,
            configured,
            connected,
            ..
        } = cx.local;
        device.bus().gpt_mut(Gpt0, |timer| {
            while timer.is_elapsed() {
                timer.clear_elapsed();
            }
        });
        device.poll(&mut [serial]);
        let ready = device.state() == UsbDeviceState::Configured;
        // Non-control endpoints are not usable until bus.configure(). In particular,
        // don't read CDC while Windows is requesting configuration descriptors.
        if !ready {
            device.bus().gpt_mut(Gpt0, |timer| timer.stop());
            *configured = false;
            *connected = false;
            *line = LineBuffer::new();
            *reply = Reply::new();
            return;
        }
        if ready && !*configured {
            device.bus().configure();
            device.bus().gpt_mut(Gpt0, |timer| timer.run());
        }
        *configured = ready;
        let open = ready && serial.dtr();
        if !open || !*connected {
            *line = LineBuffer::new();
            *reply = Reply::new();
        }
        *connected = open;
        if !open {
            let _ = serial.read(&mut [0u8; 64]);
            return;
        }

        if reply.sent == reply.len {
            *reply = Reply::new();
            // Bounded work; subsequent lines stay queued while sending this reply.
            for _ in 0..64 {
                let mut byte = [0];
                if !matches!(serial.read(&mut byte), Ok(1)) {
                    break;
                }
                let Some(command) = line.push(byte[0]) else {
                    continue;
                };
                let id = match command {
                    Some(Command::Get { id }) => id,
                    Some(Command::Set { id, x, y }) => {
                        let Some(config) = with_trims(tvc.config(), x, y) else {
                            let _ = writeln!(reply, "TVC1 {id} ERR range");
                            break;
                        };
                        tvc.set_config(config);
                        tvc.neutral();
                        id
                    }
                    None => {
                        let _ = writeln!(reply, "TVC1 0 ERR syntax");
                        break;
                    }
                };
                let config = tvc.config();
                let pulses = tvc.last_pulses();
                let _ = writeln!(
                    reply,
                    "TVC1 {id} OK {} {} {} {} {} {} {}",
                    config.x_trim_us,
                    config.y_trim_us,
                    pulses.x_us,
                    pulses.y_us,
                    config.neutral_pulse_us,
                    config.min_pulse_us,
                    config.max_pulse_us
                );
                break;
            }
        }
        if reply.sent < reply.len {
            if let Ok(count) = serial.write(&reply.bytes[reply.sent..reply.len]) {
                reply.sent += count;
            }
        }
        let _ = serial.flush();
    }
}
