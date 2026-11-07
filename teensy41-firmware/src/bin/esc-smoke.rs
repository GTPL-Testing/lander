#![no_std]
#![no_main]

use teensy4_panic as _;

#[rtic::app(device = teensy4_bsp, peripherals = true, dispatchers = [KPP])]
mod app {
    use monoprop_common::{EscTestPhase, EscTestTelemetry, TextCommand};
    use monoprop_teensy41_firmware::{
        actuators::{
            ActuatorInterface, EscPairCommand, MonopropEscActuators, monoprop_esc_actuators,
        },
        config::{COMMAND_BUFFER_BYTES, UART_BAUD},
        esc_test::{EscTest, THROTTLE_STEPS},
        esc_usb::{ARM, EscUsb, STOP, UsbMailbox},
        esp32_uart::{Esp32Uart, RxEvent},
        link::{CommandParser, LinkCommand},
    };
    use rtic_monotonics::Monotonic;
    use rtic_monotonics::systick::fugit::ExtU32;
    use rtic_monotonics::systick::*;
    use teensy4_bsp::board;
    use teensy4_bsp::hal::usbd::{
        BusAdapter, EndpointMemory, EndpointState, Speed,
        gpt::{Instance::Gpt0, Mode},
    };
    use usb_device::{
        bus::UsbBusAllocator,
        device::{UsbDeviceBuilder, UsbVidPid},
    };
    use usbd_serial::SerialPort;

    #[shared]
    struct Shared {
        uart: Esp32Uart,
        usb_mailbox: UsbMailbox,
    }

    #[local]
    struct Local {
        console: EscUsb,
        escs: MonopropEscActuators,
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
            flexpwm4,
            flexio2,
            flexio3,
            mut ccm,
            ..
        } = board::t41(cx.device);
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
            .product("Monoprop ESC console")
            .device_class(usbd_serial::USB_CLASS_CDC)
            .max_packet_size_0(64)
            .build();
        let console = EscUsb::new(serial, device);
        let mut escs = monoprop_esc_actuators(flexpwm4, pins.p2, pins.p3);
        escs.init();
        let uart = Esp32Uart::new(flexio3, flexio2, pins.p22, pins.p20, &mut ccm, UART_BAUD);
        Systick::start(
            cx.core.SYST,
            board::ARM_FREQUENCY,
            rtic_monotonics::create_systick_token!(),
        );
        log::info!("esc-smoke v3: waiting at idle for ground Arm; left=p2 right=p3");
        log::info!("ESP UART: Teensy RX=p22 <- GPIO17; TX=p20 -> GPIO16; 115200 8N1");
        log::info!("Arm: 10s idle, then 2/5/10/15/20/25/30% PWM commands, 2s each, 3s rests; one shot");
        log::info!("Disarm/Abort/Kill latch idle until reset. No RPM/current/thrust measurement.");
        run::spawn().unwrap();
        (
            Shared {
                uart,
                usb_mailbox: UsbMailbox {
                    commands: 0,
                    status: None,
                },
            },
            Local { console, escs },
        )
    }

    #[task(shared = [uart, usb_mailbox], local = [escs])]
    async fn run(mut cx: run::Context) {
        let mut test = EscTest::default();
        let mut parser = CommandParser::<COMMAND_BUFFER_BYTES>::new();
        let mut sequence = 0_u32;
        let mut next_telemetry_ms = 0_u64;
        let mut next_log_ms = 0_u64;
        let mut tx = [0_u8; 128];
        let mut tx_len = 0;
        let mut tx_offset = 0;
        let mut tx_bytes_queued = 0_u32;
        let mut last_tick_ms = 0_u32;
        let mut now_ms = 0_u64;
        loop {
            let tick_ms = Systick::now().duration_since_epoch().to_millis();
            now_ms += tick_ms.wrapping_sub(last_tick_ms) as u64;
            last_tick_ms = tick_ms;
            let commands = cx
                .shared
                .usb_mailbox
                .lock(|mailbox| core::mem::take(&mut mailbox.commands));
            if commands & STOP != 0 {
                test.stop();
            } else if commands & ARM != 0 {
                test.start(now_ms);
            }
            // Bounded RX; parsing is outside the interrupt-protected UART lock.
            for _ in 0..128 {
                let event = cx.shared.uart.lock(|uart| uart.pop());
                match event {
                    Some(RxEvent::Gap) => parser.reset(),
                    Some(RxEvent::Byte(byte)) => {
                        if let Some(LinkCommand::Text(command)) = parser.ingest(byte) {
                            match command {
                                TextCommand::Arm => test.start(now_ms),
                                TextCommand::Disarm | TextCommand::Abort | TextCommand::Kill => {
                                    test.stop()
                                }
                                _ => (),
                            }
                        }
                    }
                    None => break,
                }
            }
            test.update(now_ms);
            cx.local
                .escs
                .set_normalized_pair(EscPairCommand::mirrored(test.throttle()));
            let pulses = cx.local.escs.last_pulses();
            if now_ms >= next_telemetry_ms && tx_offset == tx_len {
                next_telemetry_ms = now_ms + 100;
                let rx = cx.shared.uart.lock(|uart| uart.diagnostics());
                let status = EscTestTelemetry {
                    sequence,
                    uptime_ms: now_ms,
                    phase: test.phase,
                    step: test.step_number(),
                    steps_total: THROTTLE_STEPS.len() as u8,
                    phase_remaining_ms: test.remaining_ms(now_ms),
                    commanded_throttle_norm: test.throttle(),
                    left_pulse_us: pulses.left_us,
                    right_pulse_us: pulses.right_us,
                    stop_latched: test.phase == EscTestPhase::Stopped,
                    rx_bytes: rx.received_bytes,
                    rx_errors: rx.hardware_errors.wrapping_add(rx.buffer_overflows),
                    tx_bytes_queued,
                };
                cx.shared
                    .usb_mailbox
                    .lock(|mailbox| mailbox.status = Some(status));
                if let Ok(frame) = postcard::to_slice_cobs(&status, &mut tx) {
                    tx_len = frame.len();
                    tx_offset = 0;
                    sequence = sequence.wrapping_add(1);
                } else {
                    test.stop();
                    cx.local.escs.idle();
                    log::error!("ESC telemetry encoding failed; stopped");
                }
            }
            while tx_offset < tx_len {
                if !cx.shared.uart.lock(|uart| uart.try_write(tx[tx_offset])) {
                    break;
                }
                tx_offset += 1;
                tx_bytes_queued = tx_bytes_queued.wrapping_add(1);
            }
            if now_ms >= next_log_ms {
                next_log_ms = now_ms + 1000;
                log::info!(
                    "ESC phase={:?} step={} throttle={:.0}% pulses=[{},{}]us remaining={}ms tx_bytes={}",
                    test.phase,
                    test.step_number(),
                    test.throttle() * 100.0,
                    pulses.left_us,
                    pulses.right_us,
                    test.remaining_ms(now_ms),
                    tx_bytes_queued
                );
            }
            Systick::delay(10.millis()).await;
        }
    }

    #[task(binds = FLEXIO3, priority = 3, shared = [uart])]
    fn uart_interrupt(mut cx: uart_interrupt::Context) {
        cx.shared.uart.lock(|uart| uart.service_interrupt());
        cortex_m::asm::dsb();
    }

    #[task(binds = USB_OTG1, priority = 2, local = [console], shared = [usb_mailbox])]
    fn usb_interrupt(mut cx: usb_interrupt::Context) {
        cx.shared
            .usb_mailbox
            .lock(|mailbox| cx.local.console.poll(mailbox));
    }
}
