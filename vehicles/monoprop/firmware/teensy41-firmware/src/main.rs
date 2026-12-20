#![no_std]
#![no_main]

use core::cell::RefCell;
use core::sync::atomic::{AtomicPtr, Ordering};
use cortex_m::interrupt::{self, Mutex};
use cortex_m_rt::entry;
use imxrt_log as logging;
use monoprop_flight_core::{config::CONFIG, gps::GpsFix};
use monoprop_flight_core::{navigator::GpsUpdateDiagnostic, traits::Navigator};
use monoprop_teensy41_firmware::actuators::{ActuatorInterface, monoprop_actuators};
use monoprop_teensy41_firmware::config::{
    COMMAND_BUFFER_BYTES, MAIN_LOOP_PERIOD_MS, TELEMETRY_BUFFER_BYTES, TELEMETRY_DECIMATION,
    TELEMETRY_FORMAT, TelemetryFormat as ConfigTelemetryFormat, UART_BAUD,
};
use monoprop_teensy41_firmware::esp32_uart::{Esp32Uart, RX_BUFFER_BYTES, RxEvent};
use monoprop_teensy41_firmware::link::{CommandParser, TelemetryFormat, encode_telemetry};
use monoprop_teensy41_firmware::runtime::Runtime;
use monoprop_teensy41_firmware::sensors::{
    Bmi323, Bmi323Config, MonopropSensors, SensorSuite, Vl53l1, Vl53l1Config, monoprop_bmi323_spi,
    monoprop_vl53l1_i2c, recover_vl53l1_i2c,
};
use monoprop_teensy41_firmware::sensors::{
    board::{MonopropGpsUart, monoprop_m10_uart},
    gps::GpsStream,
    m10::POLL_NAV_PVT,
};
use monoprop_teensy41_firmware::safe_state::{
    SafePwmCounts, WATCHDOG_TIMEOUT_MS, Watchdog, arm_safe_outputs, force_safe_outputs,
};
use teensy4_bsp as bsp;

use bsp::board;
use bsp::hal::ccm::clock_gate;

const FRAME_PERIOD_US: u64 = (MAIN_LOOP_PERIOD_MS as u64) * 1_000;
// p22 is exclusively the ESP32 receiver with this harness. Enabling LiDAR
// requires moving its XSHUT line and implementing that separate pin assignment.
const _: () = assert!(
    !CONFIG.lidar_enabled,
    "p22 is ESP32 RX; move LiDAR XSHUT before enabling LiDAR"
);

/// Panic: mask interrupts, put the ESCs at idle and the TVC at trimmed
/// neutral by writing the PWM compare registers directly, then stop. The
/// main loop no longer feeds the watchdog, so WDOG1 resets the chip within
/// about a second and the firmware restarts in Standby. A panic before the
/// actuators are initialized leaves the (not yet driven) outputs alone.
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    // SAFETY: interrupts are masked and the main loop will never run again.
    unsafe { force_safe_outputs() };
    loop {
        cortex_m::asm::nop();
    }
}

static ESP32_UART: Mutex<RefCell<Option<Esp32Uart>>> = Mutex::new(RefCell::new(None));

#[unsafe(no_mangle)]
pub extern "C" fn FLEXIO3() {
    interrupt::free(|cs| {
        if let Some(uart) = ESP32_UART.borrow(cs).borrow_mut().as_mut() {
            uart.service_interrupt();
        }
    });
    cortex_m::asm::dsb();
}

struct GpsIo {
    uart: MonopropGpsUart,
    stream: GpsStream,
}
static GPS: Mutex<RefCell<Option<GpsIo>>> = Mutex::new(RefCell::new(None));
static USB_LOGGER: AtomicPtr<logging::Poller> = AtomicPtr::new(core::ptr::null_mut());

// These names match the BSP's device vector table (RAL exposes the interrupt
// enum, not a cortex-m-rt interrupt attribute macro).
#[unsafe(no_mangle)]
pub extern "C" fn USB_OTG1() {
    let poller = USB_LOGGER.load(Ordering::Acquire);
    if !poller.is_null() {
        // SAFETY: init publishes a static singleton before unmasking this IRQ.
        // This non-reentrant IRQ is its sole user after publication. GPS can
        // preempt USB; no global interrupt masking around USB transactions.
        unsafe {
            (*poller).poll();
        }
    }
    cortex_m::asm::dsb();
}

#[unsafe(no_mangle)]
pub extern "C" fn LPUART7() {
    interrupt::free(|cs| {
        if let Some(gps) = GPS.borrow(cs).borrow_mut().as_mut() {
            // Bounded ISR, integer parsing only. Any remaining RX data keeps
            // the interrupt asserted; EKF and coordinate transforms run in main.
            for _ in 0..128 {
                match gps.uart.try_read() {
                    Ok(Some(byte)) => {
                        // SAFETY: GPT2 is initialized before unmasking this IRQ.
                        // CNT is read-only; main owns and never reconfigures it.
                        let tick = unsafe {
                            bsp::ral::read_reg!(bsp::ral::gpt, &*bsp::ral::gpt::GPT2, CNT)
                        };
                        gps.stream.feed(byte, tick);
                    }
                    Ok(None) => break,
                    Err(_) => gps.stream.uart_error(),
                }
            }
        }
    });
    cortex_m::asm::dsb();
}

fn take_gps_fix(clock: &mut HardwareClock) -> Option<GpsFix> {
    interrupt::free(|cs| {
        let now_us = clock.now_us();
        GPS.borrow(cs)
            .borrow_mut()
            .as_mut()
            .and_then(|gps| gps.stream.take_fix(now_us, clock.last_count))
    })
}

fn log_gps_link(now_us: u64) {
    // Snapshot only while IRQs are masked; all formatting and floating point
    // validation happens after releasing the UART/parser shared resource.
    let snapshot = interrupt::free(|cs| {
        GPS.borrow(cs)
            .borrow()
            .as_ref()
            .map(|gps| (gps.stream.diagnostics(), gps.uart.diagnostics()))
    });
    let Some((d, hw)) = snapshot else {
        return;
    };
    log::info!(
        "GPS link bytes={} pvt={} nmea={} eligible={} invalid={} stale={} errors(uart,checksum,frame,oversize)={}/{}/{}/{}",
        d.parser.received_bytes,
        d.parser.nav_pvt_packets,
        d.parser.nmea_sentences,
        d.eligible_fixes,
        d.invalid_fixes,
        d.stale_fixes,
        d.uart_errors,
        d.parser.checksum_errors,
        d.parser.framing_errors,
        d.parser.oversized_packets
    );
    log::info!(
        "GPS hw STAT={:#x} FIFO={:#x} errors(overrun,data)={}/{} last_error_STAT={:#x} last_DATA_flags={:#x}",
        hw.raw_status,
        hw.raw_fifo,
        hw.overrun_errors,
        hw.data_errors,
        hw.last_error_status,
        hw.last_data_error_flags
    );
    if let Some((pvt, received_us)) = d.last_pvt {
        log::info!(
            "GPS fix age_ms={} tow_ms={} type={} fix_ok={} llh_valid={} sats={} quality_ok={} hAcc/vAcc_m=[{:.3},{:.3}] sAcc_mps={:.3}",
            now_us.saturating_sub(received_us) / 1000,
            pvt.time_of_week_ms,
            pvt.fix_type,
            pvt.fix_ok,
            !pvt.invalid_llh,
            pvt.satellites,
            pvt.navigation_fix(received_us).is_some(),
            pvt.horizontal_accuracy_mm as f32 * 0.001,
            pvt.vertical_accuracy_mm as f32 * 0.001,
            pvt.speed_accuracy_mm_s as f32 * 0.001
        );
        log::info!(
            "GPS raw velocity_NED_mps={:.3?} altitude_ellipsoid/MSL_m=[{:.3},{:.3}]",
            pvt.velocity_ned_mm_s.map(|v| v as f32 * 0.001),
            pvt.height_ellipsoid_mm as f32 * 0.001,
            pvt.height_msl_mm as f32 * 0.001
        );
    } else {
        log::info!("GPS fix: no NAV-PVT drained yet");
    }
}

fn log_gps_update(label: &str, diagnostic: Option<GpsUpdateDiagnostic>, now_us: u64) {
    if let Some(d) = diagnostic {
        log::info!(
            "GPS {} last_attempt_age_ms={} accepted={} measured={:.3?} innovation={:.3?} sigma={:.3?}",
            label,
            now_us.saturating_sub(d.t_us) / 1000,
            d.accepted,
            d.measurement.map(|v| v as f32),
            d.innovation.map(|v| v as f32),
            d.sigma.map(|v| v as f32)
        );
    } else {
        log::info!("GPS {}: no EKF update attempted yet", label);
    }
}

struct GpsPoll {
    start_us: u64,
    offset: usize,
}
impl GpsPoll {
    fn new() -> Self {
        Self {
            start_us: 0,
            offset: POLL_NAV_PVT.len(),
        }
    }
    fn service(&mut self, now_us: u64) {
        if now_us.saturating_sub(self.start_us) >= 200_000 {
            self.start_us = now_us;
            self.offset = 0;
        }
        if now_us.saturating_sub(self.start_us) > 100_000 {
            self.offset = POLL_NAV_PVT.len();
        }
        // At most eight writes; never wait while interrupts are masked.
        interrupt::free(|cs| {
            if let Some(gps) = GPS.borrow(cs).borrow_mut().as_mut() {
                while self.offset < POLL_NAV_PVT.len()
                    && gps.uart.try_write(POLL_NAV_PVT[self.offset])
                {
                    self.offset += 1;
                }
            }
        });
    }
}

struct HardwareClock {
    gpt: bsp::hal::gpt::Gpt<2>,
    last_count: u32,
    total_us: u64,
}

impl HardwareClock {
    fn new(mut gpt: bsp::hal::gpt::Gpt<2>) -> Self {
        gpt.disable();
        gpt.set_clock_source(bsp::hal::gpt::ClockSource::PeripheralClock);
        gpt.set_divider(board::PERCLK_FREQUENCY / 1_000_000);
        gpt.set_mode(bsp::hal::gpt::Mode::FreeRunning);
        gpt.enable();
        let last_count = gpt.count();
        Self {
            gpt,
            last_count,
            total_us: 0,
        }
    }

    #[inline]
    fn now_us(&mut self) -> u64 {
        let current = self.gpt.count();
        let delta = current.wrapping_sub(self.last_count);
        self.last_count = current;
        self.total_us = self.total_us.wrapping_add(delta as u64);
        self.total_us
    }
}

fn poll_uart_rx(
    parser: &mut CommandParser<COMMAND_BUFFER_BYTES>,
    runtime: &mut Runtime,
    clock: &mut HardwareClock,
) -> u32 {
    let mut decoded = 0;
    // Bound the work even under continuous RX. Only the queue pop masks IRQs;
    // parsing and flight command handling must not hold off the next RX byte.
    for _ in 0..RX_BUFFER_BYTES {
        let event = interrupt::free(|cs| {
            ESP32_UART
                .borrow(cs)
                .borrow_mut()
                .as_mut()
                .and_then(Esp32Uart::pop)
        });
        match event {
            Some(RxEvent::Gap) => parser.reset(),
            Some(RxEvent::Byte(byte)) => {
                if let Some(command) = parser.ingest(byte) {
                    decoded += 1;
                    runtime.handle_link_command(command, clock.now_us());
                }
            }
            None => break,
        }
    }
    decoded
}

// Queue only accepted bytes. FlexIO TX IRQs drain the queue during navigation;
// each critical section admits one byte without waiting for the wire.
fn poll_uart_tx(packet: &[u8], offset: &mut usize) -> u32 {
    let start = *offset;
    while *offset < packet.len() {
        let accepted = interrupt::free(|cs| {
            ESP32_UART
                .borrow(cs)
                .borrow_mut()
                .as_mut()
                .is_some_and(|uart| uart.try_write(packet[*offset]))
        });
        if !accepted {
            break;
        }
        *offset += 1;
    }
    (*offset - start) as u32
}

#[entry]
fn main() -> ! {
    let mut cpu = cortex_m::Peripherals::take().unwrap();
    let board::Resources {
        usb,
        mut gpio2,
        mut ccm,
        flexio2,
        flexio3,
        flexpwm1,
        flexpwm2,
        pins,
        lpuart7,
        lpspi3,
        gpt2,
        ..
    } = board::t41(board::instances());

    let poller = logging::log::usbd(usb, logging::Interrupts::Enabled).unwrap();
    let poller = cortex_m::singleton!(: logging::Poller = poller).unwrap();
    USB_LOGGER.store(poller, Ordering::Release);
    // SAFETY: each handler's resource is installed before unmasking it.
    // Lower numeric priority means GPS can preempt USB logging.
    unsafe {
        cpu.NVIC.set_priority(bsp::Interrupt::LPUART7, 64);
        cpu.NVIC.set_priority(bsp::Interrupt::USB_OTG1, 128);
        cortex_m::peripheral::NVIC::unmask(bsp::Interrupt::USB_OTG1);
    }

    // The BSP doesn't expose LPI2C4 in board::Resources, but the monoprop lidar is wired there.
    clock_gate::lpi2c::<4>().set(&mut ccm, clock_gate::ON);
    let lpi2c4 = unsafe { bsp::ral::lpi2c::LPI2C4::instance() };
    let led = board::led(&mut gpio2, pins.p13);
    // Header wiring: ESP32 TX (GPIO17) -> p22 RX; p20 TX -> ESP RX (GPIO16).
    let esp32_uart = Esp32Uart::new(flexio3, flexio2, pins.p22, pins.p20, &mut ccm, UART_BAUD);
    interrupt::free(|cs| *ESP32_UART.borrow(cs).borrow_mut() = Some(esp32_uart));
    // SAFETY: UART state is installed. FlexIO has single-byte buffers, so
    // service it ahead of USB; the existing GPS priority remains unchanged.
    unsafe {
        cpu.NVIC.set_priority(bsp::Interrupt::FLEXIO3, 32);
        cortex_m::peripheral::NVIC::unmask(bsp::Interrupt::FLEXIO3);
    }
    let imu_spi = monoprop_bmi323_spi(lpspi3, pins.p26, pins.p1, pins.p27, pins.p0);
    let lidar_i2c = monoprop_vl53l1_i2c(lpi2c4, pins.p24, pins.p25);

    let mut clock = HardwareClock::new(gpt2);
    if CONFIG.gps_enabled {
        let mut gps_uart = monoprop_m10_uart(lpuart7, pins.p29, pins.p28);
        gps_uart.enable_receive_interrupt();
        interrupt::free(|cs| {
            *GPS.borrow(cs).borrow_mut() = Some(GpsIo {
                uart: gps_uart,
                stream: GpsStream::new(),
            });
        });
        // SAFETY: shared UART/parser state and GPT2 exist before IRQ delivery.
        unsafe {
            cortex_m::peripheral::NVIC::unmask(bsp::Interrupt::LPUART7);
        }
    }
    let mut gps_poll = GpsPoll::new();

    let imu = Bmi323::new(imu_spi, Bmi323Config::default());
    let lidar = Vl53l1::new(lidar_i2c, Vl53l1Config::default());
    let mut sensors = MonopropSensors::from_drivers(imu, lidar);
    sensors.set_lidar_enabled(CONFIG.lidar_enabled);
    sensors.set_lidar_recovery(|bus| recover_vl53l1_i2c(bus, board::Lpi2cClockSpeed::KHz100));
    sensors.init();
    let mut actuators =
        monoprop_actuators(flexpwm2, pins.p36, pins.p37, flexpwm1, pins.p8, pins.p7);
    actuators.init();
    arm_safe_outputs(SafePwmCounts::flight_defaults());
    let mut runtime = Runtime::new();
    let mut parser = CommandParser::<COMMAND_BUFFER_BYTES>::new();
    let mut frame_count = 0_u32;
    log::info!(
        "Navigation launch gate: alignment + fresh IMU + GPS fused within {} ms (IMU-only allowed={}); GPS telemetry event cache <=100ms",
        CONFIG.gps_max_age_us / 1000,
        CONFIG.launch_allow_imu_only
    );
    let mut telemetry_sequence = 0_u32;
    let mut decoded_commands = 0_u32;
    let mut tx_bytes = 0_u32;
    let mut encode_errors = 0_u32;
    let mut tx_packet = [0_u8; TELEMETRY_BUFFER_BYTES];
    let mut tx_len = 0_usize;
    let mut tx_offset = 0_usize;
    let mut log_after_us = 0_u64;
    let mut max_work_us = 0_u64;
    let mut overruns = 0_u32;
    log::info!(
        "monoprop vehicle start: drift diagnostics v3 (pad ZUPT + averaged GPS origin); LiDAR enabled={} GPS enabled={}; motors gated by flight state",
        CONFIG.lidar_enabled,
        CONFIG.gps_enabled
    );
    log::info!(
        "GPS TX -> p28, GPS RX <- p29, 115200 baud; mag disabled; launch +X assumes true north"
    );
    log::info!(
        "ESP link build=rx22-tx20: RX=p22/FlexIO3 <- ESP TX/GPIO17, TX=p20/FlexIO3 -> ESP RX/GPIO16, 115200 8N1"
    );

    // SAFETY: WDOG1 and its clock gate are used nowhere else.
    let watchdog = unsafe { Watchdog::start(WATCHDOG_TIMEOUT_MS) };
    log::info!("WDOG1 armed: {} ms", WATCHDOG_TIMEOUT_MS);
    loop {
        watchdog.feed();
        let frame_start_us = clock.now_us();
        decoded_commands =
            decoded_commands.wrapping_add(poll_uart_rx(&mut parser, &mut runtime, &mut clock));

        // Drain a GPS fix before timestamping the new IMU/LiDAR acquisition so
        // its receipt timestamp can never lie in the future of this frame.
        let gps_fix = take_gps_fix(&mut clock);
        let mut sensor_data = sensors.read(clock.now_us());
        let step = runtime.step_with_gps(&mut sensor_data, gps_fix);
        actuators.apply(step.actuator_command);

        let should_send_telemetry = frame_count.is_multiple_of(TELEMETRY_DECIMATION.max(1));

        if should_send_telemetry
            && tx_offset == tx_len
            && let Some(telemetry) =
                runtime.telemetry(telemetry_sequence, sensor_data, step.actuator_command)
        {
            let mut packet = [0_u8; TELEMETRY_BUFFER_BYTES];

            if let Ok(packet_len) = encode_telemetry(
                &telemetry,
                match TELEMETRY_FORMAT {
                    ConfigTelemetryFormat::Modern => TelemetryFormat::Modern,
                    ConfigTelemetryFormat::Legacy => TelemetryFormat::Legacy,
                },
                &mut packet,
            ) {
                tx_packet[..packet_len].copy_from_slice(&packet[..packet_len]);
                tx_len = packet_len;
                tx_offset = 0;
                runtime.telemetry_queued();
                telemetry_sequence = telemetry_sequence.wrapping_add(1);
            } else {
                encode_errors = encode_errors.wrapping_add(1);
            }
        }

        tx_bytes = tx_bytes.wrapping_add(poll_uart_tx(&tx_packet[..tx_len], &mut tx_offset));
        gps_poll.service(clock.now_us());
        led.toggle();

        if clock.now_us() >= log_after_us {
            let now_us = clock.now_us();
            log_after_us = now_us + 1_000_000;
            let link = interrupt::free(|cs| {
                ESP32_UART.borrow(cs).borrow().as_ref().map(|uart| {
                    (
                        uart.diagnostics(),
                        uart.pin_high(),
                        uart.tx_loaded(),
                        uart.tx_pending(),
                    )
                })
            });
            if let Some((rx, pin_high, tx_loaded, tx_pending)) = link {
                log::info!(
                    "ESP link rx_pin=22 tx_pin=20 rx_high={} rx_bytes={} decoded_commands={} rx_errors={} rx_overflows={} tx_bytes={} tx_loaded={} tx_pending={} tx_frames_queued={} encode_errors={}",
                    pin_high,
                    rx.received_bytes,
                    decoded_commands,
                    rx.hardware_errors,
                    rx.buffer_overflows,
                    tx_bytes,
                    tx_loaded,
                    tx_pending,
                    telemetry_sequence,
                    encode_errors
                );
            }
            let nav = runtime.core().navigator();
            let status = nav.status();
            let diagnostic = nav.diagnostics();
            log::info!(
                "NAV t_ms={} phase={:?} aligned={} nav_ready={} gps_origin={} imu_age_ms={:?} imu_gaps={} loop_max_us={} overruns={}",
                now_us / 1000,
                step.phase,
                status.aligned,
                nav.is_ready(),
                status.gps_origin_set,
                status.last_imu_us.map(|t| now_us.saturating_sub(t) / 1000),
                status.imu_gaps,
                max_work_us,
                overruns
            );
            log::info!(
                "PAD stationary={} samples={} ZUPT accepted/rejected={}/{} noise_learned={}",
                status.stationary,
                status.stationary_samples,
                status.zupt_updates,
                status.zupt_rejected,
                status.noise_learned
            );
            if !status.gps_origin_set && CONFIG.gps_enabled {
                log::info!(
                    "GPS origin window fixes={}/{} span_ms={}/{}",
                    status.gps_origin_samples,
                    CONFIG.gps_origin_min_fixes,
                    status.gps_origin_span_us / 1000,
                    CONFIG.gps_origin_window_us / 1000
                );
            }
            if let Some(noise) = diagnostic.learned_noise {
                log::info!(
                    "IMU noise samples={} std_accel_mps2={:.4?} std_gyro_rps={:.5?} sigma_a/g=[{:.4},{:.5}]",
                    noise.samples,
                    noise.accel_std.map(|v| v as f32),
                    noise.gyro_std.map(|v| v as f32),
                    noise.sigma_a as f32,
                    noise.sigma_g as f32
                );
            }
            if let Some(f) = nav.esekf() {
                let (roll, pitch, _) = f.x.q.euler_angles();
                log::info!(
                    "EKF position_m=[{:.3},{:.3},{:.3}] velocity_mps=[{:.3},{:.3},{:.3}] tilt_deg(roll,pitch)=[{:.2},{:.2}]",
                    f.x.p.x as f32,
                    f.x.p.y as f32,
                    f.x.p.z as f32,
                    f.x.v.x as f32,
                    f.x.v.y as f32,
                    f.x.v.z as f32,
                    roll.to_degrees() as f32,
                    pitch.to_degrees() as f32
                );
                log::info!(
                    "EKF accel_nav_mps2={:.4?} bias_accel_mps2={:.4?} bias_gyro_rps={:.5?}",
                    diagnostic.acceleration_nav.map(|a| a.map(|v| v as f32)),
                    f.x.ab.map(|v| v as f32).as_slice(),
                    f.x.wb.map(|v| v as f32).as_slice()
                );
                let sigma = f.sigmas_f32();
                log::info!(
                    "EKF sigma position_m={:.3?} velocity_mps={:.3?}",
                    &sigma[..3],
                    &sigma[3..6]
                );
            } else {
                log::info!(
                    "EKF aligning: stationary IMU samples={}/{}; required pad ranges={}",
                    nav.status().alignment_samples,
                    CONFIG.align_window_samples,
                    if CONFIG.lidar_enabled && CONFIG.pad_imu_height_above_pad <= 0.0 {
                        CONFIG.pad_ground_samples
                    } else {
                        0
                    }
                );
            }
            if let Some(imu) = diagnostic.imu {
                log::info!(
                    "IMU body_accel_mps2={:.4?} norm_minus_g_mps2={:.4?} body_gyro_rps={:.5?}",
                    imu.accel.map(|v| v as f32),
                    diagnostic.accel_norm_minus_g.map(|v| v as f32),
                    imu.gyro.map(|v| v as f32)
                );
            }
            log_gps_link(clock.now_us());
            log::info!(
                "GPS fusion accepted(pos,vel)={}/{} rejected(pos,vel)={}/{} accepted_age_ms(pos,vel)={:?}/{:?}",
                status.gps_position_updates,
                status.gps_velocity_updates,
                status.gps_position_rejected,
                status.gps_velocity_rejected,
                status
                    .last_gps_fused_us
                    .map(|t| now_us.saturating_sub(t) / 1000),
                status
                    .last_gps_velocity_fused_us
                    .map(|t| now_us.saturating_sub(t) / 1000)
            );
            log_gps_update("position_m", diagnostic.gps_position, now_us);
            log_gps_update("velocity_mps", diagnostic.gps_velocity, now_us);
            max_work_us = 0;
        }

        let work_us = clock.now_us().saturating_sub(frame_start_us);
        max_work_us = max_work_us.max(work_us);
        if work_us >= FRAME_PERIOD_US {
            overruns = overruns.saturating_add(1);
        }

        while clock.now_us().saturating_sub(frame_start_us) < FRAME_PERIOD_US {
            watchdog.feed();
            tx_bytes = tx_bytes.wrapping_add(poll_uart_tx(&tx_packet[..tx_len], &mut tx_offset));
            decoded_commands =
                decoded_commands.wrapping_add(poll_uart_rx(&mut parser, &mut runtime, &mut clock));
            gps_poll.service(clock.now_us());
        }

        frame_count = frame_count.wrapping_add(1);
    }
}
