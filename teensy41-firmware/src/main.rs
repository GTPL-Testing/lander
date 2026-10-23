#![no_std]
#![no_main]

use cortex_m_rt::entry;
use monoprop_teensy41_firmware::actuators::{ActuatorInterface, monoprop_actuators};
use monoprop_teensy41_firmware::config::{
    COMMAND_BUFFER_BYTES, Esp32Uart, MAIN_LOOP_PERIOD_MS, TELEMETRY_BUFFER_BYTES,
    TELEMETRY_DECIMATION, TELEMETRY_FORMAT, TelemetryFormat as ConfigTelemetryFormat, UART_BAUD,
};
use monoprop_teensy41_firmware::link::{CommandParser, TelemetryFormat, encode_telemetry};
use monoprop_teensy41_firmware::runtime::Runtime;
use monoprop_teensy41_firmware::sensors::{
    Bmi323, Bmi323Config, MonopropSensors, SensorSuite, Vl53l1, Vl53l1Config, monoprop_bmi323_spi,
    monoprop_vl53l1_i2c, power_cycle_lidar_xshut, recover_vl53l1_i2c,
};
use panic_halt as _;
use teensy4_bsp as bsp;

use bsp::board;
use bsp::hal::ccm::clock_gate;

const FRAME_PERIOD_US: u64 = (MAIN_LOOP_PERIOD_MS as u64) * 1_000;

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

    #[inline]
    fn now_s(&mut self) -> f32 {
        (self.now_us() as f64 * 1.0e-6) as f32
    }
}

fn poll_uart_rx(
    uart: &mut Esp32Uart,
    parser: &mut CommandParser<COMMAND_BUFFER_BYTES>,
    runtime: &mut Runtime,
    clock: &mut HardwareClock,
) {
    while let Ok(Some(byte)) = uart.try_read() {
        if let Some(command) = parser.ingest(byte) {
            let now_s = clock.now_s();
            runtime.handle_link_command(command, now_s);
        }
    }
}

// Queue only the bytes accepted by the UART FIFO. Telemetry transmission must
// not delay the 100 Hz sensor/navigation tick for a whole modern frame.
fn poll_uart_tx(uart: &mut Esp32Uart, packet: &[u8], offset: &mut usize) {
    while *offset < packet.len() && uart.try_write(packet[*offset]) {
        *offset += 1;
    }
}

#[entry]
fn main() -> ! {
    let board::Resources {
        mut gpio1,
        mut gpio2,
        mut ccm,
        flexpwm1,
        flexpwm4,
        pins,
        lpuart2,
        lpspi3,
        gpt2,
        ..
    } = board::t41(board::instances());

    // The BSP doesn't expose LPI2C4 in board::Resources, but the monoprop lidar is wired there.
    clock_gate::lpi2c::<4>().set(&mut ccm, clock_gate::ON);
    let lpi2c4 = unsafe { bsp::ral::lpi2c::LPI2C4::instance() };
    let led = board::led(&mut gpio2, pins.p13);
    let mut lidar_xshut = gpio1.output(pins.p22);
    power_cycle_lidar_xshut(&mut lidar_xshut);

    let mut uart: Esp32Uart = board::lpuart(lpuart2, pins.p14, pins.p15, UART_BAUD);
    let imu_spi = monoprop_bmi323_spi(lpspi3, pins.p26, pins.p1, pins.p27, pins.p0);
    let lidar_i2c = monoprop_vl53l1_i2c(lpi2c4, pins.p24, pins.p25);

    let mut clock = HardwareClock::new(gpt2);

    let imu = Bmi323::new(imu_spi, Bmi323Config::default());
    let lidar = Vl53l1::new(lidar_i2c, Vl53l1Config::default());
    let mut sensors = MonopropSensors::from_drivers(imu, lidar);
    sensors.set_lidar_recovery(|bus| recover_vl53l1_i2c(bus, board::Lpi2cClockSpeed::KHz100));
    sensors.init();
    let mut actuators = monoprop_actuators(flexpwm4, pins.p2, pins.p3, flexpwm1, pins.p8, pins.p7);
    actuators.init();
    let mut runtime = Runtime::new();
    let mut parser = CommandParser::<COMMAND_BUFFER_BYTES>::new();
    let mut frame_count = 0_u32;
    let mut telemetry_sequence = 0_u32;
    let mut tx_packet = [0_u8; TELEMETRY_BUFFER_BYTES];
    let mut tx_len = 0_usize;
    let mut tx_offset = 0_usize;

    loop {
        let frame_start_us = clock.now_us();
        poll_uart_rx(&mut uart, &mut parser, &mut runtime, &mut clock);

        let sensor_data = sensors.read(clock.now_us());
        let step = runtime.step(sensor_data);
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
                telemetry_sequence = telemetry_sequence.wrapping_add(1);
            }
        }

        poll_uart_tx(&mut uart, &tx_packet[..tx_len], &mut tx_offset);
        led.toggle();

        while clock.now_us().saturating_sub(frame_start_us) < FRAME_PERIOD_US {
            poll_uart_tx(&mut uart, &tx_packet[..tx_len], &mut tx_offset);
            poll_uart_rx(&mut uart, &mut parser, &mut runtime, &mut clock);
        }

        frame_count = frame_count.wrapping_add(1);
    }
}
