#![no_std]
#![no_main]

use cortex_m_rt::entry;
use monoprop_teensy41_firmware::actuators::{ActuatorInterface, monoprop_esc_actuators};
use monoprop_teensy41_firmware::config::{
    COMMAND_BUFFER_BYTES, Esp32Uart, MAIN_LOOP_PERIOD_MS, TELEMETRY_BUFFER_BYTES, TELEMETRY_FORMAT,
    TelemetryFormat as ConfigTelemetryFormat, UART_BAUD,
};
use monoprop_teensy41_firmware::link::{CommandParser, TelemetryFormat, encode_telemetry};
use monoprop_teensy41_firmware::runtime::Runtime;
use monoprop_teensy41_firmware::sensors::{
    Bmi323, Bmi323Config, MonopropSensors, SensorSuite, Vl53l1, Vl53l1Config, monoprop_bmi323_spi,
    monoprop_vl53l1_i2c,
};
use panic_halt as _;
use teensy4_bsp as bsp;

use bsp::board;
use bsp::hal::ccm::clock_gate;

#[entry]
fn main() -> ! {
    let board::Resources {
        mut gpio2,
        mut ccm,
        flexpwm4,
        pins,
        lpuart2,
        lpspi3,
        mut gpt1,
        ..
    } = board::t41(board::instances());

    // The BSP doesn't expose LPI2C4 in board::Resources, but the monoprop lidar is wired there.
    clock_gate::lpi2c::<4>().set(&mut ccm, clock_gate::ON);
    let lpi2c4 = unsafe { bsp::ral::lpi2c::LPI2C4::instance() };
    let led = board::led(&mut gpio2, pins.p13);
    let mut uart: Esp32Uart = board::lpuart(lpuart2, pins.p14, pins.p15, UART_BAUD);
    let imu_spi = monoprop_bmi323_spi(lpspi3, pins.p26, pins.p1, pins.p27, pins.p0);
    let lidar_i2c = monoprop_vl53l1_i2c(lpi2c4, pins.p24, pins.p25);

    gpt1.set_clock_source(bsp::hal::gpt::ClockSource::PeripheralClock);
    let mut delay = bsp::hal::timer::Blocking::<_, 1_000_000>::from_gpt(gpt1);

    let imu = Bmi323::new(imu_spi, Bmi323Config::default());
    let lidar = Vl53l1::new(lidar_i2c, Vl53l1Config::default());
    let mut sensors = MonopropSensors::from_drivers(imu, lidar);
    sensors.init();
    let mut actuators = monoprop_esc_actuators(flexpwm4, pins.p2, pins.p3);
    actuators.init();
    let mut runtime = Runtime::new();
    let mut parser = CommandParser::<COMMAND_BUFFER_BYTES>::new();
    let mut now_s = 0.0_f32;
    let mut telemetry_sequence = 0_u32;

    loop {
        while let Ok(Some(byte)) = uart.try_read() {
            if let Some(command) = parser.ingest(byte) {
                runtime.handle_link_command(command, now_s);
            }
        }

        let sensor_data = sensors.read(now_s);
        let step = runtime.step(sensor_data);
        actuators.apply(step.actuator_command);
        let telemetry = runtime.telemetry(telemetry_sequence, sensor_data, step.actuator_command);
        let mut packet = [0_u8; TELEMETRY_BUFFER_BYTES];

        if let Ok(packet_len) = encode_telemetry(
            &telemetry,
            match TELEMETRY_FORMAT {
                ConfigTelemetryFormat::Modern => TelemetryFormat::Modern,
                ConfigTelemetryFormat::Legacy => TelemetryFormat::Legacy,
            },
            &mut packet,
        ) {
            for &byte in &packet[..packet_len] {
                while !uart.try_write(byte) {}
            }
        }

        led.toggle();

        delay.block_ms(MAIN_LOOP_PERIOD_MS);
        now_s += (MAIN_LOOP_PERIOD_MS as f32) * 1.0e-3;
        telemetry_sequence = telemetry_sequence.wrapping_add(1);
    }
}
