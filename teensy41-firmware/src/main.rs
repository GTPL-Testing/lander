#![no_std]
#![no_main]

mod link;
mod runtime;
mod sensors;

use cortex_m_rt::entry;
use link::{CommandParser, encode_telemetry};
use panic_halt as _;
use runtime::Runtime;
use sensors::{NullSensors, SensorSuite};
use teensy4_bsp as bsp;

use bsp::board;

const LOOP_PERIOD_MS: u32 = 10;
const UART_BAUD: u32 = 115_200;

#[entry]
fn main() -> ! {
    let board::Resources {
        mut gpio2,
        pins,
        lpuart6,
        mut gpt1,
        ..
    } = board::t41(board::instances());

    let led = board::led(&mut gpio2, pins.p13);
    let mut uart = board::lpuart(lpuart6, pins.p1, pins.p0, UART_BAUD);

    gpt1.set_clock_source(bsp::hal::gpt::ClockSource::PeripheralClock);
    let mut delay = bsp::hal::timer::Blocking::<_, 1_000_000>::from_gpt(gpt1);

    let mut sensors = NullSensors::default();
    let mut runtime = Runtime::new();
    let mut parser = CommandParser::<128>::new();
    let mut now_s = 0.0_f32;
    let mut telemetry_sequence = 0_u32;

    loop {
        while let Ok(Some(byte)) = uart.try_read() {
            if let Some(command) = parser.ingest(byte) {
                runtime.apply_command(command);
            }
        }

        let sensor_data = sensors.read(now_s);
        let step = runtime.step(sensor_data);
        let telemetry = runtime.telemetry(telemetry_sequence, sensor_data, step.actuator_command);
        let mut packet = [0_u8; 192];

        if let Ok(packet_len) = encode_telemetry(&telemetry, &mut packet) {
            for &byte in &packet[..packet_len] {
                while !uart.try_write(byte) {}
            }
        }

        led.toggle();

        delay.block_ms(LOOP_PERIOD_MS);
        now_s += (LOOP_PERIOD_MS as f32) * 1.0e-3;
        telemetry_sequence = telemetry_sequence.wrapping_add(1);
    }
}
