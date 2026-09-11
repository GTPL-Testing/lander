#![no_std]
#![no_main]

mod flight;
mod link;
mod sensors;

use cortex_m_rt::entry;
use flight::FlightComputer;
use link::{CommandParser, encode_telemetry};
use monoprop_common::FlightMode;
use panic_halt as _;
use sensors::{GpsReceiver, ImuSensor, NullGps, NullImu};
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

    let mut led = board::led(&mut gpio2, pins.p13);
    let mut uart = board::lpuart(lpuart6, pins.p1, pins.p0, UART_BAUD);

    gpt1.set_clock_source(bsp::hal::gpt::ClockSource::PeripheralClock);
    let mut delay = bsp::hal::timer::Blocking::<_, 1_000_000>::from_gpt(gpt1);

    let mut imu = NullImu;
    let mut gps = NullGps::default();
    let mut computer = FlightComputer::new();
    let mut parser = CommandParser::<128>::new();
    let mut now_us = 0_u64;

    loop {
        while let Ok(Some(byte)) = uart.try_read() {
            if let Some(command) = parser.ingest(byte) {
                computer.apply_command(command);
            }
        }

        let imu_sample = imu.read(now_us);
        let gps_sample = gps.read(now_us);
        let nav = computer.update(imu_sample, gps_sample);
        let _control_inputs = computer.control_loop_inputs();

        let telemetry = computer.build_telemetry(imu_sample, gps_sample.is_some(), nav);
        let mut packet = [0_u8; 192];

        if let Ok(packet_len) = encode_telemetry(&telemetry, &mut packet) {
            for &byte in &packet[..packet_len] {
                while !uart.try_write(byte) {}
            }
        }

        if computer.mode() != FlightMode::Boot {
            led.toggle();
        }

        delay.block_ms(LOOP_PERIOD_MS);
        now_us = now_us.wrapping_add((LOOP_PERIOD_MS as u64) * 1_000);
    }
}
