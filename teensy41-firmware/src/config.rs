use teensy4_bsp::board;

pub const MAIN_LOOP_PERIOD_MS: u32 = 10;
pub const UART_BAUD: u32 = 115_200;
pub const COMMAND_BUFFER_BYTES: usize = 256;
pub const TELEMETRY_BUFFER_BYTES: usize = 192;

#[allow(dead_code)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TelemetryFormat {
    Modern,
    Legacy,
}

// Verified against teensy4-bsp 0.5.2 and teensy4-pins 0.3.2:
// - pin 14 -> GPIO_AD_B1_02 -> LPUART2_TX
// - pin 15 -> GPIO_AD_B1_03 -> LPUART2_RX
// - pin 13 -> GPIO_B0_03 -> GPIO2_IO03 (on-board LED)
//
// We intentionally avoid p0 / p1 here because those pins are used by the BMI323 SPI bus:
// - p0 -> BMI323 CSB
// - p1 -> BMI323 SDO / Teensy MISO
pub type Esp32Uart = board::Lpuart2;

pub const TELEMETRY_FORMAT: TelemetryFormat = TelemetryFormat::Modern;
