use monoprop_common::MAX_TVC_GIMBAL_DEG;

pub const MAIN_LOOP_PERIOD_MS: u32 =
    (1000.0 / monoprop_flight_core::config::CONFIG.imu_rate_hz) as u32;
/// Send 1 COBS-framed telemetry packet (`0x00` delimiter) every 2 control frames (50 Hz = 20 ms period).
pub const TELEMETRY_DECIMATION: u32 = (monoprop_flight_core::config::CONFIG.telemetry_period_us
    / (MAIN_LOOP_PERIOD_MS as u64 * 1000)) as u32;
pub const UART_BAUD: u32 = 115_200;
pub const COMMAND_BUFFER_BYTES: usize = 256;
pub const TELEMETRY_BUFFER_BYTES: usize = 192;
pub const ESC_LEFT_PWM_PIN: u8 = 2;
pub const ESC_RIGHT_PWM_PIN: u8 = 3;
pub const TVC_X_PWM_PIN: u8 = 8;
pub const TVC_Y_PWM_PIN: u8 = 7;

// ============================================================================
// MONOPROP TVC INVERSE KINEMATICS & SERVO CALIBRATION CONSTANTS
// Update these values to match the physical CAD/hardware measurements of the
// Monoprop 2-axis TVC gimbal and Hitec D625MW servo linkage.
// ============================================================================

/// Radial moment arm (mm) from the TVC gimbal pivot axis to the pushrod ball-link on the gimbal ring.
pub const TVC_GIMBAL_ARM_LENGTH_MM: f32 = 42.8;

/// Top servo: output shaft center to the active horn ball-joint center (mm).
pub const TOP_TVC_SERVO_HORN_LENGTH_MM: f32 = 43.1;
/// Bottom servo: output shaft center to the active horn ball-joint center (mm).
pub const BOTTOM_TVC_SERVO_HORN_LENGTH_MM: f32 = 55.2;

/// Bottom pushrod: ball-joint center-to-center length (mm).
/// Set to `0.0` to use the parallel-pushrod approximation for this servo.
pub const BOTTOM_TVC_PUSHROD_LENGTH_MM: f32 = 55.8;
/// Top pushrod: ball-joint center-to-center length (mm).
/// Set to `0.0` to use the parallel-pushrod approximation for this servo.
pub const TOP_TVC_PUSHROD_LENGTH_MM: f32 = 73.1;

// Physical wiring: top servo (longer pushrod) = Y / pin 7; bottom servo = X / pin 8.
// Both linkage solves assume parallel horn/gimbal arms and a perpendicular pushrod at neutral.
// These lengths describe that layout; arbitrary servo mounting offsets need additional geometry.
pub const TVC_X_SERVO_HORN_LENGTH_MM: f32 = BOTTOM_TVC_SERVO_HORN_LENGTH_MM;
pub const TVC_X_PUSHROD_LENGTH_MM: f32 = BOTTOM_TVC_PUSHROD_LENGTH_MM;
pub const TVC_Y_SERVO_HORN_LENGTH_MM: f32 = TOP_TVC_SERVO_HORN_LENGTH_MM;
pub const TVC_Y_PUSHROD_LENGTH_MM: f32 = TOP_TVC_PUSHROD_LENGTH_MM;

/// Maximum polar radius (deg) of the X/Y gimbal command about calibrated zero.
/// Enforces sqrt(x_deg^2 + y_deg^2) <= 15, before linkage conversion and trims.
pub const TVC_MAX_GIMBAL_ANGLE_DEG: f32 = MAX_TVC_GIMBAL_DEG;

/// Maximum mechanical servo horn rotation (deg) from neutral before clamping (`+/- 60 deg`).
pub const TVC_MAX_SERVO_HORN_DEG: f32 = 60.0;

/// Servo PWM frame rate in Hz (`50` Hz standard for Hitec D625MW).
pub const TVC_SERVO_FRAME_HZ: u32 = 50;

/// Servo PWM pulse width (us) corresponding to `0.0 deg` servo horn angle.
pub const TVC_SERVO_NEUTRAL_PULSE_US: u16 = 1_500;

/// Minimum safe servo PWM pulse width (us).
pub const TVC_SERVO_MIN_PULSE_US: u16 = 900;

/// Maximum safe servo PWM pulse width (us).
pub const TVC_SERVO_MAX_PULSE_US: u16 = 2_100;

/// Servo PWM sensitivity in microseconds per degree of **servo horn** rotation
/// (e.g. `10.0` us/deg maps `+/- 60 deg` horn travel to `1500 +/- 600 us` = `900..2100 us`).
/// Hitec D625MW factory setting, confirmed unchanged on this vehicle.
/// Zero trim calibrates the offset, not this gain or the linkage geometry.
/// See docs/tvc-kinematics.md for model assumptions and physical validation.
pub const TVC_SERVO_US_PER_DEG: f32 = 10.0;

/// Invert X-axis (pitch/theta, pin 8) servo direction if positive angle tilts the wrong way.
pub const TVC_X_INVERTED: bool = false;

/// Invert Y-axis (roll/phi, pin 7) servo direction if positive angle tilts the wrong way.
pub const TVC_Y_INVERTED: bool = false;

/// X-axis neutral mechanical sub-trim offset in microseconds (added to `TVC_SERVO_NEUTRAL_PULSE_US`).
/// Copy the latest values from `tvc-trim.txt` after running `tools/tvc_tune.py`.
/// Shared by TVC tuning, smoke tests, and the full flight actuator driver.
pub const TVC_X_TRIM_US: i16 = -34;

/// Y-axis neutral mechanical sub-trim offset in microseconds (added to `TVC_SERVO_NEUTRAL_PULSE_US`).
pub const TVC_Y_TRIM_US: i16 = -50;

#[allow(dead_code)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TelemetryFormat {
    Modern,
    Legacy,
}

// Verified against teensy4-bsp 0.5.2 and teensy4-pins 0.3.2:
// - pin 20 -> GPIO_AD_B1_10 -> FlexIO3_D10 (TX to ESP32 header RX / GPIO16)
// - pin 22 -> GPIO_AD_B1_08 -> FlexIO3_D8 (RX from ESP32 header TX / GPIO17)
// - pin 21 is unused; LPUART8 is not enabled for this harness.
// - pin 13 -> GPIO_B0_03 -> GPIO2_IO03 (on-board LED)
//
// We intentionally avoid p0 / p1 here because those pins are used by the BMI323 SPI bus:
// - p0 -> BMI323 CSB
// - p1 -> BMI323 SDO / Teensy MISO
//
// Flight and ESC test share FLEXPWM2 submodule 3 with identical pulse timing:
// - p36 -> FLEXPWM2_PWMA03 -> lower ESC PWM input
// - p37 -> FLEXPWM2_PWMB03 -> upper ESC PWM input
// Modern telemetry exposes phase, real sensor inputs, navigation and applied outputs to ground.
pub const TELEMETRY_FORMAT: TelemetryFormat = TelemetryFormat::Modern;
