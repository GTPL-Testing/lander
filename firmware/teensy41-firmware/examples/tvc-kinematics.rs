//! Host-only report using the actual flight actuator math. No serial I/O or motion.
use monoprop_teensy41_firmware::actuators::{TvcAnglesDeg, TvcServoConfig};

fn main() {
    let config = TvcServoConfig::default();
    println!(
        "gimbal_deg,x_horn_deg,y_horn_deg,x_pulse_us,y_pulse_us,x_absolute_trim_us,y_absolute_trim_us"
    );
    for angle in [
        -15.0, -10.0, -5.0, -2.0, -1.0, 0.0, 1.0, 2.0, 5.0, 10.0, 15.0,
    ] {
        // Report independent one-axis predictions, not a clipped diagonal demand.
        let x = TvcAnglesDeg {
            x_deg: angle,
            y_deg: 0.0,
        };
        let y = TvcAnglesDeg {
            x_deg: 0.0,
            y_deg: angle,
        };
        let horn_x = config.gimbal_deg_to_servo_deg(x).x_deg;
        let horn_y = config.gimbal_deg_to_servo_deg(y).y_deg;
        let pulse_x = config.gimbal_deg_to_pulses(x).x_us;
        let pulse_y = config.gimbal_deg_to_pulses(y).y_us;
        println!(
            "{angle:.1},{:.6},{:.6},{},{},{},{}",
            horn_x,
            horn_y,
            pulse_x,
            pulse_y,
            i32::from(pulse_x) - i32::from(config.neutral_pulse_us),
            i32::from(pulse_y) - i32::from(config.neutral_pulse_us)
        );
    }
}
