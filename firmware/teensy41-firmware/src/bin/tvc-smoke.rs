#![no_std]
#![no_main]

use teensy4_panic as _;

#[rtic::app(device = teensy4_bsp, peripherals = true, dispatchers = [KPP])]
mod app {
    use imxrt_log as logging;
    use monoprop_teensy41_firmware::actuators::{
        ActuatorInterface, MONOPROP_TVC_X_PIN, MONOPROP_TVC_Y_PIN, MonopropTvcActuators,
        TvcAnglesDeg, monoprop_tvc_actuators,
    };
    use rtic_monotonics::systick::fugit::ExtU32;
    use rtic_monotonics::systick::*;
    use teensy4_bsp as bsp;

    use bsp::board;

    const HOLD_DELAY_MS: u32 = 1_500;
    const RAMP_STEP_MS: u32 = 20; // 50 Hz ramp step matching PWM frame
    const RAMP_RATE_DEG_PER_SEC: f32 = 10.0; // Smooth 10 deg/sec rate
    const START_ANGLE_DEG: f32 = -3.0;
    const MIN_SWEEP_DEG: f32 = -20.0;
    const MAX_SWEEP_DEG: f32 = 15.0;

    #[shared]
    struct Shared {}

    #[local]
    struct Local {
        poller: logging::Poller,
        tvc: MonopropTvcActuators,
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        let board::Resources {
            usb,
            pins,
            flexpwm1,
            ..
        } = board::t41(cx.device);

        let poller = logging::log::usbd(usb, logging::Interrupts::Enabled).unwrap();
        let mut tvc = monoprop_tvc_actuators(flexpwm1, pins.p8, pins.p7);

        Systick::start(
            cx.core.SYST,
            board::ARM_FREQUENCY,
            rtic_monotonics::create_systick_token!(),
        );

        tvc.init();

        let config = tvc.config();
        log::info!("tvc-smoke start");
        log::info!("USB serial logging enabled");
        log::info!("Probing dual Hitec D625MW TVC servos for thrust vector control");
        log::info!(
            "Using Teensy PWM pins: X=p{} Y=p{}",
            MONOPROP_TVC_X_PIN,
            MONOPROP_TVC_Y_PIN
        );
        log::info!("Configured on FLEXPWM1 submodule 3, 50Hz standard servo PWM");
        log::info!(
            "Servo configuration: neutral={}us min={}us max={}us max_angle=+/-{:.1}deg us_per_deg={:.1}",
            config.neutral_pulse_us,
            config.min_pulse_us,
            config.max_pulse_us,
            config.max_angle_deg,
            config.us_per_deg
        );
        log::info!(
            "TVC geometry (mm): gimbal arm={:.1}; X/bottom/p8 horn={:.1} rod={:.1}; Y/top/p7 horn={:.1} rod={:.1}",
            config.gimbal_arm_length_mm,
            config.x_servo_horn_length_mm,
            config.x_pushrod_length_mm,
            config.y_servo_horn_length_mm,
            config.y_pushrod_length_mm
        );
        log::info!(
            "Motion profile: smooth ramp at {:.1} deg/s, hold at endpoints {}ms",
            RAMP_RATE_DEG_PER_SEC,
            HOLD_DELAY_MS
        );
        log::info!(
            "Sequence: start at {:.1} deg, sweep {:.1} to {:.1} deg on X then Y",
            START_ANGLE_DEG,
            MIN_SWEEP_DEG,
            MAX_SWEEP_DEG
        );

        run_sequence::spawn().unwrap();

        (Shared {}, Local { poller, tvc })
    }

    fn abs_f32(v: f32) -> f32 {
        if v < 0.0 { -v } else { v }
    }

    fn max_f32(a: f32, b: f32) -> f32 {
        if a > b { a } else { b }
    }

    async fn ramp_to(tvc: &mut MonopropTvcActuators, target_x: f32, target_y: f32) {
        let current = tvc.last_angles();
        let dx = target_x - current.x_deg;
        let dy = target_y - current.y_deg;
        let max_delta = max_f32(abs_f32(dx), abs_f32(dy));

        if max_delta <= 0.01 {
            tvc.set_angles_deg(TvcAnglesDeg {
                x_deg: target_x,
                y_deg: target_y,
            });
            return;
        }

        let step_delta = RAMP_RATE_DEG_PER_SEC * (RAMP_STEP_MS as f32) / 1000.0;
        let steps = ((max_delta / step_delta) + 0.99) as u32;

        for step in 1..=steps {
            let frac = (step as f32) / (steps as f32);
            let interp_x = current.x_deg + dx * frac;
            let interp_y = current.y_deg + dy * frac;

            tvc.set_angles_deg(TvcAnglesDeg {
                x_deg: interp_x,
                y_deg: interp_y,
            });

            Systick::delay(RAMP_STEP_MS.millis()).await;
        }

        tvc.set_angles_deg(TvcAnglesDeg {
            x_deg: target_x,
            y_deg: target_y,
        });
    }

    #[task(local = [tvc])]
    async fn run_sequence(cx: run_sequence::Context) {
        let tvc = cx.local.tvc;

        loop {
            // Initial starting position hold (-3.0 deg)
            tvc.set_angles_deg(TvcAnglesDeg {
                x_deg: START_ANGLE_DEG,
                y_deg: START_ANGLE_DEG,
            });
            let pulses = tvc.last_pulses();
            let angles = tvc.last_angles();
            log::info!(
                "Starting position hold: X={:.1}deg ({}us), Y={:.1}deg ({}us) for {}ms",
                angles.x_deg,
                pulses.x_us,
                angles.y_deg,
                pulses.y_us,
                HOLD_DELAY_MS
            );
            Systick::delay(HOLD_DELAY_MS.millis()).await;

            // X Axis: START -> MAX -> MIN -> MAX -> MIN -> START
            log::info!(">>> [X-Axis] Ramping {:.1} -> {:.1} deg", START_ANGLE_DEG, MAX_SWEEP_DEG);
            ramp_to(tvc, MAX_SWEEP_DEG, START_ANGLE_DEG).await;
            let pulses = tvc.last_pulses();
            log::info!(">>> [X-Axis] Reached {:.1} deg (X={}us, Y={}us). Holding {}ms", MAX_SWEEP_DEG, pulses.x_us, pulses.y_us, HOLD_DELAY_MS);
            Systick::delay(HOLD_DELAY_MS.millis()).await;

            for sweep in 1..=2 {
                log::info!(">>> [X-Axis Sweep {}/2] Ramping {:.1} -> {:.1} deg", sweep, MAX_SWEEP_DEG, MIN_SWEEP_DEG);
                ramp_to(tvc, MIN_SWEEP_DEG, START_ANGLE_DEG).await;
                let pulses = tvc.last_pulses();
                log::info!(">>> [X-Axis Sweep {}/2] Reached {:.1} deg (X={}us, Y={}us). Holding {}ms", sweep, MIN_SWEEP_DEG, pulses.x_us, pulses.y_us, HOLD_DELAY_MS);
                Systick::delay(HOLD_DELAY_MS.millis()).await;

                log::info!(">>> [X-Axis Sweep {}/2] Ramping {:.1} -> {:.1} deg", sweep, MIN_SWEEP_DEG, MAX_SWEEP_DEG);
                ramp_to(tvc, MAX_SWEEP_DEG, START_ANGLE_DEG).await;
                let pulses = tvc.last_pulses();
                log::info!(">>> [X-Axis Sweep {}/2] Reached {:.1} deg (X={}us, Y={}us). Holding {}ms", sweep, MAX_SWEEP_DEG, pulses.x_us, pulses.y_us, HOLD_DELAY_MS);
                Systick::delay(HOLD_DELAY_MS.millis()).await;
            }

            log::info!(">>> [X-Axis] Returning to starting position {:.1} deg", START_ANGLE_DEG);
            ramp_to(tvc, START_ANGLE_DEG, START_ANGLE_DEG).await;
            let pulses = tvc.last_pulses();
            log::info!(">>> [X-Axis] At starting position {:.1} deg (X={}us, Y={}us). Holding {}ms", START_ANGLE_DEG, pulses.x_us, pulses.y_us, HOLD_DELAY_MS);
            Systick::delay(HOLD_DELAY_MS.millis()).await;

            // Intermediate pause before moving Y
            log::info!("--- Finished X-Axis test. Holding at starting position for {}ms before Y-Axis ---", HOLD_DELAY_MS);
            Systick::delay(HOLD_DELAY_MS.millis()).await;

            // Y Axis: START -> MAX -> MIN -> MAX -> MIN -> START (while X stays at START_ANGLE_DEG)
            log::info!(">>> [Y-Axis] Ramping {:.1} -> {:.1} deg", START_ANGLE_DEG, MAX_SWEEP_DEG);
            ramp_to(tvc, START_ANGLE_DEG, MAX_SWEEP_DEG).await;
            let pulses = tvc.last_pulses();
            log::info!(">>> [Y-Axis] Reached {:.1} deg (X={}us, Y={}us). Holding {}ms", MAX_SWEEP_DEG, pulses.x_us, pulses.y_us, HOLD_DELAY_MS);
            Systick::delay(HOLD_DELAY_MS.millis()).await;

            for sweep in 1..=2 {
                log::info!(">>> [Y-Axis Sweep {}/2] Ramping {:.1} -> {:.1} deg", sweep, MAX_SWEEP_DEG, MIN_SWEEP_DEG);
                ramp_to(tvc, START_ANGLE_DEG, MIN_SWEEP_DEG).await;
                let pulses = tvc.last_pulses();
                log::info!(">>> [Y-Axis Sweep {}/2] Reached {:.1} deg (X={}us, Y={}us). Holding {}ms", sweep, MIN_SWEEP_DEG, pulses.x_us, pulses.y_us, HOLD_DELAY_MS);
                Systick::delay(HOLD_DELAY_MS.millis()).await;

                log::info!(">>> [Y-Axis Sweep {}/2] Ramping {:.1} -> {:.1} deg", sweep, MIN_SWEEP_DEG, MAX_SWEEP_DEG);
                ramp_to(tvc, START_ANGLE_DEG, MAX_SWEEP_DEG).await;
                let pulses = tvc.last_pulses();
                log::info!(">>> [Y-Axis Sweep {}/2] Reached {:.1} deg (X={}us, Y={}us). Holding {}ms", sweep, MAX_SWEEP_DEG, pulses.x_us, pulses.y_us, HOLD_DELAY_MS);
                Systick::delay(HOLD_DELAY_MS.millis()).await;
            }

            log::info!(">>> [Y-Axis] Returning to starting position {:.1} deg", START_ANGLE_DEG);
            ramp_to(tvc, START_ANGLE_DEG, START_ANGLE_DEG).await;
            let pulses = tvc.last_pulses();
            log::info!(">>> [Y-Axis] At starting position {:.1} deg (X={}us, Y={}us). Holding {}ms", START_ANGLE_DEG, pulses.x_us, pulses.y_us, HOLD_DELAY_MS);
            Systick::delay(HOLD_DELAY_MS.millis()).await;

            log::info!("=== Completed full TVC sweep cycle. Restarting in {}ms ===", HOLD_DELAY_MS * 2);
            Systick::delay((HOLD_DELAY_MS * 2).millis()).await;
        }
    }

    #[task(binds = USB_OTG1, local = [poller])]
    fn usb_interrupt(cx: usb_interrupt::Context) {
        cx.local.poller.poll();
    }
}
