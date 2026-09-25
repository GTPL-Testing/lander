#![no_std]
#![no_main]

use teensy4_panic as _;

#[rtic::app(device = teensy4_bsp, peripherals = true, dispatchers = [KPP])]
mod app {
    use imxrt_log as logging;
    use monoprop_teensy41_firmware::actuators::{
        ActuatorInterface, EscPulsePair, MONOPROP_ESC_LEFT_PIN, MONOPROP_ESC_RIGHT_PIN,
        MonopropEscActuators, monoprop_esc_actuators,
    };
    use rtic_monotonics::systick::fugit::ExtU32;
    use rtic_monotonics::systick::*;
    use teensy4_bsp as bsp;

    use bsp::board;

    const ARMING_DELAY_MS: u32 = 10_000;
    const STEP_DELAY_MS: u32 = 5_000;
    // 1200 is 20% thrust, gave us a pretty calm spin.
    const PULSE_SEQUENCE_US: [u16; 6] = [1_200, 1_200, 1_200, 1_200, 1_200, 1_200];

    #[shared]
    struct Shared {}

    #[local]
    struct Local {
        poller: logging::Poller,
        escs: MonopropEscActuators,
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        let board::Resources {
            usb,
            pins,
            flexpwm4,
            ..
        } = board::t41(cx.device);

        let poller = logging::log::usbd(usb, logging::Interrupts::Enabled).unwrap();
        let mut escs = monoprop_esc_actuators(flexpwm4, pins.p2, pins.p3);

        Systick::start(
            cx.core.SYST,
            board::ARM_FREQUENCY,
            rtic_monotonics::create_systick_token!(),
        );

        escs.init();

        let config = escs.config();
        log::info!("esc-smoke start");
        log::info!("USB serial logging enabled");
        log::info!("Probing dual PWM ESC output for the CRM2413 contra-rotating propulsor");
        log::info!(
            "Using Teensy PWM pins: left=p{} right=p{}",
            MONOPROP_ESC_LEFT_PIN,
            MONOPROP_ESC_RIGHT_PIN
        );
        log::info!("Configured on FLEXPWM4 submodule 2, 50Hz RC-style PWM");
        log::info!(
            "ESC pulses: idle={}us min={}us max={}us",
            config.idle_pulse_us,
            config.min_pulse_us,
            config.max_pulse_us
        );
        log::info!("Skywalker 50A V2 expects a receiver-style throttle pulse, so this test holds idle for arming then walks a near-threshold pulse sequence");
        log::info!("This is not exact RPM control. Without a tachometer or ESC telemetry, we can only command very small PWM steps near idle");
        log::info!("INTENTIONALLY TINY TEST PULSES (us): {:?}", PULSE_SEQUENCE_US);

        run_sequence::spawn().unwrap();

        (Shared {}, Local { poller, escs })
    }

    #[task(local = [escs])]
    async fn run_sequence(cx: run_sequence::Context) {
        let escs = cx.local.escs;

        loop {
            escs.idle();
            let pulses = escs.last_pulses();
            log::info!(
                "Arming hold: left={}us right={}us for {}ms",
                pulses.left_us,
                pulses.right_us,
                ARMING_DELAY_MS
            );
            Systick::delay(ARMING_DELAY_MS.millis()).await;

            for &pulse_us in &PULSE_SEQUENCE_US {
                escs.set_pulse_pair(EscPulsePair::mirrored(pulse_us));
                let pulses = escs.last_pulses();
                log::info!(
                    "Pulse command left={}us right={}us approx_norm=[{:.3},{:.3}] hold={}ms",
                    pulses.left_us,
                    pulses.right_us,
                    escs.last_pair().left_norm,
                    escs.last_pair().right_norm,
                    STEP_DELAY_MS
                );
                Systick::delay(STEP_DELAY_MS.millis()).await;
            }
        }
    }

    #[task(binds = USB_OTG1, local = [poller])]
    fn usb_interrupt(cx: usb_interrupt::Context) {
        cx.local.poller.poll();
    }
}
