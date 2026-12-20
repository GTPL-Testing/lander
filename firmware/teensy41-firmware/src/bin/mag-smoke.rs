#![no_std]
#![no_main]

use teensy4_panic as _;

#[rtic::app(device = teensy4_bsp, peripherals = true, dispatchers = [KPP])]
mod app {
    use imxrt_log as logging;
    use monoprop_teensy41_firmware::sensors::{
        AK09918_I2C_ADDRESS, Ak09918, Ak09918Config, Ak09918Error, Ak09918Rate, I2cBusClearOutcome,
        MonopropMagnetometerI2c, clear_ak09918_i2c_bus, monoprop_ak09918_i2c,
    };
    use rtic_monotonics::systick::fugit::ExtU32;
    use rtic_monotonics::systick::*;
    use teensy4_bsp as bsp;

    use bsp::board;

    const POLL_PERIOD_MS: u32 = 20;
    const NO_DATA_LIMIT: u32 = 100;
    type InitDelay = bsp::hal::timer::Blocking<bsp::hal::gpt::Gpt<1>, 1_000_000>;

    #[shared]
    struct Shared {}

    #[local]
    struct Local {
        poller: logging::Poller,
        magnetometer: Ak09918<MonopropMagnetometerI2c>,
        delay: InitDelay,
        gpio1: bsp::hal::gpio::Port<1>,
        led: board::Led,
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        let board::Resources {
            usb,
            pins,
            lpi2c1,
            mut gpt1,
            gpio1,
            mut gpio2,
            ..
        } = board::t41(cx.device);

        let poller = logging::log::usbd(usb, logging::Interrupts::Enabled).unwrap();
        let led = board::led(&mut gpio2, pins.p13);
        let i2c = monoprop_ak09918_i2c(lpi2c1, pins.p19, pins.p18);
        let sensor_config = Ak09918Config {
            rate: Ak09918Rate::Hz10,
        };
        let magnetometer = Ak09918::new(i2c, sensor_config);
        gpt1.set_clock_source(bsp::hal::gpt::ClockSource::PeripheralClock);
        let delay = bsp::hal::timer::Blocking::<_, 1_000_000>::from_gpt(gpt1);

        Systick::start(
            cx.core.SYST,
            board::ARM_FREQUENCY,
            rtic_monotonics::create_systick_token!(),
        );
        sample_magnetometer::spawn().unwrap();
        (
            Shared {},
            Local {
                poller,
                magnetometer,
                delay,
                gpio1,
                led,
            },
        )
    }

    #[task(local = [magnetometer, delay, gpio1, led])]
    async fn sample_magnetometer(cx: sample_magnetometer::Context) {
        let sample_magnetometer::LocalResources {
            magnetometer,
            delay,
            gpio1,
            led,
            ..
        } = cx.local;
        Systick::delay(2_000_u32.millis()).await;

        log::info!("mag-smoke start: AK09918C (bus recovery v3)");
        log::info!("USB serial logging enabled");
        log::info!("Sensor config: {:?}", magnetometer.config());
        log::info!("SCL=p19 SDA=p18 on LPI2C1 at 100kHz; pin-low timeout about 10ms");
        log::info!(
            "Expected I2C address=0x{:02X}, WIA1=0x48 WIA2=0x0C",
            AK09918_I2C_ADDRESS
        );
        log::info!("External pull-ups required; internal pull-ups disabled");
        log::info!(
            "Bus clear: 9 open-drain recovery clocks + STOP attempt; SCL wait <=1ms per edge"
        );
        log::info!(
            "Recovery never drives HIGH; valid external pull-ups and voltage translation required"
        );
        log::info!("Continuous 10Hz; uncalibrated sensor axes in uT; no heading/fusion yet");

        let mut initialized = false;
        let mut empty_polls = 0_u32;
        let mut sequence = 0_u32;
        loop {
            if !initialized {
                if !check_bus(magnetometer, gpio1, delay) {
                    Systick::delay(1_000_u32.millis()).await;
                    continue;
                }
                log::info!("Probing AK09918C at 0x{:02X}", AK09918_I2C_ADDRESS);
                match magnetometer.init(delay) {
                    Ok(id) => {
                        log::info!(
                            "AK09918C init ok: WIA1=0x{:02X} WIA2=0x{:02X}",
                            id[0],
                            id[1]
                        );
                        initialized = true;
                        empty_polls = 0;
                    }
                    Err(error) => {
                        log::warn!("AK09918C init failed: {:?}", error);
                        Systick::delay(1_000_u32.millis()).await;
                        continue;
                    }
                }
            }

            match magnetometer.sample() {
                Ok(Some(sample)) => {
                    sequence = sequence.wrapping_add(1);
                    empty_polls = 0;
                    led.toggle();
                    log::info!(
                        "sample={} raw={:?} mag_uT=[{:.2}, {:.2}, {:.2}] overrun={}",
                        sequence,
                        sample.raw,
                        sample.magnetic_field_ut[0],
                        sample.magnetic_field_ut[1],
                        sample.magnetic_field_ut[2],
                        sample.overrun,
                    );
                }
                Ok(None) => {
                    empty_polls += 1;
                    if empty_polls >= NO_DATA_LIMIT {
                        log::warn!("No fresh magnetic data for about 2s; reinitializing");
                        initialized = false;
                    }
                }
                Err(Ak09918Error::MagneticOverflow { status }) => {
                    empty_polls = 0;
                    log::warn!("Magnetic overflow ST2=0x{:02X}; discarded sample", status);
                }
                Err(error) => {
                    log::warn!("AK09918C sample failed: {:?}", error);
                    initialized = false;
                    Systick::delay(1_000_u32.millis()).await;
                }
            }

            Systick::delay(POLL_PERIOD_MS.millis()).await;
        }
    }

    fn check_bus(
        magnetometer: &mut Ak09918<MonopropMagnetometerI2c>,
        gpio1: &mut bsp::hal::gpio::Port<1>,
        delay: &mut InitDelay,
    ) -> bool {
        let (recovery, diagnostics) = clear_ak09918_i2c_bus(magnetometer.bus_mut(), gpio1, delay);
        log::info!(
            "Before recovery: SCL(p19)={} SDA(p18)={}",
            if recovery.initial_scl_high {
                "HIGH"
            } else {
                "LOW"
            },
            if recovery.initial_sda_high {
                "HIGH"
            } else {
                "LOW"
            },
        );
        log::info!(
            "Bus clear: {:?}; clocks={} stop_sent={}",
            recovery.outcome,
            recovery.pulses,
            recovery.stop_sent,
        );
        log::info!(
            "After recovery: SCL(p19)={} SDA(p18)={}",
            if diagnostics.scl_high { "HIGH" } else { "LOW" },
            if diagnostics.sda_high { "HIGH" } else { "LOW" },
        );
        log::info!(
            "LPI2C1 status: before={:?} after_reset={:?}",
            diagnostics.status_before,
            diagnostics.status_after,
        );
        match recovery.outcome {
            I2cBusClearOutcome::SclHeldLow => {
                log::warn!(
                    "Skipping probe: SCL did not remain HIGH; recovery timed out or clock was lost"
                );
                log::warn!(
                    "Check wiring/pull-ups/level shifting and fully power-cycle the sensor; retries cannot force SCL HIGH"
                );
                return false;
            }
            I2cBusClearOutcome::SdaHeldLow => {
                log::warn!(
                    "Skipping probe: SDA still LOW after 9 recovery clocks and STOP attempt"
                );
                log::warn!(
                    "Fully power-cycle sensor and Teensy; if unchanged check supply, pull-ups and level shifting"
                );
                return false;
            }
            I2cBusClearOutcome::AlreadyIdle | I2cBusClearOutcome::Cleared => {}
        }
        if !diagnostics.ready_to_probe() {
            log::warn!("Skipping probe: bus did not remain idle after restoring LPI2C1");
            return false;
        }
        true
    }

    // Keep serial enumeration/logging responsive during blocking bus operations.
    #[task(binds = USB_OTG1, priority = 2, local = [poller])]
    fn usb_interrupt(cx: usb_interrupt::Context) {
        cx.local.poller.poll();
    }
}
