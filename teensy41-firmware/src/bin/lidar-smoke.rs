#![no_std]
#![no_main]

use teensy4_panic as _;

#[rtic::app(device = teensy4_bsp, peripherals = true, dispatchers = [KPP])]
mod app {
    use imxrt_log as logging;
    use monoprop_teensy41_firmware::sensors::{
        MONOPROP_LIDAR_I2C_ADDRESS, VL53L1_EXPECTED_MODEL_ID, Vl53l1,
        monoprop_vl53l1_i2c_with_speed,
    };
    use rtic_monotonics::systick::fugit::ExtU32;
    use rtic_monotonics::systick::*;
    use teensy4_bsp as bsp;

    use bsp::board;
    use bsp::hal::ccm::clock_gate;
    use bsp::pins::{Config, Hysteresis, PullKeeper, configure};

    const SAMPLE_PERIOD_MS: u32 = 100;
    const I2C_PULLUP_CONFIG: Config = Config::zero()
        .set_hysteresis(Hysteresis::Enabled)
        .set_pull_keeper(Some(PullKeeper::Pullup22k));

    #[shared]
    struct Shared {}

    #[local]
    struct Local {
        poller: logging::Poller,
        lidar: Vl53l1<monoprop_teensy41_firmware::sensors::MonopropLidarI2c>,
        xshut: bsp::hal::gpio::Output<bsp::pins::common::P22>,
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        let board::Resources {
            usb,
            mut ccm,
            mut gpio1,
            mut pins,
            ..
        } = board::t41(cx.device);

        // The BSP omits LPI2C4 from board::Resources, so we acquire it directly for the lidar bus.
        clock_gate::lpi2c::<4>().set(&mut ccm, clock_gate::ON);
        let lpi2c4 = unsafe { bsp::ral::lpi2c::LPI2C4::instance() };
        let poller = logging::log::usbd(usb, logging::Interrupts::Enabled).unwrap();
        let xshut = gpio1.output(pins.p22);
        configure(&mut pins.p24, I2C_PULLUP_CONFIG);
        configure(&mut pins.p25, I2C_PULLUP_CONFIG);
        let i2c = monoprop_vl53l1_i2c_with_speed(
            lpi2c4,
            pins.p24,
            pins.p25,
            board::Lpi2cClockSpeed::KHz100,
        );
        let lidar = Vl53l1::new(i2c, MONOPROP_LIDAR_I2C_ADDRESS);

        Systick::start(
            cx.core.SYST,
            board::ARM_FREQUENCY,
            rtic_monotonics::create_systick_token!(),
        );

        log::info!("lidar-smoke start");
        log::info!("USB serial logging enabled");
        log::info!("Probing VL53L1CBV0FY-1 over I2C");
        log::info!("Using Teensy I2C pins: SCL=p24 SDA=p25 on LPI2C4");
        log::info!("Using conservative bring-up speed: 100kHz");
        log::info!("Enabled weak internal pull-ups on p24/p25 for diagnostics");
        log::info!("Driving XSHUT from p22 for this smoke test");
        log::info!("Waiting for USB enumeration before probing lidar");
        log::info!(
            "Expected address=0x{:02X} expected_model_id=0x{:02X}",
            MONOPROP_LIDAR_I2C_ADDRESS,
            VL53L1_EXPECTED_MODEL_ID
        );
        sample_lidar::spawn().unwrap();

        (
            Shared {},
            Local {
                poller,
                lidar,
                xshut,
            },
        )
    }

    #[task(local = [lidar, xshut])]
    async fn sample_lidar(cx: sample_lidar::Context) {
        let sample_lidar::LocalResources { lidar, xshut, .. } = cx.local;

        Systick::delay(750_u32.millis()).await;

        xshut.clear();
        spin_delay_ms(10);
        log::info!(
            "XSHUT low: output_set={} pad_high={}",
            xshut.is_set(),
            xshut.is_pad_high()
        );
        xshut.set();
        spin_delay_ms(10);
        log::info!(
            "XSHUT high: output_set={} pad_high={}",
            xshut.is_set(),
            xshut.is_pad_high()
        );

        log::info!("XSHUT pulsed low->high on p22");
        scan_i2c_bus(lidar);

        match lidar.init() {
            Ok(sample) => {
                log::info!(
                    "VL53L1 init ok: model_id=0x{:02X} boot_state=0x{:02X}",
                    sample.model_id,
                    sample.boot_state
                );
            }
            Err(error) => {
                log::warn!("VL53L1 init failed: {:?}", error);
            }
        }

        loop {
            match lidar.sample() {
                Ok(sample) => {
                    log::info!(
                        "ready={} model_id=0x{:02X} boot=0x{:02X} gpio=0x{:02X} distance_mm={:?} distance_m={:?}",
                        sample.data_ready,
                        sample.model_id,
                        sample.boot_state,
                        sample.gpio_status,
                        sample.raw_distance_mm,
                        sample.distance_m,
                    );
                }
                Err(error) => {
                    log::warn!("VL53L1 sample failed: {:?}", error);
                }
            }

            Systick::delay(SAMPLE_PERIOD_MS.millis()).await;
        }
    }

    #[task(binds = USB_OTG1, local = [poller])]
    fn usb_interrupt(cx: usb_interrupt::Context) {
        cx.local.poller.poll();
    }

    fn scan_i2c_bus<I2C, E>(lidar: &mut Vl53l1<I2C>)
    where
        I2C: embedded_hal::blocking::i2c::Write<Error = E>
            + embedded_hal::blocking::i2c::WriteRead<Error = E>,
    {
        let mut found_any = false;

        log::info!("Scanning I2C bus for ACKs on 0x08..0x77");
        for address in 0x08..=0x77 {
            if lidar.probe_address(address).is_ok() {
                found_any = true;
                if address == MONOPROP_LIDAR_I2C_ADDRESS {
                    log::info!("ACK at expected lidar address 0x{:02X}", address);
                } else {
                    log::warn!("ACK at unexpected I2C address 0x{:02X}", address);
                }
            }
        }

        if !found_any {
            log::warn!("No I2C devices ACKed on LPI2C4");
            log::warn!("Check lidar power, common ground, SDA/SCL wiring, pull-ups, and XSHUT");
        }
    }

    fn spin_delay_ms(ms: u32) {
        // This is only for smoke-test sequencing of XSHUT during bring-up.
        let iterations_per_ms = board::ARM_FREQUENCY / 8_000;
        for _ in 0..iterations_per_ms.saturating_mul(ms) {
            core::hint::spin_loop();
        }
    }
}
