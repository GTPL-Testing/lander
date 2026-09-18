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
    use bsp::pins::{Config, DriveStrength, Hysteresis, OpenDrain, PullKeeper, SlewRate, configure};

    const SAMPLE_PERIOD_MS: u32 = 100;
    const I2C_PULLUP_CONFIG: Config = Config::modify()
        .set_hysteresis(Hysteresis::Enabled)
        .set_pull_keeper(Some(PullKeeper::Pullup22k))
        .set_drive_strength(DriveStrength::R0_6)
        .set_open_drain(OpenDrain::Enabled)
        .set_slew_rate(SlewRate::Fast);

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
        bsp::ral::write_reg!(bsp::ral::lpi2c, lpi2c4, MCFGR3, PINLOW: 1000);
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

        let mut tick: u32 = 0;
        let mut active_address: Option<u8> = None;

        loop {
            tick = tick.wrapping_add(1);

            if active_address.is_none() {
                xshut.clear();
                spin_delay_ms(20);
                xshut.set();
                spin_delay_ms(50);

                let msr = unsafe { bsp::ral::read_reg!(bsp::ral::lpi2c, bsp::ral::lpi2c::LPI2C4::instance(), MSR) };
                log::info!(
                    "[#{tick}] Probing default address 0x29... (MSR=0x{:08X} BBF={}, MBF={})",
                    msr,
                    (msr >> 25) & 1,
                    (msr >> 24) & 1
                );

                match lidar.probe_address(MONOPROP_LIDAR_I2C_ADDRESS) {
                    Ok(()) => {
                        log::info!("[FOUND] Sensor responded at default address 0x29!");
                        active_address = Some(MONOPROP_LIDAR_I2C_ADDRESS);
                    }
                    Err(_) => {
                        log::info!("Default address 0x29 did not respond. Scanning all 7-bit addresses 0x08..=0x77...");
                        reset_lpi2c4();

                        let mut found_count = 0;
                        for addr in 0x08..=0x77 {
                            if addr % 16 == 0 {
                                log::info!("[SCAN] Scanning chunk 0x{:02X}..0x{:02X}...", addr, (addr + 15).min(0x77));
                            }
                            match lidar.probe_address(addr) {
                                Ok(()) => {
                                    log::info!(
                                        "[SCAN] >>> Responding device FOUND at 7-bit addr 0x{:02X} (8-bit: 0x{:02X})! <<<",
                                        addr,
                                        addr << 1
                                    );
                                    found_count += 1;
                                    if active_address.is_none() {
                                        active_address = Some(addr);
                                    }
                                }
                                Err(_) => {
                                    reset_lpi2c4();
                                }
                            }
                        }

                        if found_count == 0 {
                            log::warn!(
                                "[#{tick}] Scan complete: No I2C devices responded across 0x08..=0x77. Retrying in 1.5s..."
                            );
                            Systick::delay(1500_u32.millis()).await;
                            continue;
                        } else {
                            log::info!("[#{tick}] Scan complete: found {found_count} device(s).");
                        }
                    }
                }

                if let Some(addr) = active_address {
                    log::info!("Connecting VL53L1 driver to detected address 0x{:02X}...", addr);
                    lidar.set_address(addr);
                    match lidar.init() {
                        Ok(sample) => {
                            log::info!(
                                "VL53L1 init OK: model_id=0x{:02X} boot_state=0x{:02X}",
                                sample.model_id,
                                sample.boot_state
                            );
                        }
                        Err(error) => {
                            log::warn!("VL53L1 init failed: {:?}", error);
                            active_address = None;
                        }
                    }
                }
            } else {
                match lidar.sample() {
                    Ok(sample) => {
                        log::info!(
                            "[#{tick}] ready={} status={} model=0x{:02X} boot=0x{:02X} gpio=0x{:02X} dist_mm={:?} dist_m={:?}",
                            sample.data_ready,
                            sample.status,
                            sample.model_id,
                            sample.boot_state,
                            sample.gpio_status,
                            sample.raw_distance_mm,
                            sample.distance_m,
                        );
                    }
                    Err(error) => {
                        log::warn!("[#{tick}] VL53L1 sample failed: {:?}. Will re-scan.", error);
                        active_address = None;
                        reset_lpi2c4();
                    }
                }
            }

            Systick::delay(SAMPLE_PERIOD_MS.millis()).await;
        }
    }

    fn reset_lpi2c4() {
        unsafe {
            let lpi2c = bsp::ral::lpi2c::LPI2C4::instance();
            let mccr0 = bsp::ral::read_reg!(bsp::ral::lpi2c, lpi2c, MCCR0);
            let mcfgr1 = bsp::ral::read_reg!(bsp::ral::lpi2c, lpi2c, MCFGR1);

            // Software reset the controller
            bsp::ral::modify_reg!(bsp::ral::lpi2c, lpi2c, MCR, RST: 1);
            bsp::ral::modify_reg!(bsp::ral::lpi2c, lpi2c, MCR, RST: 0);

            // Restore timing and config registers
            bsp::ral::write_reg!(bsp::ral::lpi2c, lpi2c, MCCR0, mccr0);
            bsp::ral::write_reg!(bsp::ral::lpi2c, lpi2c, MCFGR1, mcfgr1);
            bsp::ral::write_reg!(bsp::ral::lpi2c, lpi2c, MCFGR3, PINLOW: 1000);

            // Clear any lingering status flags
            bsp::ral::write_reg!(bsp::ral::lpi2c, lpi2c, MSR, 0x0000_7F00);

            // Re-enable master
            bsp::ral::modify_reg!(bsp::ral::lpi2c, lpi2c, MCR, MEN: 1);
        }
    }


    #[task(binds = USB_OTG1, local = [poller])]
    fn usb_interrupt(cx: usb_interrupt::Context) {
        cx.local.poller.poll();
    }

    fn spin_delay_ms(ms: u32) {
        // This is only for smoke-test sequencing of XSHUT during bring-up.
        let iterations_per_ms = board::ARM_FREQUENCY / 8_000;
        for _ in 0..iterations_per_ms.saturating_mul(ms) {
            core::hint::spin_loop();
        }
    }
}

