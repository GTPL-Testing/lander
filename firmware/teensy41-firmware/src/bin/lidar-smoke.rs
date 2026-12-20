#![no_std]
#![no_main]

use teensy4_panic as _;

#[rtic::app(device = teensy4_bsp, peripherals = true, dispatchers = [KPP])]
mod app {
    use imxrt_log as logging;
    use monoprop_teensy41_firmware::sensors::{
        MONOPROP_LIDAR_I2C_ADDRESS, MonopropLidarI2c, Vl53l1, Vl53l1Config, Vl53l1Error,
        monoprop_vl53l1_i2c_with_speed, recover_vl53l1_i2c,
    };
    use rtic_monotonics::systick::fugit::ExtU32;
    use rtic_monotonics::systick::*;
    use teensy4_bsp as bsp;

    use bsp::board;
    use bsp::hal::ccm::clock_gate;

    const POLL_PERIOD_MS: u32 = 100;
    const RETRY_DELAY_MS: u32 = 1_500;
    const I2C_SPEED: board::Lpi2cClockSpeed = board::Lpi2cClockSpeed::KHz100;

    #[shared]
    struct Shared {}

    #[local]
    struct Local {
        poller: logging::Poller,
        lidar: Vl53l1<MonopropLidarI2c>,
        xshut: bsp::hal::gpio::Output<bsp::pins::common::P22>,
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        let board::Resources {
            usb,
            mut ccm,
            mut gpio1,
            pins,
            ..
        } = board::t41(cx.device);
        // BSP Resources omits LPI2C4. This is its sole owner in this binary.
        clock_gate::lpi2c::<4>().set(&mut ccm, clock_gate::ON);
        let lpi2c4 = unsafe { bsp::ral::lpi2c::LPI2C4::instance() };
        let poller = logging::log::usbd(usb, logging::Interrupts::Enabled).unwrap();
        let xshut = gpio1.output(pins.p22);
        let i2c = monoprop_vl53l1_i2c_with_speed(lpi2c4, pins.p24, pins.p25, I2C_SPEED);
        let sensor_config = Vl53l1Config::default();
        let lidar = Vl53l1::new(i2c, sensor_config);

        Systick::start(
            cx.core.SYST,
            board::ARM_FREQUENCY,
            rtic_monotonics::create_systick_token!(),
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
        log::info!("lidar-smoke start");
        log::info!("USB serial logging enabled");
        log::info!("SCL=p24 SDA=p25 on LPI2C4 at 100kHz; test XSHUT=p22");
        log::info!("Shared bus setup: open drain, R0_6 drive, diagnostic 22k pull-ups");
        log::info!("Pin-low timeout about 10ms; USB serviced during I2C operations");
        log::info!("Sensor config: {:?}", lidar.config());
        log::info!("Expected model=0xEA; only fresh raw status=9 ranges feed SensorData");

        let mut configured = false;
        let mut tick = 0_u32;
        loop {
            tick = tick.wrapping_add(1);
            if !configured {
                xshut.clear();
                Systick::delay(20_u32.millis()).await;
                xshut.set();
                Systick::delay(50_u32.millis()).await;
                recover_vl53l1_i2c(lidar.bus_mut(), I2C_SPEED);
                log::info!(
                    "[#{tick}] Probing default address; bus={:?}",
                    lidar.bus().controller_status()
                );

                let mut active_address = None;
                if lidar.probe_address(MONOPROP_LIDAR_I2C_ADDRESS).is_ok() {
                    active_address = Some(MONOPROP_LIDAR_I2C_ADDRESS);
                } else {
                    recover_vl53l1_i2c(lidar.bus_mut(), I2C_SPEED);
                    log::info!("Scanning 0x08..=0x77 for VL53L1 model ID");
                    for address in 0x08..=0x77 {
                        if address % 16 == 0 {
                            log::info!(
                                "[SCAN] 0x{:02X}..0x{:02X}",
                                address,
                                (address + 15).min(0x77)
                            );
                        }
                        match lidar.probe_address(address) {
                            Ok(()) => {
                                active_address = Some(address);
                                break;
                            }
                            Err(Vl53l1Error::UnexpectedModelId(id)) => {
                                log::info!(
                                    "[SCAN] 0x{:02X} responded with model 0x{:02X}; skipping",
                                    address,
                                    id
                                );
                            }
                            Err(_) => recover_vl53l1_i2c(lidar.bus_mut(), I2C_SPEED),
                        }
                        Systick::delay(5_u32.millis()).await;
                    }
                }
                let Some(address) = active_address else {
                    log::warn!(
                        "No VL53L1 identified; check power, ground, pull-ups and XSHUT; retrying"
                    );
                    Systick::delay(RETRY_DELAY_MS.millis()).await;
                    continue;
                };
                lidar.set_address(address);
                match lidar.init() {
                    Ok(sample) => {
                        log::info!(
                            "VL53L1 configured at 0x{:02X}: model=0x{:02X} boot=0x{:02X}; calibration started",
                            address,
                            sample.model_id,
                            sample.boot_state
                        );
                        configured = true;
                    }
                    Err(error) => {
                        log::warn!("VL53L1 init failed: {:?}", error);
                        recover_vl53l1_i2c(lidar.bus_mut(), I2C_SPEED);
                        Systick::delay(RETRY_DELAY_MS.millis()).await;
                        continue;
                    }
                }
            } else {
                match lidar.sample() {
                    Ok(sample) => {
                        log::info!(
                            "[#{tick}] calibrating={} ready={} status_raw={} gpio=0x{:02X} distance_mm={:?} distance_m={:?}",
                            sample.calibrating,
                            sample.data_ready,
                            sample.status,
                            sample.gpio_status,
                            sample.raw_distance_mm,
                            sample.distance_m
                        );
                    }
                    Err(error) => {
                        log::warn!("VL53L1 sample failed: {:?}; re-probing", error);
                        configured = false;
                        recover_vl53l1_i2c(lidar.bus_mut(), I2C_SPEED);
                        Systick::delay(RETRY_DELAY_MS.millis()).await;
                    }
                }
            }
            Systick::delay(POLL_PERIOD_MS.millis()).await;
        }
    }

    #[task(binds = USB_OTG1, priority = 2, local = [poller])]
    fn usb_interrupt(cx: usb_interrupt::Context) {
        cx.local.poller.poll();
    }
}
