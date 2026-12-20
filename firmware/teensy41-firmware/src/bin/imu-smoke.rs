#![no_std]
#![no_main]

use teensy4_panic as _;

#[rtic::app(device = teensy4_bsp, peripherals = true, dispatchers = [KPP])]
mod app {
    use imxrt_log as logging;
    use monoprop_teensy41_firmware::sensors::{
        Bmi323, Bmi323Config, MonopropImuSpi, monoprop_bmi323_spi,
    };
    use rtic_monotonics::systick::fugit::ExtU32;
    use rtic_monotonics::systick::*;
    use teensy4_bsp as bsp;

    use bsp::board;

    const POLL_PERIOD_MS: u32 = 100;

    #[shared]
    struct Shared {}

    #[local]
    struct Local {
        poller: logging::Poller,
        imu: Bmi323<MonopropImuSpi>,
        chip_id_word: Option<u16>,
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        let board::Resources {
            usb, pins, lpspi3, ..
        } = board::t41(cx.device);

        let poller = logging::log::usbd(usb, logging::Interrupts::Enabled).unwrap();
        let spi = monoprop_bmi323_spi(lpspi3, pins.p26, pins.p1, pins.p27, pins.p0);
        let sensor_config = Bmi323Config::default();
        let mut imu = Bmi323::new(spi, sensor_config);

        Systick::start(
            cx.core.SYST,
            board::ARM_FREQUENCY,
            rtic_monotonics::create_systick_token!(),
        );

        log::info!("imu-smoke start");
        log::info!("USB serial logging enabled");
        log::info!("Probing BMI323 over SPI");
        log::info!("Sensor config: {:?}", sensor_config);
        log::info!("Using Teensy SPI pins: CS=p0 MOSI=p26 MISO=p1 SCK=p27");
        log::info!(
            "Configured from your board map: CSB->p0 INT1->p16 INT2->p17 SCX->p27 SDO->p1 SDX->p26"
        );
        log::info!(
            "SPI config: mode0 sample_point=edge baud={}Hz",
            monoprop_teensy41_firmware::sensors::MONOPROP_IMU_SPI_BAUD_HZ
        );
        log::info!("INT1 and INT2 are not used in this smoke test");

        let chip_id_word = match imu.init() {
            Ok(word) => {
                log::info!(
                    "BMI323 chip id matched: word=0x{word:04X} low_byte=0x{:02X}",
                    word as u8
                );
                Some(word)
            }
            Err(error) => {
                log::warn!("BMI323 init failed: {:?}", error);
                None
            }
        };
        sample_imu::spawn().unwrap();

        (
            Shared {},
            Local {
                poller,
                imu,
                chip_id_word,
            },
        )
    }

    #[task(local = [imu, chip_id_word])]
    async fn sample_imu(cx: sample_imu::Context) {
        let sample_imu::LocalResources {
            imu, chip_id_word, ..
        } = cx.local;

        loop {
            match imu.sample() {
                Ok(sample) => {
                    if chip_id_word.is_none() {
                        *chip_id_word = Some(sample.chip_id_word);
                        log::info!(
                            "BMI323 chip id matched during sample: word=0x{:04X} low_byte=0x{:02X}",
                            sample.chip_id_word,
                            sample.chip_id_word as u8
                        );
                    }

                    log::info!(
                        "ready={} status=0x{:04X} temp_c={:.2} accel_raw=[{},{},{}] gyro_raw=[{},{},{}] accel_mps2=[{:.3},{:.3},{:.3}] gyro_rps=[{:.4},{:.4},{:.4}]",
                        sample.ready,
                        sample.status,
                        sample.temperature_c,
                        sample.raw_accel[0],
                        sample.raw_accel[1],
                        sample.raw_accel[2],
                        sample.raw_gyro[0],
                        sample.raw_gyro[1],
                        sample.raw_gyro[2],
                        sample.imu.accel_mps2[0],
                        sample.imu.accel_mps2[1],
                        sample.imu.accel_mps2[2],
                        sample.imu.gyro_rps[0],
                        sample.imu.gyro_rps[1],
                        sample.imu.gyro_rps[2],
                    );
                }
                Err(error) => {
                    log::warn!("BMI323 sample failed: {:?}", error);
                }
            }

            Systick::delay(POLL_PERIOD_MS.millis()).await;
        }
    }

    #[task(binds = USB_OTG1, local = [poller])]
    fn usb_interrupt(cx: usb_interrupt::Context) {
        cx.local.poller.poll();
    }
}
