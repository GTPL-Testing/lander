#![no_std]
#![no_main]

use teensy4_panic as _;

#[rtic::app(device = teensy4_bsp, peripherals = true, dispatchers = [KPP])]
mod app {
    use imxrt_log as logging;
    use monoprop_teensy41_firmware::sensors::{
        board::{MonopropGpsUart, monoprop_m10_uart},
        m10::{
            GpsMessage, GpsParserStats, HOLYBRO_M10_BAUD, M10Parser, NavPvt, NmeaSentence,
            POLL_NAV_PVT,
        },
    };
    use rtic_monotonics::Monotonic;
    use rtic_monotonics::systick::fugit::ExtU32;
    use rtic_monotonics::systick::*;
    use teensy4_bsp::board;

    const STALE_MS: u32 = 2_500;

    #[derive(Clone, Copy, Default)]
    struct GpsStatus {
        stats: GpsParserStats,
        uart_errors: u32,
        interrupts: u32,
        tx_bytes: u32,
        nav: Option<(NavPvt, u32)>,
        nmea: Option<(NmeaSentence, u32)>,
        gga: Option<(NmeaSentence, u32)>,
        last_byte_ms: Option<u32>,
    }

    pub struct GpsLink {
        uart: MonopropGpsUart,
        parser: M10Parser,
        status: GpsStatus,
    }

    #[shared]
    struct Shared {
        gps: GpsLink,
    }

    #[local]
    struct Local {
        poller: logging::Poller,
        led: board::Led,
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        let board::Resources {
            usb,
            pins,
            lpuart7,
            mut gpio2,
            ..
        } = board::t41(cx.device);
        let poller = logging::log::usbd(usb, logging::Interrupts::Enabled).unwrap();
        let led = board::led(&mut gpio2, pins.p13);
        let mut uart = monoprop_m10_uart(lpuart7, pins.p29, pins.p28);
        Systick::start(
            cx.core.SYST,
            board::ARM_FREQUENCY,
            rtic_monotonics::create_systick_token!(),
        );
        uart.enable_receive_interrupt();
        report_gps::spawn().unwrap();
        (
            Shared {
                gps: GpsLink {
                    uart,
                    parser: M10Parser::new(),
                    status: GpsStatus::default(),
                },
            },
            Local { poller, led },
        )
    }

    fn now_ms() -> u32 {
        Systick::now().duration_since_epoch().to_millis() as u32
    }

    // No formatting or USB writes in the receive interrupt.
    #[task(binds = LPUART7, priority = 3, shared = [gps])]
    fn gps_interrupt(mut cx: gps_interrupt::Context) {
        cx.shared.gps.lock(|gps| {
            gps.status.interrupts = gps.status.interrupts.wrapping_add(1);
            loop {
                match gps.uart.try_read() {
                    Ok(Some(byte)) => {
                        let now = now_ms();
                        gps.status.last_byte_ms = Some(now);
                        match gps.parser.feed(byte, now) {
                            Some(GpsMessage::NavPvt(sample)) => {
                                // Polling can return the same receiver epoch twice.
                                // Repeated packets must not make a frozen solution fresh.
                                let epoch_ms = match gps.status.nav {
                                    Some((old, timestamp))
                                        if old.time_of_week_ms == sample.time_of_week_ms =>
                                    {
                                        timestamp
                                    }
                                    _ => now,
                                };
                                gps.status.nav = Some((sample, epoch_ms));
                            }
                            Some(GpsMessage::Nmea(sentence)) => {
                                gps.status.nmea = Some((sentence, now));
                                if sentence.is_gga() {
                                    gps.status.gga = Some((sentence, now));
                                }
                            }
                            None => {}
                        }
                    }
                    Ok(None) => break,
                    Err(_) => {
                        gps.status.uart_errors = gps.status.uart_errors.wrapping_add(1);
                        gps.parser.reset_stream();
                    }
                }
            }
            gps.status.stats = gps.parser.stats();
        });
        // Complete peripheral flag clears before returning from the interrupt.
        // SAFETY: DSB only orders memory/peripheral accesses on this Cortex-M7.
        unsafe {
            core::arch::asm!("dsb", options(nostack, preserves_flags));
        }
    }



    #[task(shared = [gps], local = [led])]
    async fn report_gps(mut cx: report_gps::Context) {
        Systick::delay(2_000_u32.millis()).await;
        log::info!("gps-smoke start: Holybro M10; RX diagnostics v2");
        log::info!(
            "GPS TX -> Teensy p28 RX7; GPS RX <- Teensy p29 TX7; Hardware LPUART7 {} baud 8N1",
            HOLYBRO_M10_BAUD
        );
        log::info!(
            "Polling UBX-NAV-PVT at about 1Hz; NMEA diagnostics enabled; receiver config unchanged"
        );
        log::info!("Coordinates=WGS84 degrees; heights=ellipsoid/MSL meters; velocity=NED m/s");
        Systick::delay(10_u32.millis()).await;
        loop {
            let (status, hw) = cx.shared.gps.lock(|gps| {
                (
                    gps.status,
                    gps.uart.diagnostics(),
                )
            });
            let now = now_ms();
            log::info!(
                "gps link: bytes={} ubx={} pvt={} nmea={} rx_age_ms={:?}",
                status.stats.received_bytes,
                status.stats.ubx_packets,
                status.stats.nav_pvt_packets,
                status.stats.nmea_sentences,
                status.last_byte_ms.map(|time| now.wrapping_sub(time)),
            );
            log::info!(
                "gps errors: checksum={} frame={} oversize={} uart={}",
                status.stats.checksum_errors,
                status.stats.framing_errors,
                status.stats.oversized_packets,
                status.uart_errors,
            );
            // Give the 1 KiB USB log buffer time to drain between log groups.
            Systick::delay(10_u32.millis()).await;
            log::info!(
                "gps hw: irq={} tx_queued={} rx_active={} tx_empty={} status={:#x}",
                status.interrupts,
                status.tx_bytes,
                hw.is_receive_active,
                hw.is_transmit_empty,
                hw.raw_status,
            );
            if let Some((sample, timestamp)) = status.nav {
                let age = now.wrapping_sub(timestamp);
                log::info!(
                    "gps fix: tow_ms={} type={} fix_ok={} llh_valid={} sats_used={} age_ms={} stale={} pDOP={:.2}",
                    sample.time_of_week_ms,
                    sample.fix_type,
                    sample.fix_ok,
                    !sample.invalid_llh,
                    sample.satellites,
                    age,
                    age > STALE_MS,
                    sample.position_dop_centi as f32 * 0.01
                );
                Systick::delay(10_u32.millis()).await;
                if age <= STALE_MS && sample.horizontal_position_valid() {
                    log::info!(
                        "gps position: lat_deg={:.7} lon_deg={:.7} hAcc_m={:.3}",
                        sample.latitude_deg_e7 as f64 * 1e-7,
                        sample.longitude_deg_e7 as f64 * 1e-7,
                        sample.horizontal_accuracy_mm as f32 * 0.001
                    );
                    if sample.solution_3d_valid() {
                        log::info!(
                            "gps altitude: ellipsoid_m={:.3} msl_m={:.3} vAcc_m={:.3}",
                            sample.height_ellipsoid_mm as f64 * 0.001,
                            sample.height_msl_mm as f64 * 0.001,
                            sample.vertical_accuracy_mm as f32 * 0.001
                        );
                        Systick::delay(10_u32.millis()).await;
                        log::info!(
                            "gps velocity: NED_m_s=[{:.3}, {:.3}, {:.3}] ground_m_s={:.3} sAcc_m_s={:.3}",
                            sample.velocity_ned_mm_s[0] as f32 * 0.001,
                            sample.velocity_ned_mm_s[1] as f32 * 0.001,
                            sample.velocity_ned_mm_s[2] as f32 * 0.001,
                            sample.ground_speed_mm_s as f32 * 0.001,
                            sample.speed_accuracy_mm_s as f32 * 0.001
                        );
                    }
                } else {
                    log::info!(
                        "No usable current position; receiver may still be acquiring satellites"
                    );
                }
                if sample.utc_valid {
                    log::info!(
                        "gps epoch UTC: {:04}-{:02}-{:02}T{:02}:{:02}:{:02}Z",
                        sample.year,
                        sample.month,
                        sample.day,
                        sample.hour,
                        sample.minute,
                        sample.second
                    );
                }
            } else if status.stats.nmea_sentences != 0 {
                log::info!("NMEA received; waiting for UBX-NAV-PVT (check NMEA age below)");
            } else {
                log::info!("Waiting for a valid UBX or NMEA message; GPS link not confirmed");
            }
            Systick::delay(10_u32.millis()).await;
            // Prefer a GGA fix sentence, otherwise show the latest NMEA message.
            let nmea = status
                .gga
                .filter(|(_, time)| now.wrapping_sub(*time) <= STALE_MS)
                .or(status.nmea);
            if let Some((sentence, time)) = nmea {
                log::info!(
                    "gps NMEA age_ms={}: {}",
                    now.wrapping_sub(time),
                    sentence.as_str()
                );
            }
            if status
                .last_byte_ms
                .is_none_or(|time| now.wrapping_sub(time) > STALE_MS)
            {
                log::warn!(
                    "No recent decoded UART bytes; inspect gps hw/regs before blaming wiring or baud"
                );
            }
            cx.local.led.toggle();

            // Bounded nonblocking TX. Never wait for a UART register with RX
            // interrupts masked; let the receiver continue while the poll drains.
            let start = now_ms();
            for byte in POLL_NAV_PVT {
                while !cx.shared.gps.lock(|gps| {
                    if gps.uart.try_write(byte) {
                        gps.status.tx_bytes = gps.status.tx_bytes.wrapping_add(1);
                        true
                    } else {
                        false
                    }
                }) {
                    if now_ms().wrapping_sub(start) >= 100 {
                        break;
                    }
                    Systick::delay(1_u32.millis()).await;
                }
                if now_ms().wrapping_sub(start) >= 100 {
                    log::warn!("GPS poll TX timed out; retrying next cycle");
                    break;
                }
            }
            Systick::delay(1_000_u32.millis()).await;
        }
    }

    #[task(binds = USB_OTG1, priority = 2, local = [poller])]
    fn usb_interrupt(cx: usb_interrupt::Context) {
        cx.local.poller.poll();
    }
}
