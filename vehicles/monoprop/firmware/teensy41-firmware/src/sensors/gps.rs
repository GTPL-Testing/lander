//! Interrupt-side parsing and a single latest NAV-PVT mailbox. No EKF work here.
use super::m10::{GpsMessage, GpsParserStats, M10Parser, NavPvt};
use monoprop_flight_core::gps::GpsFix;

#[derive(Clone, Copy, Debug)]
pub struct GpsStreamDiagnostics {
    pub parser: GpsParserStats,
    /// Last drained packet and its receipt time, retained even after invalid fixes/errors.
    pub last_pvt: Option<(NavPvt, u64)>,
    pub eligible_fixes: u32,
    pub invalid_fixes: u32,
    pub stale_fixes: u32,
    pub uart_errors: u32,
}

pub struct GpsStream {
    parser: M10Parser,
    latest: Option<(NavPvt, u32)>,
    last_pvt: Option<(NavPvt, u64)>,
    eligible_fixes: u32,
    invalid_fixes: u32,
    stale_fixes: u32,
    uart_errors: u32,
}

pub struct M10<'a> {
    stream: &'a mut GpsStream,
    tick_us: u32,
}

impl sensors::Gnss for M10<'_> {
    type Error = core::convert::Infallible;

    /// Drains the same mailbox as `take_fix`: use one or the other.
    fn read(&mut self, now_s: f64) -> Result<Option<sensors::GnssFix>, Self::Error> {
        Ok(self.stream.latest.take().map(|(pvt, received)| {
            let age_s = f64::from(self.tick_us.wrapping_sub(received)) * 1e-6;
            pvt.gnss_fix(now_s - age_s)
        }))
    }
}

impl Default for GpsStream {
    fn default() -> Self {
        Self::new()
    }
}

impl GpsStream {
    pub const fn new() -> Self {
        Self {
            parser: M10Parser::new(),
            latest: None,
            last_pvt: None,
            eligible_fixes: 0,
            invalid_fixes: 0,
            stale_fixes: 0,
            uart_errors: 0,
        }
    }

    /// `tick_us` is the raw free-running GPT2 counter, sampled in the ISR.
    pub fn feed(&mut self, byte: u8, tick_us: u32) {
        if let Some(GpsMessage::NavPvt(fix)) = self.parser.feed(byte, tick_us / 1_000) {
            self.latest = Some((fix, tick_us));
        }
    }

    pub fn uart_error(&mut self) {
        self.uart_errors = self.uart_errors.saturating_add(1);
        self.parser.reset_stream();
        self.latest = None;
    }

    /// The receiver as a [`sensors::Gnss`] for one read. `tick_us` as in `take_fix`.
    pub fn at_tick(&mut self, tick_us: u32) -> M10<'_> {
        M10 {
            stream: self,
            tick_us,
        }
    }

    /// Drain once; a fix must never be replayed as a new 100 Hz sample.
    pub fn take_fix(&mut self, now_us: u64, tick_us: u32) -> Option<GpsFix> {
        let (pvt, received_tick) = self.latest.take()?;
        let age_us = u64::from(tick_us.wrapping_sub(received_tick));
        let Some(received_us) = now_us.checked_sub(age_us) else {
            self.stale_fixes = self.stale_fixes.saturating_add(1);
            return None;
        };
        self.last_pvt = Some((pvt, received_us));
        if age_us > monoprop_flight_core::config::CONFIG.gps_max_age_us {
            self.stale_fixes = self.stale_fixes.saturating_add(1);
            return None;
        }
        let fix = pvt.navigation_fix(received_us);
        if fix.is_some() {
            self.eligible_fixes = self.eligible_fixes.saturating_add(1);
        } else {
            self.invalid_fixes = self.invalid_fixes.saturating_add(1);
        }
        fix
    }

    /// Copy only; reading diagnostics cannot consume a fix or refresh its timestamp.
    pub fn diagnostics(&self) -> GpsStreamDiagnostics {
        GpsStreamDiagnostics {
            parser: self.parser.stats(),
            last_pvt: self.last_pvt,
            eligible_fixes: self.eligible_fixes,
            invalid_fixes: self.invalid_fixes,
            stale_fixes: self.stale_fixes,
            uart_errors: self.uart_errors,
        }
    }
}
