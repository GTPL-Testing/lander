//! MTV throttle: two ganged servos on Jetson PWM. Geometry from `mtv_module.py` /
//! `mtv_servo.py`; three backends so the same binary runs on a laptop, on the Jetson with
//! the proven Jetson.GPIO code, or on the Jetson with raw sysfs PWM.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};

use anyhow::{bail, Context, Result};
use tracing::{info, warn};

use crate::config::{MtvBackendKind, MtvConfig, PwmChannel};

/// Valve stroke between the two calibrated endpoints. `valve_direction = -1` maps a valve
/// angle `a` to `VALVE_STROKE_DEG - a`, as `mtv_module.MTV._positions` does with `90 - angle`.
pub const VALVE_STROKE_DEG: f32 = 90.0;

/// percent -> valve angle -> servo angle -> pulse width, exactly as the legacy classes do it
/// (`procedure.percent_to_angle`, `mtv_module.MTV._positions`, `mtv_servo.Servo._get_pwm`).
#[derive(Debug, Clone, Copy)]
pub struct Geometry {
    pub close_angle_deg: f32,
    pub gear_ratio: f32,
    pub servo_range_deg: f32,
    pub pwm_hz: f32,
    pub pulse_min_us: f32,
    pub pulse_max_us: f32,
    pub full_open_deg: f32,
    pub servo2_offset_deg: f32,
    pub servo1_direction: i8,
    pub servo2_direction: i8,
    pub valve_direction: i8,
}

impl From<&MtvConfig> for Geometry {
    fn from(c: &MtvConfig) -> Self {
        Self {
            close_angle_deg: c.close_angle_deg,
            gear_ratio: c.gear_ratio,
            servo_range_deg: c.servo_range_deg,
            pwm_hz: c.pwm_hz,
            pulse_min_us: c.pulse_min_us,
            pulse_max_us: c.pulse_max_us,
            full_open_deg: c.full_open_deg,
            servo2_offset_deg: c.servo2_offset_deg,
            servo1_direction: c.servo1_direction,
            servo2_direction: c.servo2_direction,
            valve_direction: c.valve_direction,
        }
    }
}

impl Geometry {
    /// `percent_to_angle`: percent / 100 * angle_limit.
    pub fn percent_to_valve_deg(&self, percent: f32) -> f32 {
        percent / 100.0 * self.full_open_deg
    }

    /// Commanded PWM angle of one servo for a valve angle (0 = closed), `MTV._positions`:
    /// travel = valve (or 90 - valve when `valve_direction = -1`), logical = (close + travel)
    /// * gear (+ offset on servo 2), PWM = logical (or range - logical when mirrored).
    pub fn valve_to_servo_deg(&self, valve_deg: f32, servo2: bool) -> f32 {
        let travel = if self.valve_direction < 0 {
            VALVE_STROKE_DEG - valve_deg
        } else {
            valve_deg
        };
        let mut logical = (self.close_angle_deg + travel) * self.gear_ratio;
        if servo2 {
            logical += self.servo2_offset_deg;
        }
        let direction = if servo2 {
            self.servo2_direction
        } else {
            self.servo1_direction
        };
        if direction < 0 {
            self.servo_range_deg - logical
        } else {
            logical
        }
    }

    /// `MTV.__init__`'s check: both servos must reach both ends of the valve stroke without
    /// leaving `[0, servo_range]`, so nothing is ever clipped.
    pub fn check_full_stroke(&self) -> Result<()> {
        for valve in [0.0, VALVE_STROKE_DEG] {
            for servo2 in [false, true] {
                let a = self.valve_to_servo_deg(valve, servo2);
                if !(0.0..=self.servo_range_deg).contains(&a) {
                    bail!(
                        "MTV calibration does not fit the servo range: valve {valve}° puts servo {} at {a}° \
                         (range 0..{})",
                        if servo2 { 2 } else { 1 },
                        self.servo_range_deg
                    );
                }
            }
        }
        Ok(())
    }

    /// `Servo._get_pwm` without the duty-cycle conversion: linear map, clipped as a last guard
    /// (the config check above means a valid valve angle never needs the clip).
    pub fn servo_deg_to_pulse_us(&self, servo_deg: f32) -> f32 {
        let a = servo_deg.clamp(0.0, self.servo_range_deg);
        self.pulse_min_us + (self.pulse_max_us - self.pulse_min_us) * (a / self.servo_range_deg)
    }

    pub fn period_ns(&self) -> u64 {
        (1e9 / self.pwm_hz as f64).round() as u64
    }

    /// Per-servo pulse widths for a valve angle.
    pub fn pulses_us(&self, valve_deg: f32) -> [f32; 2] {
        [
            self.servo_deg_to_pulse_us(self.valve_to_servo_deg(valve_deg, false)),
            self.servo_deg_to_pulse_us(self.valve_to_servo_deg(valve_deg, true)),
        ]
    }
}

pub trait MtvBackend: Send {
    fn name(&self) -> &'static str;
    /// Drive the valve to this angle (degrees, 0 = closed, `full_open_deg` = open).
    fn set_valve_deg(&mut self, valve_deg: f32) -> Result<()>;
    /// Called every tick so a backend can notice a dead helper.
    fn health(&mut self) -> Result<()> {
        Ok(())
    }
}

pub struct Mtv {
    geom: Geometry,
    backend: Box<dyn MtvBackend>,
}

impl Mtv {
    pub fn new(geom: Geometry, backend: Box<dyn MtvBackend>) -> Self {
        Self { geom, backend }
    }

    pub fn backend_name(&self) -> &'static str {
        self.backend.name()
    }

    /// Command an opening, 0 (closed) ..= 100 (open). Anything else is refused, never clipped.
    pub fn set_percent(&mut self, percent: f32) -> Result<()> {
        if !percent.is_finite() || !(0.0..=100.0).contains(&percent) {
            bail!("MTV percent {percent} outside 0..=100");
        }
        self.backend
            .set_valve_deg(self.geom.percent_to_valve_deg(percent))
    }

    pub fn health(&mut self) -> Result<()> {
        self.backend.health()
    }
}

// ---------------------------------------------------------------------------

/// Logs only.
pub struct NoneBackend {
    geom: Geometry,
}

impl MtvBackend for NoneBackend {
    fn name(&self) -> &'static str {
        "none"
    }
    fn set_valve_deg(&mut self, valve_deg: f32) -> Result<()> {
        let p = self.geom.pulses_us(valve_deg);
        info!(
            "MTV (no backend) valve {valve_deg:.1}° -> servo1 {:.0} us, servo2 {:.0} us",
            p[0], p[1]
        );
        Ok(())
    }
}

/// Hands the commanded percent to a callback — used by `--fake-arduino` so the fake load
/// cells react to the throttle.
pub struct CallbackBackend {
    pub geom: Geometry,
    pub on_percent: Box<dyn FnMut(f32) + Send>,
}

impl MtvBackend for CallbackBackend {
    fn name(&self) -> &'static str {
        "fake"
    }
    fn set_valve_deg(&mut self, valve_deg: f32) -> Result<()> {
        let pct = (valve_deg / self.geom.full_open_deg * 100.0).clamp(0.0, 100.0);
        (self.on_percent)(pct);
        Ok(())
    }
}

// ---------------------------------------------------------------------------

/// Linux `/sys/class/pwm/pwmchipN/pwmM`.
pub struct SysfsBackend {
    geom: Geometry,
    chans: [PathBuf; 2],
}

impl SysfsBackend {
    pub fn new(geom: Geometry, servo1: PwmChannel, servo2: PwmChannel) -> Result<Self> {
        let mut chans = Vec::new();
        for ch in [servo1, servo2] {
            let chip = PathBuf::from(format!("/sys/class/pwm/pwmchip{}", ch.chip));
            if !chip.exists() {
                bail!("{} does not exist (see README for finding the PWM chip)", chip.display());
            }
            let pwm = chip.join(format!("pwm{}", ch.channel));
            if !pwm.exists() {
                std::fs::write(chip.join("export"), ch.channel.to_string())
                    .with_context(|| format!("exporting pwm{} on {}", ch.channel, chip.display()))?;
                // udev may take a moment to make the new node writable.
                std::thread::sleep(std::time::Duration::from_millis(200));
            }
            let period = geom.period_ns();
            // Setting a period smaller than the current duty fails, so zero duty first.
            let _ = std::fs::write(pwm.join("duty_cycle"), "0");
            std::fs::write(pwm.join("period"), period.to_string())
                .with_context(|| format!("setting period on {}", pwm.display()))?;
            std::fs::write(pwm.join("enable"), "1")
                .with_context(|| format!("enabling {}", pwm.display()))?;
            chans.push(pwm);
        }
        Ok(Self {
            geom,
            chans: [chans.remove(0), chans.remove(0)],
        })
    }
}

impl MtvBackend for SysfsBackend {
    fn name(&self) -> &'static str {
        "sysfs"
    }
    fn set_valve_deg(&mut self, valve_deg: f32) -> Result<()> {
        let pulses = self.geom.pulses_us(valve_deg);
        for (path, us) in self.chans.iter().zip(pulses) {
            let ns = (us as f64 * 1000.0).round() as u64;
            std::fs::write(path.join("duty_cycle"), ns.to_string())
                .with_context(|| format!("writing duty_cycle on {}", path.display()))?;
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------

/// Spawns `stand/mtv_helper.py`, which imports the legacy `MTV` class and reads
/// `"<percent>\n"` lines (0..=100). The helper exits on any bad command or `MTV.command`
/// failure, which [`MtvBackend::health`] reports.
pub struct PythonBackend {
    geom: Geometry,
    child: Child,
    stdin: std::process::ChildStdin,
}

impl PythonBackend {
    pub fn new(
        geom: Geometry,
        python: &str,
        helper: &Path,
        legacy_dir: &Path,
        pin1: u32,
        pin2: u32,
    ) -> Result<Self> {
        let args = helper_args(&geom, legacy_dir, pin1, pin2);
        if !helper.exists() {
            bail!("MTV helper {} not found", helper.display());
        }
        let mut child = Command::new(python)
            .arg(helper)
            .args(&args)
            .stdin(Stdio::piped())
            .stdout(Stdio::inherit())
            .stderr(Stdio::inherit())
            .spawn()
            .with_context(|| format!("spawning {python} {}", helper.display()))?;
        let stdin = child.stdin.take().context("helper stdin")?;
        // Give Jetson.GPIO time to set the pins up before the first command.
        std::thread::sleep(std::time::Duration::from_millis(1500));
        let mut b = Self { geom, child, stdin };
        b.health()?;
        Ok(b)
    }
}

/// The helper's command line: every calibration value, so it never falls back on defaults.
pub fn helper_args(geom: &Geometry, legacy_dir: &Path, pin1: u32, pin2: u32) -> Vec<std::ffi::OsString> {
    let mut out: Vec<std::ffi::OsString> = vec!["--legacy-dir".into(), legacy_dir.into()];
    let mut put = |flag: &str, v: String| {
        out.push(flag.into());
        out.push(v.into());
    };
    put("--pin1", pin1.to_string());
    put("--pin2", pin2.to_string());
    put("--close-angle", geom.close_angle_deg.to_string());
    put("--gear-ratio", geom.gear_ratio.to_string());
    put("--servo2-offset", geom.servo2_offset_deg.to_string());
    put("--servo-range", geom.servo_range_deg.to_string());
    put("--servo1-direction", geom.servo1_direction.to_string());
    put("--servo2-direction", geom.servo2_direction.to_string());
    put("--valve-direction", geom.valve_direction.to_string());
    put("--full-open", geom.full_open_deg.to_string());
    out
}

impl MtvBackend for PythonBackend {
    fn name(&self) -> &'static str {
        "python"
    }
    fn set_valve_deg(&mut self, valve_deg: f32) -> Result<()> {
        let pct = valve_deg / self.geom.full_open_deg * 100.0;
        writeln!(self.stdin, "{pct:.3}").context("writing to MTV helper")?;
        self.stdin.flush().context("flushing MTV helper")
    }
    fn health(&mut self) -> Result<()> {
        match self.child.try_wait() {
            Ok(Some(status)) => bail!("MTV helper exited: {status}"),
            Ok(None) => Ok(()),
            Err(e) => bail!("MTV helper: {e}"),
        }
    }
}

impl Drop for PythonBackend {
    fn drop(&mut self) {
        let _ = writeln!(self.stdin, "quit");
        let _ = self.stdin.flush();
        std::thread::sleep(std::time::Duration::from_millis(300));
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

// ---------------------------------------------------------------------------

/// Build the configured backend; `root` resolves relative paths.
pub fn build(cfg: &MtvConfig, root: &Path) -> Result<Mtv> {
    let geom = Geometry::from(cfg);
    let kind = match cfg.backend {
        MtvBackendKind::Auto => {
            if cfg!(target_os = "linux") {
                MtvBackendKind::Python
            } else {
                MtvBackendKind::None
            }
        }
        k => k,
    };
    let backend: Box<dyn MtvBackend> = match kind {
        MtvBackendKind::None | MtvBackendKind::Auto => Box::new(NoneBackend { geom }),
        MtvBackendKind::Sysfs => Box::new(SysfsBackend::new(geom, cfg.sysfs.servo1, cfg.sysfs.servo2)?),
        MtvBackendKind::Python => {
            let helper = crate::config::Config::resolve(root, &cfg.python.helper);
            let legacy = crate::config::Config::resolve(root, &cfg.python.legacy_dir);
            if !legacy.exists() {
                warn!("legacy MTV dir {} not found; helper import will fail", legacy.display());
            }
            Box::new(PythonBackend::new(
                geom,
                &cfg.python.python,
                &helper,
                &legacy,
                cfg.pin1,
                cfg.pin2,
            )?)
        }
    };
    Ok(Mtv::new(geom, backend))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn geom() -> Geometry {
        Geometry::from(&MtvConfig::default())
    }

    fn close(a: f32, b: f32) -> bool {
        (a - b).abs() < 0.01
    }

    #[test]
    fn nov5_calibration_reproduces_calibrate_mtv_table() {
        // CALIBRATE_MTV.md, "lead reference 40, offset 5, both servo directions -1, reversed
        // valve": valve 0 -> 135 / 130, valve 45 -> 225 / 220, valve 90 -> 315 / 310.
        let g = geom();
        for (valve, s1, s2) in [(0.0, 135.0, 130.0), (45.0, 225.0, 220.0), (90.0, 315.0, 310.0)] {
            assert!(close(g.valve_to_servo_deg(valve, false), s1), "valve {valve} servo 1");
            assert!(close(g.valve_to_servo_deg(valve, true), s2), "valve {valve} servo 2");
        }
        g.check_full_stroke().unwrap();
        // Servo._get_pwm(135) with range 355: 500 + 2000 * 135/355 = 1260.56 us.
        assert!(close(g.pulses_us(0.0)[0], 1260.56), "{}", g.pulses_us(0.0)[0]);
        assert!(close(g.pulses_us(0.0)[1], 1232.39), "{}", g.pulses_us(0.0)[1]);
        assert!(close(g.pulses_us(90.0)[0], 2274.65), "{}", g.pulses_us(90.0)[0]);
        assert_eq!(g.period_ns(), 3_003_003);
    }

    #[test]
    fn zero_percent_is_the_calibrated_closed_end() {
        let g = geom();
        assert_eq!(g.percent_to_valve_deg(0.0), 0.0);
        assert_eq!(g.percent_to_valve_deg(100.0), 90.0);
        assert_eq!(g.percent_to_valve_deg(20.0), 18.0);
        // Closed is servo 1 at 135°, i.e. the "valve 0 = Closed" row in CALIBRATE_MTV.md.
        assert!(close(g.valve_to_servo_deg(g.percent_to_valve_deg(0.0), false), 135.0));
    }

    #[test]
    fn unflipped_geometry_matches_the_old_numbers() {
        // Directions all +1 with close 44 / offset 0 is the pre-Nov-5 mapping.
        let mut g = geom();
        g.close_angle_deg = 44.0;
        g.servo2_offset_deg = 0.0;
        g.servo1_direction = 1;
        g.servo2_direction = 1;
        g.valve_direction = 1;
        assert_eq!(g.valve_to_servo_deg(18.0, false), 124.0);
        assert!(close(g.servo_deg_to_pulse_us(124.0), 1198.59));
        assert!(close(g.pulses_us(0.0)[0], 995.77));
        assert!(close(g.pulses_us(90.0)[0], 2009.86));
    }

    #[test]
    fn each_direction_flag_mirrors_only_its_servo() {
        let mut g = geom();
        g.servo1_direction = 1;
        // Servo 1 unmirrored: logical (20 + 90) * 2 = 220 at valve 0. Servo 2 still mirrored.
        assert!(close(g.valve_to_servo_deg(0.0, false), 220.0));
        assert!(close(g.valve_to_servo_deg(0.0, true), 130.0));
        g.valve_direction = 1;
        assert!(close(g.valve_to_servo_deg(0.0, false), 40.0));
    }

    #[test]
    fn full_stroke_check_rejects_calibrations_that_would_clip() {
        let mut g = geom();
        g.close_angle_deg = 100.0;
        assert!(g.check_full_stroke().is_err());
        let mut g = geom();
        g.servo2_offset_deg = 200.0;
        assert!(g.check_full_stroke().is_err());
    }

    fn recorder() -> (Mtv, std::sync::Arc<std::sync::Mutex<f32>>) {
        use std::sync::{Arc, Mutex};
        let target = Arc::new(Mutex::new(50.0f32));
        let t2 = target.clone();
        let m = Mtv::new(
            geom(),
            Box::new(CallbackBackend {
                geom: geom(),
                on_percent: Box::new(move |p| *t2.lock().unwrap() = p),
            }),
        );
        (m, target)
    }

    #[test]
    fn set_percent_refuses_out_of_range_instead_of_clipping() {
        let (mut m, target) = recorder();
        m.set_percent(20.0).unwrap();
        assert!(close(*target.lock().unwrap(), 20.0));
        for bad in [-40.0, -0.1, 100.1, f32::NAN, f32::INFINITY] {
            assert!(m.set_percent(bad).is_err(), "{bad}");
        }
        assert!(close(*target.lock().unwrap(), 20.0), "a refused command must not move it");
    }

    #[test]
    fn helper_gets_every_calibration_value() {
        let args: Vec<String> = helper_args(&geom(), Path::new("stand/legacy-python"), 15, 32)
            .into_iter()
            .map(|a| a.into_string().unwrap())
            .collect();
        let get = |flag: &str| {
            let i = args.iter().position(|a| a == flag).unwrap_or_else(|| panic!("{flag}"));
            args[i + 1].clone()
        };
        assert_eq!(get("--pin1"), "15");
        assert_eq!(get("--pin2"), "32");
        assert_eq!(get("--close-angle"), "20");
        assert_eq!(get("--servo2-offset"), "5");
        assert_eq!(get("--servo1-direction"), "-1");
        assert_eq!(get("--servo2-direction"), "-1");
        assert_eq!(get("--valve-direction"), "-1");
        assert_eq!(get("--full-open"), "90");
    }
}
