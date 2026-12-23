//! Hardware PWM through Linux's `/sys/class/pwm`.
//!
//! The kernel numbers PWM chips in the order it finds them, so a chip is named by its device address
//! (`3280000.pwm`), which is fixed by the SoC, and looked up here.

use std::fs::{self, File, OpenOptions};
use std::io::{Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

/// One servo signal.
pub trait PwmOutput: Send {
    fn set_pulse_us(&mut self, pulse_us: f64) -> Result<(), String>;
}

pub const SYSFS_PWM: &str = "/sys/class/pwm";

pub struct SysfsPwm {
    name: String,
    duty: File,
    period_ns: u64,
    last_ns: Option<u64>,
}

impl SysfsPwm {
    /// Claim `channel` of the chip at `device` and start it at `pulse_us`. If it is already running
    /// at this rate (the program was restarted) the signal is not interrupted.
    pub fn open(root: &Path, device: &str, channel: u32, hz: f64, pulse_us: f64) -> Result<Self, String> {
        let name = format!("PWM {device} channel {channel}");
        let chip = find_chip(root, device)?;
        let dir = chip.join(format!("pwm{channel}"));
        if !dir.exists() {
            write(&chip.join("export"), channel)?;
            // The files appear, and udev makes them writable, a moment later.
            let deadline = Instant::now() + Duration::from_millis(1000);
            while OpenOptions::new().write(true).open(dir.join("duty_cycle")).is_err() {
                if Instant::now() > deadline {
                    return Err(format!("{name} did not appear, or is not writable, after exporting it"));
                }
                std::thread::sleep(Duration::from_millis(10));
            }
        }
        let read = |file: &str| fs::read_to_string(dir.join(file)).map(|s| s.trim().to_string()).unwrap_or_default();
        let period_ns = (1e9 / hz).round() as u64;
        if read("period") != period_ns.to_string() {
            if read("enable") == "1" {
                write(&dir.join("enable"), 0)?;
            }
            // The kernel refuses a period shorter than the current pulse.
            if !matches!(read("duty_cycle").as_str(), "" | "0") {
                write(&dir.join("duty_cycle"), 0)?;
            }
            write(&dir.join("period"), period_ns)?;
        }
        if read("polarity") == "inversed" {
            return Err(format!("{name} is inverted"));
        }
        let duty_path = dir.join("duty_cycle");
        let duty = OpenOptions::new().write(true).open(&duty_path).map_err(|e| format!("{}: {e}", duty_path.display()))?;
        let mut pwm = Self { name, duty, period_ns, last_ns: None };
        pwm.set_pulse_us(pulse_us)?;
        if read("enable") != "1" {
            write(&dir.join("enable"), 1)?;
        }
        Ok(pwm)
    }
}

impl PwmOutput for SysfsPwm {
    fn set_pulse_us(&mut self, pulse_us: f64) -> Result<(), String> {
        let ns = (pulse_us * 1e3).round();
        if !(ns >= 0.0 && ns < self.period_ns as f64) {
            return Err(format!("{}: a pulse of {pulse_us} us does not fit", self.name));
        }
        let ns = ns as u64;
        if self.last_ns == Some(ns) {
            return Ok(());
        }
        self.duty
            .seek(SeekFrom::Start(0))
            .and_then(|_| self.duty.write_all(ns.to_string().as_bytes()))
            .map_err(|e| format!("{}: {e}", self.name))?;
        self.last_ns = Some(ns);
        Ok(())
    }
}

fn write(path: &Path, value: impl std::fmt::Display) -> Result<(), String> {
    fs::write(path, value.to_string()).map_err(|e| format!("{}: {e}", path.display()))
}

fn find_chip(root: &Path, device: &str) -> Result<PathBuf, String> {
    let chips = fs::read_dir(root).map_err(|e| format!("{}: {e}", root.display()))?;
    let mut seen = Vec::new();
    for chip in chips.flatten().map(|entry| entry.path()) {
        if let Ok(target) = fs::canonicalize(chip.join("device")) {
            let found = target.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
            if found == device {
                return Ok(chip);
            }
            seen.push(found);
        }
    }
    seen.sort();
    Err(format!("no PWM chip {device} (this computer has: {})", if seen.is_empty() { "none".to_string() } else { seen.join(", ") }))
}

#[cfg(all(test, unix))]
mod tests {
    use super::*;

    /// A directory that looks like /sys/class/pwm with one exported channel.
    fn fake_sysfs(name: &str, period: &str, enable: &str) -> PathBuf {
        let base = std::env::temp_dir().join(format!("monarch-pwm-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&base);
        let root = base.join("class");
        for (chip, device) in [("pwmchip0", "32a0000.pwm"), ("pwmchip3", "3280000.pwm")] {
            let target = base.join("devices").join(device);
            fs::create_dir_all(&target).unwrap();
            fs::create_dir_all(root.join(chip).join("pwm0")).unwrap();
            std::os::unix::fs::symlink(&target, root.join(chip).join("device")).unwrap();
            for (file, value) in [("period", period), ("duty_cycle", "0"), ("enable", enable), ("polarity", "normal")] {
                fs::write(root.join(chip).join("pwm0").join(file), value).unwrap();
            }
        }
        root
    }

    #[test]
    fn finds_the_chip_by_address_and_writes_nanoseconds() {
        let root = fake_sysfs("find", "0", "0");
        let channel = root.join("pwmchip3/pwm0");
        let read = |file: &str| fs::read_to_string(channel.join(file)).unwrap();
        let mut pwm = SysfsPwm::open(&root, "3280000.pwm", 0, 50.0, 1500.0).unwrap();
        assert_eq!((read("period"), read("duty_cycle"), read("enable")), ("20000000".into(), "1500000".into(), "1".into()));
        pwm.set_pulse_us(1000.5).unwrap();
        assert_eq!(read("duty_cycle"), "1000500");
        assert!(pwm.set_pulse_us(20_000.0).is_err());
        assert!(pwm.set_pulse_us(f64::NAN).is_err());
        assert_eq!(fs::read_to_string(root.join("pwmchip0/pwm0/duty_cycle")).unwrap(), "0", "the other chip is untouched");
        let missing = SysfsPwm::open(&root, "32c0000.pwm", 0, 50.0, 1500.0).err().unwrap();
        assert!(missing.contains("3280000.pwm"), "{missing}");
        fs::remove_dir_all(root.parent().unwrap()).unwrap();
    }
}
