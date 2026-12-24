use super::*;
use std::sync::{Arc, Mutex};

/// Last value written to each pin, by name.
type Written = Arc<Mutex<BTreeMap<String, f64>>>;

#[derive(Default)]
struct MockPins {
    written: Written,
    /// Claiming a pin with this in its name fails; writing to it later fails too.
    broken: Option<&'static str>,
    fails_later: Option<&'static str>,
}

struct MockPin {
    name: String,
    written: Written,
    fails: bool,
}

impl MockPin {
    fn write(&self, value: f64) -> Result<(), String> {
        if self.fails {
            return Err(format!("{} failed", self.name));
        }
        self.written.lock().unwrap().insert(self.name.clone(), value);
        Ok(())
    }
}

impl PwmOutput for MockPin {
    fn set_pulse_us(&mut self, pulse_us: f64) -> Result<(), String> {
        self.write(pulse_us)
    }
}

impl DigitalOutput for MockPin {
    fn set_high(&mut self, high: bool) -> Result<(), String> {
        self.write(high as u8 as f64)
    }
}

impl MockPins {
    fn claim(&self, name: String, value: f64) -> Result<Box<MockPin>, String> {
        if self.broken.is_some_and(|b| name.contains(b)) {
            return Err(format!("{name} is not there"));
        }
        self.written.lock().unwrap().insert(name.clone(), value);
        let fails = self.fails_later.is_some_and(|b| name.contains(b));
        Ok(Box::new(MockPin { name, written: self.written.clone(), fails }))
    }
}

impl Pins for MockPins {
    fn pwm(&mut self, servo: &ServoConfig, pulse_us: f64) -> Result<Box<dyn PwmOutput>, String> {
        Ok(self.claim(servo.pwm.clone(), pulse_us)?)
    }
    fn gpio(&mut self, valve: &ValveConfig, high: bool) -> Result<Box<dyn DigitalOutput>, String> {
        Ok(self.claim(format!("line{}", valve.line), high as u8 as f64)?)
    }
}

/// Made-up numbers.
const COMPLETE: &str = r#"
[gimbal.theta]
pwm = "a.pwm"
hz = 50
pulse_us = [[-20, 1000], [0, 1500], [20, 2000]]
[gimbal.phi]
pwm = "b.pwm"
hz = 50
pulse_us = [[-20, 2000], [20, 1100]]
[throttle]
opening_percent = [[0, 0], [400, 30], [1000, 80]]
servos = [
    { pwm = "c.pwm", hz = 333, pulse_us = [[0, 1200], [100, 2200]] },
    { pwm = "c.pwm", channel = 1, hz = 333, pulse_us = [[0, 2100], [100, 1100]] },
]
[valves]
OMV = { chip = "/dev/gpiochip0", line = 1, open_when = "high", safe = "closed" }
O-VNT = { chip = "/dev/gpiochip0", line = 2, open_when = "low", safe = "open" }
RCS1 = { chip = "/dev/gpiochip0", line = 3, open_when = "high", safe = "closed" }
RCS2 = { chip = "/dev/gpiochip0", line = 4, open_when = "low", safe = "closed" }
"#;

fn parse(text: &str) -> Result<HardwareConfig, String> {
    HardwareConfig::parse(text, 15.0, 1000.0)
}

fn command(theta_deg: f64, phi_deg: f64, thrust_n: f64, rcs: f64) -> ActuatorCommand {
    ActuatorCommand { gimbal_theta: theta_deg.to_radians(), gimbal_phi: phi_deg.to_radians(), thrust_n, rcs }
}

#[test]
fn the_file_in_the_repo_loads_and_blocks_arming_on_everything_unrecorded() {
    let config = parse(include_str!("../../../hardware.toml")).unwrap();
    let outputs = HardwareOutputs::open(&config, &mut MockPins::default());
    assert!(!outputs.any_connected());
    let faults = outputs.faults().join("; ");
    for part in ["gimbal theta", "gimbal phi", "throttle", "OMV", "RCS1", "RCS2"] {
        assert!(faults.contains(part), "{faults}");
    }
}

#[test]
fn commands_become_pulses_and_levels_and_end_safe() {
    let mut pins = MockPins::default();
    let written = pins.written.clone();
    let get = |name: &str| written.lock().unwrap()[name];
    // Both throttle servos share a mock name; keep only the first.
    let text = COMPLETE.replace("    { pwm = \"c.pwm\", channel = 1, hz = 333, pulse_us = [[0, 2100], [100, 1100]] },\n", "");
    let mut outputs = HardwareOutputs::open(&parse(&text).unwrap(), &mut pins);
    assert!(outputs.faults().is_empty(), "{:?}", outputs.faults());
    let safe = [("a.pwm", 1500.0), ("b.pwm", 1550.0), ("c.pwm", 1200.0), ("line1", 0.0), ("line2", 0.0), ("line3", 0.0), ("line4", 1.0)];
    safe.iter().for_each(|(name, value)| assert!((get(name) - value).abs() < 1e-9, "{name} starts at {}", get(name)));

    outputs.apply(&command(10.0, -20.0, 700.0, 1.0), 0.0);
    outputs.set_valves(&BTreeMap::from([("OMV", true), ("O-VNT", false), ("IG-V", true)]));
    // 700 N is halfway from 30 to 80 %.
    for (name, value) in [("a.pwm", 1750.0), ("b.pwm", 2000.0), ("c.pwm", 1750.0), ("line1", 1.0), ("line2", 1.0), ("line3", 1.0), ("line4", 1.0)] {
        assert!((get(name) - value).abs() < 1e-9, "{name} is {}", get(name));
    }
    outputs.apply(&command(0.0, 0.0, 700.0, -1.0), 0.0);
    assert_eq!((get("line3"), get("line4")), (0.0, 0.0));
    outputs.apply(&command(f64::NAN, 0.0, f64::NAN, f64::NAN), 0.0);
    assert_eq!((get("a.pwm"), get("c.pwm"), get("line4")), (1500.0, 1200.0, 1.0));

    outputs.set_valves(&BTreeMap::from([("RCS1", true), ("OMV", true)]));
    outputs.apply(&command(10.0, 10.0, 900.0, 0.0), 0.0);
    assert_eq!((get("line1"), get("line3"), get("line4")), (1.0, 1.0, 1.0));
    drop(outputs);
    safe.iter().for_each(|(name, value)| assert!((get(name) - value).abs() < 1e-9, "{name} ends at {}", get(name)));
}

#[test]
fn a_missing_pin_and_a_failed_write_are_faults_and_the_rest_still_works() {
    let config = parse(COMPLETE).unwrap();
    let outputs = HardwareOutputs::open(&config, &mut MockPins { broken: Some("line3"), ..Default::default() });
    assert_eq!(outputs.faults(), ["valve RCS1: line3 is not there"]);

    // One of two linked throttle servos is missing: neither is driven.
    let mut pins = MockPins { broken: Some("c.pwm"), ..Default::default() };
    let mut single = config.clone();
    single.throttle.as_mut().unwrap().servos[0].pwm = "d.pwm".to_string();
    let written = pins.written.clone();
    let mut outputs = HardwareOutputs::open(&single, &mut pins);
    assert_eq!(outputs.faults().len(), 1);
    outputs.apply(&command(0.0, 0.0, 1000.0, 0.0), 0.0);
    assert_eq!(written.lock().unwrap()["d.pwm"], 1200.0);

    let mut pins = MockPins { fails_later: Some("a.pwm"), ..Default::default() };
    let written = pins.written.clone();
    let mut outputs = HardwareOutputs::open(&config, &mut pins);
    assert!(outputs.faults().is_empty());
    outputs.apply(&command(5.0, 0.0, 1000.0, 1.0), 0.0);
    assert_eq!(outputs.faults(), ["a.pwm failed"]);
    assert_eq!(written.lock().unwrap()["line3"], 1.0);
}

#[test]
fn mistakes_in_the_file_are_refused() {
    let refused = |from: &str, to: &str| {
        assert!(COMPLETE.contains(from));
        parse(&COMPLETE.replacen(from, to, 1)).expect_err(to)
    };
    assert!(refused("[-20, 1000]", "[-10, 1000]").contains("cover"));
    assert!(refused("[0, 1500]", "[0, 2500]").contains("rise"));
    assert!(refused("[0, 0], [400", "[0, 10], [400").contains("closed for no thrust"));
    assert!(refused("[1000, 80]", "[900, 80]").contains("cover"));
    assert!(refused("channel = 1, ", "").contains("used twice"));
    assert!(refused("line = 2", "line = 1").contains("used twice"));
    assert!(refused("hz = 333", "hz = 500").contains("do not fit"));
    assert!(refused("OMV =", "OMW =").contains("OMW"));
    assert!(refused("safe = \"closed\" }\nRCS2", "safe = \"open\" }\nRCS2").contains("RCS1"));
    assert!(refused("open_when = \"high\", ", "").contains("open_when"));
    assert!(parse("[navigation]\nvn300_mounting = [[1, 0, 0], [0, 1, 0], [0, 0, -1]]").is_err());
    assert!(parse("[navigation]\nmag_field_enu_t = [-2.0, 22.0, -44.3]").is_err());
}

#[test]
fn a_linkage_turns_the_gimbal_angle_into_travel() {
    let theta = "pulse_us = [[-20, 1000], [0, 1500], [20, 2000]]";
    let with = |text: &str| parse(&COMPLETE.replace("    { pwm = \"c.pwm\", channel = 1, hz = 333, pulse_us = [[0, 2100], [100, 1100]] },\n", "").replace(theta, text));
    // Extension of a long actuator on a 60 mm arm: 60 sin(10 deg) = 10.419 mm, at 20 us per mm.
    let linear = "pulse_us = [[-20, 1100], [20, 1900]]\nlinkage = { kind = \"linear\", gimbal_arm_mm = 60 }";
    for (text, expected) in [(linear.to_string(), 1708.38), (format!("{linear}\nmirrored = true"), 1291.62)] {
        let mut pins = MockPins::default();
        let written = pins.written.clone();
        let mut outputs = HardwareOutputs::open(&with(&text).unwrap(), &mut pins);
        assert_eq!(written.lock().unwrap()["a.pwm"], 1500.0);
        outputs.apply(&command(10.0, 0.0, 0.0, 0.0), 0.0);
        let pulse = written.lock().unwrap()["a.pwm"];
        assert!((pulse - expected).abs() < 0.01, "{pulse}");
        // One PWM step at 50 Hz is 78.1 us, 3.9 mm, and at 15 deg a mm turns the most.
        assert!(outputs.notes[0].contains("3.86 deg"), "{}", outputs.notes[0]);
    }
    for (bad, why) in [
        // 60 sin(15 deg) = 15.5 mm.
        ("pulse_us = [[-15, 1100], [15, 1900]]\nlinkage = { kind = \"linear\", gimbal_arm_mm = 60 }", "travel from -15.53 to 15.53"),
        ("pulse_us = [[-90, 1100], [90, 1900]]\nlinkage = { kind = \"servo\", gimbal_arm_mm = 60, horn_mm = 10, rod_mm = 80 }", "does not reach"),
        ("pulse_us = [[-20, 1100], [20, 1900]]\nmirrored = true", "mirrored needs a linkage"),
    ] {
        let error = with(bad).unwrap_err();
        assert!(error.contains(why), "{error}");
    }
    let throttle = COMPLETE.replace("pulse_us = [[0, 1200], [100, 2200]]", "pulse_us = [[0, 1200], [100, 2200]], linkage = { kind = \"linear\", gimbal_arm_mm = 60 }");
    assert!(parse(&throttle).unwrap_err().contains("for the gimbal"));
}
