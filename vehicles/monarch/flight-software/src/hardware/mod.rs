//! The Jetson's outputs: gimbal and throttle servos on PWM, on/off valves on GPIO.
//!
//! `HardwareOutputs` is the flight binary's `ActuatorSink`. It drives what `hardware.toml` describes
//! and names what is missing, which blocks arming. Everything starts in its safe state (gimbal
//! centred, throttle closed, each valve where the file says), and returns to it when the sink is
//! dropped, a panic included. A crash that skips that (SIGKILL, power loss) leaves the last command
//! standing: only a watchdog in hardware can help there.
//!
//! Tested against files and mocks. No servo or valve has been driven with it.

pub mod config;
pub mod gpio;
pub mod pwm;

use crate::actuators::{ActuatorCommand, ActuatorSink};
use config::{Curve, HardwareConfig, Level, ServoConfig, ValveConfig, ValvePosition};
use gpio::{DigitalOutput, GpioLine};
use pwm::{PwmOutput, SysfsPwm, SYSFS_PWM};
use std::collections::BTreeMap;
use std::path::Path;

struct Servo {
    output: Box<dyn PwmOutput>,
    config: ServoConfig,
}

impl Servo {
    /// Move to a gimbal angle [deg] or valve opening [%].
    fn set(&mut self, command: f64) -> Result<(), String> {
        self.output.set_pulse_us(self.config.pulse_us.at(self.config.travel(command)))
    }
}

struct Valve {
    output: Box<dyn DigitalOutput>,
    open_when: Level,
    safe: ValvePosition,
}

impl Valve {
    fn set(&mut self, open: bool) -> Result<(), String> {
        self.output.set_high(level(self.open_when, open))
    }
}

fn level(open_when: Level, open: bool) -> bool {
    (open_when == Level::High) == open
}

/// Claims the pins. Tests put mocks here.
pub trait Pins {
    fn pwm(&mut self, servo: &ServoConfig, pulse_us: f64) -> Result<Box<dyn PwmOutput>, String>;
    fn gpio(&mut self, valve: &ValveConfig, high: bool) -> Result<Box<dyn DigitalOutput>, String>;
}

/// The pins of the computer this runs on.
pub struct LinuxPins;

impl Pins for LinuxPins {
    fn pwm(&mut self, servo: &ServoConfig, pulse_us: f64) -> Result<Box<dyn PwmOutput>, String> {
        Ok(Box::new(SysfsPwm::open(Path::new(SYSFS_PWM), &servo.pwm, servo.channel, servo.hz, pulse_us)?))
    }

    fn gpio(&mut self, valve: &ValveConfig, high: bool) -> Result<Box<dyn DigitalOutput>, String> {
        Ok(Box::new(GpioLine::open(&valve.chip, valve.line, high)?))
    }
}

/// The Orin's PWM pulse is a whole number of 256ths of its period (`pwm-tegra`, 8-bit duty).
const PWM_STEPS: f64 = 256.0;

#[derive(Default)]
pub struct HardwareOutputs {
    gimbal: [Option<Servo>; 2],
    throttle_opening: Option<Curve>,
    throttle: Vec<Servo>,
    valves: BTreeMap<String, Valve>,
    /// The operator holds RCS1, RCS2 open (ground checkout).
    rcs_held_open: [bool; 2],
    /// Outputs a flight needs that are not described or could not be claimed.
    missing: Vec<String>,
    /// First write that failed. Kept: an output that failed once is not trusted again.
    failed: Option<String>,
    /// For the operator at start-up.
    pub notes: Vec<String>,
}

impl HardwareOutputs {
    pub fn open(config: &HardwareConfig, pins: &mut dyn Pins) -> Self {
        let mut outputs = Self::default();
        for (i, (name, servo)) in [("theta", &config.gimbal.theta), ("phi", &config.gimbal.phi)].into_iter().enumerate() {
            outputs.gimbal[i] = outputs.claim_servo(&format!("gimbal {name} servo"), "deg", servo.as_ref(), pins);
        }
        match &config.throttle {
            None => outputs.missing.push("throttle valve is not in hardware.toml".to_string()),
            Some(throttle) => {
                outputs.throttle_opening = Some(throttle.opening_percent.clone());
                for (i, servo) in throttle.servos.iter().enumerate() {
                    if let Some(servo) = outputs.claim_servo(&format!("throttle servo {}", i + 1), "% opening", Some(servo), pins) {
                        outputs.throttle.push(servo);
                    }
                }
                // Servos that turn one valve together must not pull against each other.
                if outputs.throttle.len() < throttle.servos.len() {
                    outputs.throttle.clear();
                }
            }
        }
        for (tag, valve) in &config.valves {
            match pins.gpio(valve, level(valve.open_when, valve.safe == ValvePosition::Open)) {
                Ok(output) => {
                    outputs.valves.insert(tag.clone(), Valve { output, open_when: valve.open_when, safe: valve.safe });
                }
                // Every valve someone bothered to describe is needed.
                Err(e) => outputs.missing.push(format!("valve {tag}: {e}")),
            }
        }
        for tag in ["OMV", "RCS1", "RCS2"] {
            if !config.valves.contains_key(tag) {
                outputs.missing.push(format!("valve {tag} is not in hardware.toml"));
            }
        }
        outputs
    }

    fn claim_servo(&mut self, name: &str, unit: &str, servo: Option<&ServoConfig>, pins: &mut dyn Pins) -> Option<Servo> {
        let Some(servo) = servo else {
            self.missing.push(format!("{name} is not in hardware.toml"));
            return None;
        };
        // 0 is centred for the gimbal and closed for the throttle.
        match pins.pwm(servo, servo.pulse_us.at(0.0)) {
            Ok(output) => {
                let step = 1e6 / servo.hz / PWM_STEPS * match servo.linkage {
                    None => servo.pulse_us.input_per_output(),
                    Some(_) => servo.command_per_us(crate::vehicle::VehicleParameters::default().tvc.max_angle_rad.to_degrees()),
                };
                self.notes.push(format!("{name}: on {}, one step of the Jetson's PWM is {step:.2} {unit}", servo.pwm));
                Some(Servo { output, config: servo.clone() })
            }
            Err(e) => {
                self.missing.push(format!("{name}: {e}"));
                None
            }
        }
    }

    /// Why the vehicle must not be armed. Empty means every output a flight needs is there and works.
    pub fn faults(&self) -> Vec<String> {
        self.missing.iter().chain(&self.failed).cloned().collect()
    }

    /// Anything at all to hold in a safe state.
    pub fn any_connected(&self) -> bool {
        self.gimbal.iter().any(Option::is_some) || !self.throttle.is_empty() || !self.valves.is_empty()
    }

    pub fn connected_valves(&self) -> impl Iterator<Item = &str> {
        self.valves.keys().map(String::as_str)
    }

    fn note(&mut self, result: Result<(), String>) {
        if let Err(e) = result {
            if self.failed.is_none() {
                println!("[Error] {e}");
                self.failed = Some(e);
            }
        }
    }
}

/// `value`, or 0 (centred, closed) if it is not a number.
fn or_zero(value: f64) -> f64 {
    if value.is_finite() { value } else { 0.0 }
}

impl ActuatorSink for HardwareOutputs {
    fn apply(&mut self, command: &ActuatorCommand, _now: f64) {
        // Every output is written even if an earlier one failed.
        let mut results = Vec::new();
        for (servo, angle) in self.gimbal.iter_mut().zip([command.gimbal_theta, command.gimbal_phi]) {
            if let Some(servo) = servo {
                results.push(servo.set(or_zero(angle).to_degrees()));
            }
        }
        if let Some(opening) = &self.throttle_opening {
            let percent = opening.at(or_zero(command.thrust_n));
            for servo in &mut self.throttle {
                results.push(servo.set(percent));
            }
        }
        let [held1, held2] = self.rcs_held_open;
        for (tag, open) in [("RCS1", command.rcs > 0.5 || held1), ("RCS2", command.rcs < -0.5 || held2)] {
            if let Some(valve) = self.valves.get_mut(tag) {
                results.push(valve.set(open));
            }
        }
        results.into_iter().for_each(|r| self.note(r));
    }

    fn set_valves(&mut self, commanded: &BTreeMap<&'static str, bool>) {
        // The roll thrusters are written by `apply`.
        self.rcs_held_open = ["RCS1", "RCS2"].map(|tag| commanded.get(tag) == Some(&true));
        for (tag, open) in commanded.iter().filter(|(tag, _)| !tag.starts_with("RCS")) {
            if let Some(result) = self.valves.get_mut(*tag).map(|valve| valve.set(*open)) {
                self.note(result);
            }
        }
    }

    fn safe(&mut self, now: f64) {
        self.rcs_held_open = [false; 2];
        self.apply(&ActuatorCommand::SAFE, now);
        let results: Vec<_> = self.valves.values_mut().map(|v| v.set(v.safe == ValvePosition::Open)).collect();
        results.into_iter().for_each(|r| self.note(r));
    }
}

impl Drop for HardwareOutputs {
    fn drop(&mut self) {
        self.safe(0.0);
    }
}

#[cfg(test)]
mod tests;
