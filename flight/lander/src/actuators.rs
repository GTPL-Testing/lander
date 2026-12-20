//! Where the flight loop's commands go.
//!
//! TODO(hardware): there are no actuator drivers yet. A gimbal servo driver, a main throttle valve
//! driver (thrust in N to valve position needs a calibration table) and RCS valve drivers should each
//! implement `ActuatorSink`, and the flight binary should use them instead of `LoggingActuatorSink`.

/// One tick's actuator command, after the FSM's slew and absolute limits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ActuatorCommand {
    /// Gimbal angles [rad].
    pub gimbal_theta: f64,
    pub gimbal_phi: f64,
    /// Main engine thrust [N].
    pub thrust_n: f64,
    /// RCS roll command: +1 one thruster, -1 the other, 0 both closed.
    pub rcs: f64,
}

impl ActuatorCommand {
    /// Gimbal centred, engine off, RCS closed.
    pub const SAFE: ActuatorCommand = ActuatorCommand { gimbal_theta: 0.0, gimbal_phi: 0.0, thrust_n: 0.0, rcs: 0.0 };

    /// From `FlightStateMachine::step`'s output; `None` (terminated) is the safe command.
    pub fn from_step(output: Option<[f64; 4]>) -> Self {
        match output {
            Some([gimbal_theta, gimbal_phi, thrust_n, rcs]) => ActuatorCommand { gimbal_theta, gimbal_phi, thrust_n, rcs },
            None => Self::SAFE,
        }
    }
}

/// Something that drives (or stands in for) the actuators.
pub trait ActuatorSink {
    /// Apply this tick's command at mission time `now` [s].
    fn apply(&mut self, command: &ActuatorCommand, now: f64);
    /// Put every actuator in its safe state (on termination, landing and shutdown).
    fn safe(&mut self, now: f64) {
        self.apply(&ActuatorCommand::SAFE, now);
    }
}

/// Records commands instead of driving hardware. The flight binary uses it until drivers exist.
/// Prints a line whenever the command changes by more than a small amount, at most every
/// `print_interval_s`.
pub struct LoggingActuatorSink {
    pub print_interval_s: f64,
    last: Option<ActuatorCommand>,
    last_print: f64,
    /// Number of commands received.
    pub count: u64,
}

impl LoggingActuatorSink {
    pub fn new() -> Self {
        Self { print_interval_s: 1.0, last: None, last_print: f64::NEG_INFINITY, count: 0 }
    }

    pub fn last(&self) -> Option<ActuatorCommand> {
        self.last
    }
}

impl Default for LoggingActuatorSink {
    fn default() -> Self {
        Self::new()
    }
}

impl ActuatorSink for LoggingActuatorSink {
    fn apply(&mut self, command: &ActuatorCommand, now: f64) {
        self.count += 1;
        let changed = self.last.is_none_or(|last| {
            (last.gimbal_theta - command.gimbal_theta).abs() > 1e-3
                || (last.gimbal_phi - command.gimbal_phi).abs() > 1e-3
                || (last.thrust_n - command.thrust_n).abs() > 1.0
                || last.rcs != command.rcs
        });
        if changed && now - self.last_print >= self.print_interval_s {
            self.last_print = now;
            println!(
                "[actuators: not connected] t={:.3}s gimbal=({:.2}, {:.2}) deg thrust={:.1} N rcs={}",
                now,
                command.gimbal_theta.to_degrees(),
                command.gimbal_phi.to_degrees(),
                command.thrust_n,
                command.rcs
            );
        }
        self.last = Some(*command);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn terminated_step_output_is_the_safe_command() {
        assert_eq!(ActuatorCommand::from_step(None), ActuatorCommand::SAFE);
        let c = ActuatorCommand::from_step(Some([0.1, -0.1, 700.0, 1.0]));
        assert_eq!(c, ActuatorCommand { gimbal_theta: 0.1, gimbal_phi: -0.1, thrust_n: 700.0, rcs: 1.0 });
    }

    #[test]
    fn logging_sink_records_and_safes() {
        let mut sink = LoggingActuatorSink::new();
        sink.apply(&ActuatorCommand { gimbal_theta: 0.1, gimbal_phi: 0.0, thrust_n: 700.0, rcs: 0.0 }, 1.0);
        assert_eq!(sink.last().unwrap().thrust_n, 700.0);
        sink.safe(2.0);
        assert_eq!(sink.last(), Some(ActuatorCommand::SAFE));
        assert_eq!(sink.count, 2);
    }
}
