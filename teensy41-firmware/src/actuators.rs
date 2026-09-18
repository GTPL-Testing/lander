use monoprop_common::ActuatorCommand;

pub trait ActuatorInterface {
    fn init(&mut self) {}
    fn apply(&mut self, command: ActuatorCommand);
}

#[derive(Default)]
pub struct NullActuators;

impl ActuatorInterface for NullActuators {
    fn apply(&mut self, _command: ActuatorCommand) {}
}
