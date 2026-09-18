use monoprop_common::ActuatorCommand;
use teensy4_bsp as bsp;

use bsp::board;
use bsp::hal::flexpwm::{self, ClockSelect, LoadMode, PairOperation, Prescaler};
use bsp::hal::iomuxc;
use bsp::pins::common::{P2, P3};

pub const MONOPROP_ESC_LEFT_PIN: u8 = 2;
pub const MONOPROP_ESC_RIGHT_PIN: u8 = 3;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EscPwmConfig {
    pub frame_hz: u32,
    pub min_pulse_us: u16,
    pub max_pulse_us: u16,
    pub idle_pulse_us: u16,
    pub prescaler: Prescaler,
}

impl Default for EscPwmConfig {
    fn default() -> Self {
        Self {
            frame_hz: 50,
            min_pulse_us: 1_000,
            max_pulse_us: 2_000,
            idle_pulse_us: 1_000,
            prescaler: Prescaler::Prescaler128,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EscPairCommand {
    pub left_norm: f32,
    pub right_norm: f32,
}

impl EscPairCommand {
    pub const fn mirrored(thrust_norm: f32) -> Self {
        Self {
            left_norm: thrust_norm,
            right_norm: thrust_norm,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EscPulsePair {
    pub left_us: u16,
    pub right_us: u16,
}

impl EscPulsePair {
    pub const fn mirrored(pulse_us: u16) -> Self {
        Self {
            left_us: pulse_us,
            right_us: pulse_us,
        }
    }
}

pub struct DualEscPwm<PinA, PinB, const N: u8, const M: u8> {
    pwm: flexpwm::Pwm<N>,
    submodule: flexpwm::Submodule<N, M>,
    left_output: flexpwm::Output<PinA>,
    right_output: flexpwm::Output<PinB>,
    config: EscPwmConfig,
    cycle_counts: i16,
    last_pair: EscPairCommand,
    last_pulses: EscPulsePair,
}

impl<PinA, PinB, const N: u8, const M: u8> DualEscPwm<PinA, PinB, N, M>
where
    PinA: iomuxc::flexpwm::Pin<
        Module = iomuxc::consts::Const<N>,
        Output = iomuxc::flexpwm::A,
        Submodule = iomuxc::consts::Const<M>,
    >,
    PinB: iomuxc::flexpwm::Pin<
        Module = iomuxc::consts::Const<N>,
        Output = iomuxc::flexpwm::B,
        Submodule = iomuxc::consts::Const<M>,
    >,
{
    pub fn new(
        pwm: flexpwm::Pwm<N>,
        submodule: flexpwm::Submodule<N, M>,
        left_pin: PinA,
        right_pin: PinB,
        config: EscPwmConfig,
    ) -> Self {
        let cycle_counts = pwm_counts_per_cycle(config);
        let last_pulses = EscPulsePair::mirrored(config.idle_pulse_us);
        let mut this = Self {
            pwm,
            submodule,
            left_output: flexpwm::Output::new_a(left_pin),
            right_output: flexpwm::Output::new_b(right_pin),
            config,
            cycle_counts,
            last_pair: EscPairCommand::mirrored(0.0),
            last_pulses,
        };

        this.configure_submodule();
        this.write_pulses(last_pulses);
        this
    }

    pub fn config(&self) -> EscPwmConfig {
        self.config
    }

    pub fn last_pair(&self) -> EscPairCommand {
        self.last_pair
    }

    pub fn last_pulses(&self) -> EscPulsePair {
        self.last_pulses
    }

    pub fn idle(&mut self) {
        self.set_pulse_pair(EscPulsePair::mirrored(self.config.idle_pulse_us));
        self.last_pair = EscPairCommand::mirrored(0.0);
    }

    pub fn set_normalized_pair(&mut self, command: EscPairCommand) {
        let pair = EscPairCommand {
            left_norm: command.left_norm.clamp(0.0, 1.0),
            right_norm: command.right_norm.clamp(0.0, 1.0),
        };
        let pulses = EscPulsePair {
            left_us: pulse_from_norm(self.config, pair.left_norm),
            right_us: pulse_from_norm(self.config, pair.right_norm),
        };

        self.write_pulses(pulses);
        self.last_pair = pair;
        self.last_pulses = pulses;
    }

    pub fn set_pulse_pair(&mut self, pulses: EscPulsePair) {
        let clamped = EscPulsePair {
            left_us: pulses
                .left_us
                .clamp(self.config.min_pulse_us, self.config.max_pulse_us),
            right_us: pulses
                .right_us
                .clamp(self.config.min_pulse_us, self.config.max_pulse_us),
        };

        self.write_pulses(clamped);
        self.last_pair = EscPairCommand {
            left_norm: norm_from_pulse(self.config, clamped.left_us),
            right_norm: norm_from_pulse(self.config, clamped.right_us),
        };
        self.last_pulses = clamped;
    }

    fn configure_submodule(&mut self) {
        let half_cycle = self.cycle_counts / 2;

        self.submodule.set_debug_enable(true);
        self.submodule.set_wait_enable(true);
        self.submodule.set_clock_select(ClockSelect::Ipg);
        self.submodule.set_prescaler(self.config.prescaler);
        self.submodule
            .set_pair_operation(PairOperation::Independent);
        self.submodule.set_load_mode(LoadMode::reload_full());
        self.submodule.set_load_frequency(1);
        self.submodule
            .set_initial_count(&self.pwm, -half_cycle);
        self.submodule
            .set_value(flexpwm::FULL_RELOAD_VALUE_REGISTER, half_cycle);

        self.left_output.set_output_enable(&mut self.pwm, true);
        self.right_output.set_output_enable(&mut self.pwm, true);
        self.submodule.set_load_ok(&mut self.pwm);
        self.submodule.set_running(&mut self.pwm, true);
    }

    fn write_pulses(&mut self, pulses: EscPulsePair) {
        let left_counts = pulse_to_counts(self.config, pulses.left_us);
        let right_counts = pulse_to_counts(self.config, pulses.right_us);

        self.left_output
            .set_turn_on(&self.submodule, -(left_counts / 2));
        self.left_output
            .set_turn_off(&self.submodule, left_counts / 2);
        self.right_output
            .set_turn_on(&self.submodule, -(right_counts / 2));
        self.right_output
            .set_turn_off(&self.submodule, right_counts / 2);
        self.submodule.set_load_ok(&mut self.pwm);
    }
}

pub type MonopropEscActuators = DualEscPwm<P2, P3, 4, 2>;

pub fn monoprop_esc_actuators(
    flexpwm4: (flexpwm::Pwm<4>, flexpwm::Submodules<4>),
    left_pin: P2,
    right_pin: P3,
) -> MonopropEscActuators {
    let (pwm, (_, _, submodule, _)) = flexpwm4;
    DualEscPwm::new(pwm, submodule, left_pin, right_pin, EscPwmConfig::default())
}

pub trait ActuatorInterface {
    fn init(&mut self) {}
    fn apply(&mut self, command: ActuatorCommand);
}

#[derive(Default)]
pub struct NullActuators;

impl ActuatorInterface for NullActuators {
    fn apply(&mut self, _command: ActuatorCommand) {}
}

impl ActuatorInterface for MonopropEscActuators {
    fn init(&mut self) {
        self.idle();
    }

    fn apply(&mut self, command: ActuatorCommand) {
        // The shared flight-core contract currently exposes one collective thrust
        // command. We mirror it into both ESCs and keep differential mixing as a
        // later actuator-layer extension.
        self.set_normalized_pair(EscPairCommand::mirrored(command.thrust_norm));
    }
}

fn pwm_counts_per_cycle(config: EscPwmConfig) -> i16 {
    let pwm_hz = board::IPG_FREQUENCY / config.prescaler.divider();
    let counts = (pwm_hz / config.frame_hz) as i32;
    assert!(counts > 0);
    assert!(counts <= i16::MAX as i32);
    counts as i16
}

fn pulse_to_counts(config: EscPwmConfig, pulse_us: u16) -> i16 {
    let pwm_hz = board::IPG_FREQUENCY / config.prescaler.divider();
    let counts = ((pwm_hz as u64) * (pulse_us as u64) / 1_000_000_u64) as i32;
    assert!(counts > 0);
    assert!(counts < pwm_counts_per_cycle(config) as i32);
    counts as i16
}

fn pulse_from_norm(config: EscPwmConfig, thrust_norm: f32) -> u16 {
    let span = (config.max_pulse_us - config.min_pulse_us) as f32;
    let pulse = (config.min_pulse_us as f32) + thrust_norm.clamp(0.0, 1.0) * span;
    (pulse + 0.5) as u16
}

fn norm_from_pulse(config: EscPwmConfig, pulse_us: u16) -> f32 {
    let span = (config.max_pulse_us - config.min_pulse_us) as f32;
    if span <= 0.0 {
        return 0.0;
    }

    ((pulse_us.saturating_sub(config.min_pulse_us)) as f32 / span).clamp(0.0, 1.0)
}
