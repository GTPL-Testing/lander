use monoprop_common::ActuatorCommand;
use teensy4_bsp as bsp;

use bsp::board;
use bsp::hal::flexpwm::{self, ClockSelect, LoadMode, PairOperation, Prescaler};
use bsp::hal::iomuxc;
use bsp::pins::common::{P2, P3, P7, P8};

pub const MONOPROP_ESC_LEFT_PIN: u8 = 2;
pub const MONOPROP_ESC_RIGHT_PIN: u8 = 3;
pub const MONOPROP_TVC_X_PIN: u8 = 8;
pub const MONOPROP_TVC_Y_PIN: u8 = 7;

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

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TvcServoConfig {
    pub frame_hz: u32,
    pub min_pulse_us: u16,
    pub max_pulse_us: u16,
    pub neutral_pulse_us: u16,
    pub us_per_deg: f32,
    pub max_angle_deg: f32,
    pub x_inverted: bool,
    pub y_inverted: bool,
    pub x_trim_us: i16,
    pub y_trim_us: i16,
    pub prescaler: Prescaler,
}

impl Default for TvcServoConfig {
    fn default() -> Self {
        Self {
            frame_hz: 50,
            min_pulse_us: 900,
            max_pulse_us: 2_100,
            neutral_pulse_us: 1_500,
            us_per_deg: 10.0,
            max_angle_deg: 30.0,
            x_inverted: false,
            y_inverted: false,
            x_trim_us: 0,
            y_trim_us: 0,
            prescaler: Prescaler::Prescaler128,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TvcAnglesDeg {
    pub x_deg: f32,
    pub y_deg: f32,
}

impl TvcAnglesDeg {
    pub const fn zero() -> Self {
        Self {
            x_deg: 0.0,
            y_deg: 0.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TvcPulsePair {
    pub x_us: u16,
    pub y_us: u16,
}

impl TvcPulsePair {
    pub const fn neutral(pulse_us: u16) -> Self {
        Self {
            x_us: pulse_us,
            y_us: pulse_us,
        }
    }
}

pub struct DualServoPwm<PinA, PinB, const N: u8, const M: u8> {
    pwm: flexpwm::Pwm<N>,
    submodule: flexpwm::Submodule<N, M>,
    x_output: flexpwm::Output<PinA>,
    y_output: flexpwm::Output<PinB>,
    config: TvcServoConfig,
    cycle_counts: i16,
    last_angles: TvcAnglesDeg,
    last_pulses: TvcPulsePair,
}

impl<PinA, PinB, const N: u8, const M: u8> DualServoPwm<PinA, PinB, N, M>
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
        x_pin: PinA,
        y_pin: PinB,
        config: TvcServoConfig,
    ) -> Self {
        let cycle_counts = servo_counts_per_cycle(config);
        let last_pulses = TvcPulsePair::neutral(config.neutral_pulse_us);
        let mut this = Self {
            pwm,
            submodule,
            x_output: flexpwm::Output::new_a(x_pin),
            y_output: flexpwm::Output::new_b(y_pin),
            config,
            cycle_counts,
            last_angles: TvcAnglesDeg::zero(),
            last_pulses,
        };

        this.configure_submodule();
        this.write_pulses(last_pulses);
        this
    }

    pub fn config(&self) -> TvcServoConfig {
        self.config
    }

    pub fn last_angles(&self) -> TvcAnglesDeg {
        self.last_angles
    }

    pub fn last_pulses(&self) -> TvcPulsePair {
        self.last_pulses
    }

    pub fn neutral(&mut self) {
        self.set_angles_deg(TvcAnglesDeg::zero());
    }

    pub fn set_angles_deg(&mut self, angles: TvcAnglesDeg) {
        let clamped_x = angles
            .x_deg
            .clamp(-self.config.max_angle_deg, self.config.max_angle_deg);
        let clamped_y = angles
            .y_deg
            .clamp(-self.config.max_angle_deg, self.config.max_angle_deg);

        let x_dir = if self.config.x_inverted {
            -1.0
        } else {
            1.0
        };
        let y_dir = if self.config.y_inverted {
            -1.0
        } else {
            1.0
        };

        let x_pulse = (self.config.neutral_pulse_us as f32)
            + (self.config.x_trim_us as f32)
            + x_dir * clamped_x * self.config.us_per_deg;
        let y_pulse = (self.config.neutral_pulse_us as f32)
            + (self.config.y_trim_us as f32)
            + y_dir * clamped_y * self.config.us_per_deg;

        let pulses = TvcPulsePair {
            x_us: (x_pulse + 0.5) as u16,
            y_us: (y_pulse + 0.5) as u16,
        };

        self.set_pulses(pulses);
        self.last_angles = TvcAnglesDeg {
            x_deg: clamped_x,
            y_deg: clamped_y,
        };
    }

    pub fn set_radians(&mut self, gimbal_rad: [f32; 2]) {
        const RAD_TO_DEG: f32 = 180.0 / core::f32::consts::PI;
        self.set_angles_deg(TvcAnglesDeg {
            x_deg: gimbal_rad[0] * RAD_TO_DEG,
            y_deg: gimbal_rad[1] * RAD_TO_DEG,
        });
    }

    pub fn set_pulses(&mut self, pulses: TvcPulsePair) {
        let clamped = TvcPulsePair {
            x_us: pulses
                .x_us
                .clamp(self.config.min_pulse_us, self.config.max_pulse_us),
            y_us: pulses
                .y_us
                .clamp(self.config.min_pulse_us, self.config.max_pulse_us),
        };

        self.write_pulses(clamped);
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

        self.x_output.set_output_enable(&mut self.pwm, true);
        self.y_output.set_output_enable(&mut self.pwm, true);
        self.submodule.set_load_ok(&mut self.pwm);
        self.submodule.set_running(&mut self.pwm, true);
    }

    fn write_pulses(&mut self, pulses: TvcPulsePair) {
        let x_counts = servo_pulse_to_counts(self.config, pulses.x_us);
        let y_counts = servo_pulse_to_counts(self.config, pulses.y_us);

        self.x_output
            .set_turn_on(&self.submodule, -(x_counts / 2));
        self.x_output
            .set_turn_off(&self.submodule, x_counts / 2);
        self.y_output
            .set_turn_on(&self.submodule, -(y_counts / 2));
        self.y_output
            .set_turn_off(&self.submodule, y_counts / 2);
        self.submodule.set_load_ok(&mut self.pwm);
    }
}

pub type MonopropTvcActuators = DualServoPwm<P8, P7, 1, 3>;

pub fn monoprop_tvc_actuators(
    flexpwm1: (flexpwm::Pwm<1>, flexpwm::Submodules<1>),
    x_pin: P8,
    y_pin: P7,
) -> MonopropTvcActuators {
    let (pwm, (_, _, _, submodule)) = flexpwm1;
    DualServoPwm::new(pwm, submodule, x_pin, y_pin, TvcServoConfig::default())
}

impl ActuatorInterface for MonopropTvcActuators {
    fn init(&mut self) {
        self.neutral();
    }

    fn apply(&mut self, command: ActuatorCommand) {
        self.set_radians(command.gimbal_rad);
    }
}

fn servo_counts_per_cycle(config: TvcServoConfig) -> i16 {
    let pwm_hz = board::IPG_FREQUENCY / config.prescaler.divider();
    let counts = (pwm_hz / config.frame_hz) as i32;
    assert!(counts > 0);
    assert!(counts <= i16::MAX as i32);
    counts as i16
}

fn servo_pulse_to_counts(config: TvcServoConfig, pulse_us: u16) -> i16 {
    let pwm_hz = board::IPG_FREQUENCY / config.prescaler.divider();
    let counts = ((pwm_hz as u64) * (pulse_us as u64) / 1_000_000_u64) as i32;
    assert!(counts > 0);
    assert!(counts < servo_counts_per_cycle(config) as i32);
    counts as i16
}
