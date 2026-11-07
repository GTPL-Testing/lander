use monoprop_common::{ActuatorCommand, MAX_TVC_GIMBAL_DEG};
use teensy4_bsp as bsp;

use bsp::board;
use bsp::hal::flexpwm::{self, ClockSelect, LoadMode, PairOperation, Prescaler};
use bsp::hal::iomuxc;
use bsp::pins::common::{P2, P3, P7, P8};

pub const MONOPROP_ESC_LEFT_PIN: u8 = 2;
pub const MONOPROP_ESC_RIGHT_PIN: u8 = 3;
pub const MONOPROP_TVC_X_PIN: u8 = 8;
pub const MONOPROP_TVC_Y_PIN: u8 = 7;
pub const MONOPROP_TVC_MAX_ANGLE_DEG: f32 = MAX_TVC_GIMBAL_DEG;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EscPwmConfig {
    pub frame_hz: u32,
    pub min_pulse_us: u16,
    pub max_pulse_us: u16,
    pub idle_pulse_us: u16,
    pub trim_offset_norm: f32,
    pub differential_gain: f32,
    pub prescaler: Prescaler,
}

impl Default for EscPwmConfig {
    fn default() -> Self {
        Self {
            frame_hz: 50,
            min_pulse_us: 1_000,
            max_pulse_us: 2_000,
            idle_pulse_us: 1_000,
            trim_offset_norm: 0.0,
            differential_gain: 0.0,
            prescaler: Prescaler::Prescaler128,
        }
    }
}

impl EscPwmConfig {
    pub fn mix_command(&self, thrust_norm: f32, yaw_rate_cmd_rps: f32) -> EscPairCommand {
        let thrust = if thrust_norm.is_finite() {
            thrust_norm.clamp(0.0, 1.0)
        } else {
            0.0
        };
        if thrust <= 0.0 {
            return EscPairCommand::mirrored(0.0);
        }

        let yaw_cmd = if yaw_rate_cmd_rps.is_finite() {
            yaw_rate_cmd_rps
        } else {
            0.0
        };
        let trim = if self.trim_offset_norm.is_finite() {
            self.trim_offset_norm
        } else {
            0.0
        };
        let gain = if self.differential_gain.is_finite() {
            self.differential_gain
        } else {
            0.0
        };
        let diff = trim + gain * yaw_cmd;
        EscPairCommand::mixed(thrust, diff)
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

    pub fn mixed(thrust_norm: f32, differential_norm: f32) -> Self {
        let base = if thrust_norm.is_finite() {
            thrust_norm.clamp(0.0, 1.0)
        } else {
            0.0
        };
        if base <= 0.0 {
            return Self::mirrored(0.0);
        }
        let diff = if differential_norm.is_finite() {
            differential_norm
        } else {
            0.0
        };
        Self {
            left_norm: (base - diff).clamp(0.0, 1.0),
            right_norm: (base + diff).clamp(0.0, 1.0),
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

    pub fn set_trim_and_differential(&mut self, trim_offset_norm: f32, differential_gain: f32) {
        self.config.trim_offset_norm = trim_offset_norm;
        self.config.differential_gain = differential_gain;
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
        let left = if command.left_norm.is_finite() {
            command.left_norm.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let right = if command.right_norm.is_finite() {
            command.right_norm.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let pair = EscPairCommand {
            left_norm: left,
            right_norm: right,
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

        self.submodule.clear_load_ok(&mut self.pwm);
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
        let pair = self
            .config
            .mix_command(command.thrust_norm, command.body_rate_cmd_rps[2]);
        if pair.left_norm <= 0.0 && pair.right_norm <= 0.0 {
            self.idle();
        } else {
            self.set_normalized_pair(pair);
        }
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

pub use crate::config::{
    TVC_GIMBAL_ARM_LENGTH_MM as MONOPROP_TVC_DEFAULT_GIMBAL_ARM_MM,
    TVC_MAX_SERVO_HORN_DEG as MONOPROP_TVC_MAX_SERVO_HORN_DEG,
    TVC_SERVO_FRAME_HZ,
    TVC_SERVO_MAX_PULSE_US, TVC_SERVO_MIN_PULSE_US, TVC_SERVO_NEUTRAL_PULSE_US,
    TVC_SERVO_US_PER_DEG, TVC_X_INVERTED, TVC_X_PUSHROD_LENGTH_MM, TVC_X_SERVO_HORN_LENGTH_MM,
    TVC_X_TRIM_US, TVC_Y_INVERTED, TVC_Y_PUSHROD_LENGTH_MM, TVC_Y_SERVO_HORN_LENGTH_MM, TVC_Y_TRIM_US,
};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TvcServoConfig {
    pub frame_hz: u32,
    pub min_pulse_us: u16,
    pub max_pulse_us: u16,
    pub neutral_pulse_us: u16,
    pub us_per_deg: f32,
    pub max_angle_deg: f32,
    pub max_servo_horn_deg: f32,
    /// Radial distance (mm) from the TVC gimbal pivot axis to the pushrod attachment point.
    pub gimbal_arm_length_mm: f32,
    /// X servo shaft to horn ball-joint center (mm).
    pub x_servo_horn_length_mm: f32,
    /// Y servo shaft to horn ball-joint center (mm).
    pub y_servo_horn_length_mm: f32,
    /// X pushrod joint-center distance (mm); `0.0` selects the parallel-rod approximation.
    pub x_pushrod_length_mm: f32,
    /// Y pushrod joint-center distance (mm); `0.0` selects the parallel-rod approximation.
    pub y_pushrod_length_mm: f32,
    pub x_inverted: bool,
    pub y_inverted: bool,
    pub x_trim_us: i16,
    pub y_trim_us: i16,
    pub prescaler: Prescaler,
}

impl Default for TvcServoConfig {
    fn default() -> Self {
        Self {
            frame_hz: TVC_SERVO_FRAME_HZ,
            min_pulse_us: TVC_SERVO_MIN_PULSE_US,
            max_pulse_us: TVC_SERVO_MAX_PULSE_US,
            neutral_pulse_us: TVC_SERVO_NEUTRAL_PULSE_US,
            us_per_deg: TVC_SERVO_US_PER_DEG,
            max_angle_deg: MONOPROP_TVC_MAX_ANGLE_DEG,
            max_servo_horn_deg: MONOPROP_TVC_MAX_SERVO_HORN_DEG,
            gimbal_arm_length_mm: MONOPROP_TVC_DEFAULT_GIMBAL_ARM_MM,
            x_servo_horn_length_mm: TVC_X_SERVO_HORN_LENGTH_MM,
            y_servo_horn_length_mm: TVC_Y_SERVO_HORN_LENGTH_MM,
            x_pushrod_length_mm: TVC_X_PUSHROD_LENGTH_MM,
            y_pushrod_length_mm: TVC_Y_PUSHROD_LENGTH_MM,
            x_inverted: TVC_X_INVERTED,
            y_inverted: TVC_Y_INVERTED,
            x_trim_us: TVC_X_TRIM_US,
            y_trim_us: TVC_Y_TRIM_US,
            prescaler: Prescaler::Prescaler128,
        }
    }
}

impl TvcServoConfig {
    /// Calibrated electrical zero, including the same offsets used in flight.
    pub fn neutral_pulses(&self) -> TvcPulsePair {
        let pulse = |trim: i16| {
            (i32::from(self.neutral_pulse_us) + i32::from(trim))
                .clamp(i32::from(self.min_pulse_us), i32::from(self.max_pulse_us)) as u16
        };
        TvcPulsePair {
            x_us: pulse(self.x_trim_us),
            y_us: pulse(self.y_trim_us),
        }
    }

    /// Map desired X/Y gimbal angles to servo horn angles, using each servo's own linkage.
    pub fn gimbal_deg_to_servo_deg(&self, gimbal_deg: TvcAnglesDeg) -> TvcAnglesDeg {
        let gimbal_deg = self.limit_angles(gimbal_deg);
        TvcAnglesDeg {
            x_deg: self.linkage_gimbal_deg_to_servo_deg(
                gimbal_deg.x_deg,
                self.x_servo_horn_length_mm,
                self.x_pushrod_length_mm,
            ),
            y_deg: self.linkage_gimbal_deg_to_servo_deg(
                gimbal_deg.y_deg,
                self.y_servo_horn_length_mm,
                self.y_pushrod_length_mm,
            ),
        }
    }

    /// Polar command envelope about the calibrated zero, shared with flight-core.
    pub fn limit_angles(&self, angles: TvcAnglesDeg) -> TvcAnglesDeg {
        let [x_deg, y_deg] = monoprop_flight_core::gimbal::limit_radius(
            [angles.x_deg, angles.y_deg], self.max_angle_deg);
        TvcAnglesDeg { x_deg, y_deg }
    }

    /// Pure version of the flight driver's angle-to-PWM mapping for bench analysis.
    /// Includes linkage geometry, direction, saved zero trims, rounding and pulse limits.
    pub fn gimbal_deg_to_pulses(&self, angles: TvcAnglesDeg) -> TvcPulsePair {
        self.servo_deg_to_pulses(self.gimbal_deg_to_servo_deg(angles))
    }

    fn servo_deg_to_pulses(&self, angles: TvcAnglesDeg) -> TvcPulsePair {
        let pulse = |angle: f32, trim: i16, inverted: bool| {
            let direction = if inverted { -1.0 } else { 1.0 };
            let width = self.neutral_pulse_us as f32
                + trim as f32
                + direction * angle * self.us_per_deg;
            ((width.max(0.0) + 0.5) as u16).clamp(self.min_pulse_us, self.max_pulse_us)
        };
        TvcPulsePair {
            x_us: pulse(angles.x_deg, self.x_trim_us, self.x_inverted),
            y_us: pulse(angles.y_deg, self.y_trim_us, self.y_inverted),
        }
    }

    /// Solve one planar linkage. At neutral, both arms point along +x and the rod along +y,
    /// with the servo pivot at `(gimbal_arm - servo_horn, -pushrod_length)`.
    /// Different horn/rod lengths therefore give each servo its own inferred pivot position.
    /// Arbitrary mounting offsets or non-parallel neutral arms are not represented by this model.
    ///
    /// Use the parallel-rod approximation for absent/short rod dimensions, as in the original solver.
    fn linkage_gimbal_deg_to_servo_deg(
        &self,
        gimbal_deg: f32,
        servo_horn_length_mm: f32,
        pushrod_length_mm: f32,
    ) -> f32 {
        if !gimbal_deg.is_finite() || gimbal_deg == 0.0 {
            return 0.0;
        }
        let clamped_gimbal_deg = gimbal_deg.clamp(-self.max_angle_deg, self.max_angle_deg);
        let r_g = self.gimbal_arm_length_mm;
        let r_h = servo_horn_length_mm;
        if !r_g.is_finite() || !r_h.is_finite() || r_g <= 0.0 || r_h <= 0.0 {
            return clamped_gimbal_deg.clamp(-self.max_servo_horn_deg, self.max_servo_horn_deg);
        }

        const DEG_TO_RAD: f32 = core::f32::consts::PI / 180.0;
        const RAD_TO_DEG: f32 = 180.0 / core::f32::consts::PI;
        let theta = clamped_gimbal_deg * DEG_TO_RAD;
        let sin_t = sin_f32(theta);
        let cos_t = cos_f32(theta);

        let l_rod = pushrod_length_mm;
        let servo_rad = if l_rod.is_finite() && l_rod > (r_g + r_h) * 0.25 {
            // Exact 4-bar linkage solver (neutral at theta = 0 -> alpha = 0):
            // Gimbal pin: P_g = (r_g * cos(theta), r_g * sin(theta))
            // Servo pivot: S_0 = (r_g - r_h, -l_rod)
            let dx = r_g * cos_t - (r_g - r_h);
            let dy = r_g * sin_t + l_rod;
            let d_sq = dx * dx + dy * dy;
            let d = sqrt_f32(d_sq);
            if d > 1.0e-5 {
                let phi = atan2_f32(dy, dx);
                let cos_psi = ((r_h * r_h + d_sq - l_rod * l_rod) / (2.0 * r_h * d)).clamp(-1.0, 1.0);
                phi - acos_f32(cos_psi)
            } else {
                asin_f32(((r_g / r_h) * sin_t).clamp(-1.0, 1.0))
            }
        } else {
            // Parallel-pushrod lever-arm inverse kinematics: R_h * sin(alpha) = R_g * sin(theta)
            asin_f32(((r_g / r_h) * sin_t).clamp(-1.0, 1.0))
        };

        (servo_rad * RAD_TO_DEG).clamp(-self.max_servo_horn_deg, self.max_servo_horn_deg)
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
    last_servo_angles: TvcAnglesDeg,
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
        // Start at calibrated zero too: avoid an untrimmed pulse during startup.
        let last_pulses = config.neutral_pulses();
        let mut this = Self {
            pwm,
            submodule,
            x_output: flexpwm::Output::new_a(x_pin),
            y_output: flexpwm::Output::new_b(y_pin),
            config,
            cycle_counts,
            last_angles: TvcAnglesDeg::zero(),
            last_servo_angles: TvcAnglesDeg::zero(),
            last_pulses,
        };

        this.configure_submodule();
        this.write_pulses(last_pulses);
        this
    }

    pub fn config(&self) -> TvcServoConfig {
        self.config
    }

    pub fn set_config(&mut self, config: TvcServoConfig) {
        self.config = config;
    }

    pub fn last_angles(&self) -> TvcAnglesDeg {
        self.last_angles
    }

    pub fn last_servo_angles(&self) -> TvcAnglesDeg {
        self.last_servo_angles
    }

    pub fn last_pulses(&self) -> TvcPulsePair {
        self.last_pulses
    }

    pub fn neutral(&mut self) {
        self.set_angles_deg(TvcAnglesDeg::zero());
    }

    pub fn set_angles_deg(&mut self, angles: TvcAnglesDeg) {
        let TvcAnglesDeg { x_deg: clamped_x, y_deg: clamped_y } = self.config.limit_angles(angles);

        // Solve TVC linkage inverse kinematics: gimbal angle (deg) -> servo horn angle (deg)
        let servo_angles = self.config.gimbal_deg_to_servo_deg(TvcAnglesDeg {
            x_deg: clamped_x,
            y_deg: clamped_y,
        });

        let pulses = self.config.servo_deg_to_pulses(servo_angles);

        self.set_pulses(pulses);
        self.last_angles = TvcAnglesDeg {
            x_deg: clamped_x,
            y_deg: clamped_y,
        };
        self.last_servo_angles = servo_angles;
    }

    pub fn set_radians(&mut self, gimbal_rad: [f32; 2]) {
        const RAD_TO_DEG: f32 = 180.0 / core::f32::consts::PI;
        let x_deg = if gimbal_rad[0].is_finite() {
            gimbal_rad[0] * RAD_TO_DEG
        } else {
            0.0
        };
        let y_deg = if gimbal_rad[1].is_finite() {
            gimbal_rad[1] * RAD_TO_DEG
        } else {
            0.0
        };
        self.set_angles_deg(TvcAnglesDeg { x_deg, y_deg });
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

        self.submodule.clear_load_ok(&mut self.pwm);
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

pub struct MonopropActuators {
    pub escs: MonopropEscActuators,
    pub tvc: MonopropTvcActuators,
}

impl MonopropActuators {
    pub fn new(escs: MonopropEscActuators, tvc: MonopropTvcActuators) -> Self {
        Self { escs, tvc }
    }
}

pub fn monoprop_actuators(
    flexpwm4: (flexpwm::Pwm<4>, flexpwm::Submodules<4>),
    esc_left_pin: P2,
    esc_right_pin: P3,
    flexpwm1: (flexpwm::Pwm<1>, flexpwm::Submodules<1>),
    tvc_x_pin: P8,
    tvc_y_pin: P7,
) -> MonopropActuators {
    MonopropActuators::new(
        monoprop_esc_actuators(flexpwm4, esc_left_pin, esc_right_pin),
        monoprop_tvc_actuators(flexpwm1, tvc_x_pin, tvc_y_pin),
    )
}

impl ActuatorInterface for MonopropActuators {
    fn init(&mut self) {
        self.escs.init();
        self.tvc.init();
    }

    fn apply(&mut self, command: ActuatorCommand) {
        self.escs.apply(command);
        self.tvc.apply(command);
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

#[inline]
fn sqrt_f32(x: f32) -> f32 {
    if !x.is_finite() || x <= 0.0 {
        return 0.0;
    }
    let mut y = f32::from_bits((x.to_bits() >> 1) + 0x1fc0_0000);
    for _ in 0..4 {
        y = 0.5 * (y + x / y);
    }
    y
}

#[inline]
fn sin_f32(x: f32) -> f32 {
    // Accurate 7th-order Taylor approximation on [-pi/2, pi/2]
    let x2 = x * x;
    x * (1.0 - x2 * (1.0 / 6.0 - x2 * (1.0 / 120.0 - x2 * (1.0 / 5040.0))))
}

#[inline]
fn cos_f32(x: f32) -> f32 {
    let x2 = x * x;
    1.0 - x2 * (0.5 - x2 * (1.0 / 24.0 - x2 * (1.0 / 720.0)))
}

#[inline]
fn asin_f32(x: f32) -> f32 {
    let c = x.clamp(-1.0, 1.0);
    let sign = if c < 0.0 { -1.0 } else { 1.0 };
    let a = c.abs();
    // Abramowitz & Stegun 4.4.45 minimax approximation (< 2e-5 rad error on [-1, 1])
    let poly = (( -0.018_729_3 * a + 0.074_261_0) * a - 0.212_114_4) * a + 1.570_728_8;
    let rad = core::f32::consts::FRAC_PI_2 - sqrt_f32(1.0 - a) * poly;
    sign * rad
}

#[inline]
fn acos_f32(x: f32) -> f32 {
    (core::f32::consts::FRAC_PI_2 - asin_f32(x)).clamp(0.0, core::f32::consts::PI)
}

#[inline]
fn atan_f32(z: f32) -> f32 {
    let z2 = z * z;
    z * (0.999_866_0 + z2 * (-0.330_299_5 + z2 * (0.180_141_0 + z2 * (-0.085_133_0 + z2 * 0.020_835_1))))
}

#[inline]
fn atan2_f32(y: f32, x: f32) -> f32 {
    if x == 0.0 && y == 0.0 {
        return 0.0;
    }
    let ax = x.abs();
    let ay = y.abs();
    let mut angle = if ax >= ay {
        atan_f32(ay / ax)
    } else {
        core::f32::consts::FRAC_PI_2 - atan_f32(ax / ay)
    };
    if x < 0.0 {
        angle = core::f32::consts::PI - angle;
    }
    if y < 0.0 {
        -angle
    } else {
        angle
    }
}

#[cfg(test)]
#[path = "actuator_tests.rs"]
mod tests;
