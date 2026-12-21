use nalgebra::{Vector3, UnitQuaternion};
use std::ops::{Add, Mul};

#[derive(Debug, Clone, Copy)]
pub struct TankConfig {
    pub radius_m: f64,
    pub length_m: f64,
    pub density_liquid: f64,
    pub gravity: f64,
}

impl TankConfig {
    pub fn new(radius_m: f64, length_m: f64, density_liquid: f64, gravity: f64) -> Self {
        Self {
            radius_m,
            length_m,
            density_liquid,
            gravity,
        }
    }

    pub fn default() -> Self {
        // The N2O run tank, as the fluid model sizes it
        let fluid = crate::fluid_dynamics::ThermoFluidSolver::default();
        let radius_m = fluid.parameters.tank_radius();
        let length_m = fluid.parameters.tank_length();
        let density_liquid = fluid.n2o_density();
        let gravity = vehicle::G0;

        Self::new(radius_m, length_m, density_liquid, gravity)
    }
}

impl TankConfig {
    pub fn volume_tank(&self) -> f64 {
        std::f64::consts::PI * self.radius_m.powi(2) * self.length_m
    }
}

#[derive(Debug, Clone, Copy)]
pub struct SloshParams {
    pub m_frac: f64,
    /// Fraction of critical damping. A ratio, not a fixed N s/m: with a fixed coefficient the damping
    /// rate c / m grows without bound as the tank empties and the RK4 step goes unstable.
    pub damping_ratio: f64,
    pub alpha: f64,
    pub omega_scale: f64,
}

impl SloshParams {
    pub fn new(m_frac: f64, damping_ratio: f64, alpha: f64, omega_scale: f64) -> Self {
        Self {
            m_frac,
            damping_ratio,
            alpha,
            omega_scale,
        }
    }

    pub fn default() -> Self {
        let m_frac = 0.5;
        // Bare smooth-walled tank, of order 1 % of critical. Baffles raise it to several percent.
        let damping_ratio = 0.01;
        let alpha = 0.0;
        let omega_scale = 1.0;

        Self::new(m_frac, damping_ratio, alpha, omega_scale)
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct SloshState {
    pub x: f64,
    pub y: f64,
    pub x_dot: f64,
    pub y_dot: f64,
}

// Idiomatic Rust: Overloading operators makes the RK4 math beautiful
impl Add for SloshState {
    type Output = Self;
    fn add(self, other: Self) -> Self {
        Self {
            x: self.x + other.x,
            y: self.y + other.y,
            x_dot: self.x_dot + other.x_dot,
            y_dot: self.y_dot + other.y_dot,
        }
    }
}

impl Mul<f64> for SloshState {
    type Output = Self;
    fn mul(self, scalar: f64) -> Self {
        Self {
            x: self.x * scalar,
            y: self.y * scalar,
            x_dot: self.x_dot * scalar,
            y_dot: self.y_dot * scalar,
        }
    }
}

#[derive(Clone, Debug)]
pub struct SloshModel {
    pub tank_cfg: TankConfig,
    pub params: SloshParams,
    pub state: SloshState,
    pub m_liquid: f64,
    pub fill_frac: f64,
    
    // Internal dynamic parameters
    m_eq: f64,
    k_lin: f64,
    omega_n: f64,
}

impl SloshModel {
    pub fn new(
        tank_cfg: TankConfig,
        params: SloshParams,
        initial_fill_frac: f64,
        initial_state: SloshState,
    ) -> Self {
        let fill_frac = initial_fill_frac.clamp(0.0, 1.0);
        let m_liquid = fill_frac * tank_cfg.volume_tank() * tank_cfg.density_liquid;

        let mut model = Self {
            tank_cfg,
            params,
            state: initial_state,
            m_liquid,
            fill_frac,
            m_eq: 0.0,
            k_lin: 0.0,
            omega_n: 0.0,
        };

        model.update_equivalent_parameters();
        model
    }

    pub fn default() -> Self {
        let tank_config = TankConfig::default();

        let slosh_params = SloshParams::default();

        let initial_fill_frac = 0.85;

        let slosh_state = SloshState::default();

        SloshModel::new(tank_config, slosh_params, initial_fill_frac, slosh_state)
    }

    fn update_equivalent_parameters(&mut self) {
        let k_wave = 1.841 / self.tank_cfg.radius_m;
        let h = self.fill_frac * self.tank_cfg.length_m;

        // Dynamic natural frequency based on fluid height
        self.omega_n = self.params.omega_scale * (self.tank_cfg.gravity * k_wave * (k_wave * h).tanh()).sqrt();

        // THE FIX: Isotropic mass! (No 0.5 multiplier)
        self.m_eq = self.params.m_frac * self.m_liquid;

        // Linear stiffness
        self.k_lin = self.m_eq * self.omega_n.powi(2);
    }

    fn rhs(&self, state: SloshState, a_lat_x: f64, a_lat_y: f64) -> SloshState {
        // Degenerate case guard: if tank is basically empty, freeze slosh
        if self.m_eq <= 1e-6 {
            return SloshState { x_dot: 0.0, y_dot: 0.0, x: 0.0, y: 0.0 };
        }

        let c = 2.0 * self.params.damping_ratio * self.m_eq * self.omega_n;
        let k = self.k_lin;
        let alpha = self.params.alpha;

        // Duffing Equation: mx'' + cx' + kx + αx³ = -m * a_lat
        let x_dot_dot = (-c * state.x_dot - k * state.x - alpha * state.x.powi(3) - self.m_eq * a_lat_x) / self.m_eq;
        let y_dot_dot = (-c * state.y_dot - k * state.y - alpha * state.y.powi(3) - self.m_eq * a_lat_y) / self.m_eq;

        SloshState {
            x: state.x_dot,
            y: state.y_dot,
            x_dot: x_dot_dot,
            y_dot: y_dot_dot,
        }
    }

    /// Advances the slosh model and returns the force the sloshing liquid puts on the vehicle,
    /// in the body frame.
    ///
    /// `accel_world` is the vehicle's acceleration in the world frame; it is rotated into the
    /// body here. `liquid_mass` is the plant's current liquid N2O mass, which already includes
    /// the slosh mass: the rigid body carries the slosh mass as if it moved with the tank, so the
    /// correction returned is -m_slosh * (slosh acceleration relative to the tank). In steady
    /// state that is zero, instead of the spring force, which would count the slosh mass twice.
    pub fn step(
        &mut self,
        dt: f64,
        accel_world: Vector3<f64>,
        attitude: UnitQuaternion<f64>,
        liquid_mass: f64,
    ) -> Vector3<f64> {
        // 1. Update fluid mass and dynamics
        self.m_liquid = liquid_mass.max(0.0);
        self.fill_frac = (self.m_liquid / (self.tank_cfg.density_liquid * self.tank_cfg.volume_tank())).clamp(0.0, 1.0);
        self.update_equivalent_parameters();

        // 2. Specific force felt by the fluid, in the body frame: a - g
        let g_world = Vector3::new(0.0, 0.0, self.tank_cfg.gravity);
        let a_total_body = attitude.inverse_transform_vector(&(accel_world + g_world));
        let a_lat_x = a_total_body.x;
        let a_lat_y = a_total_body.y;

        // 3. RK4 Integration (Cleaned up via operator overloading)
        let k1 = self.rhs(self.state, a_lat_x, a_lat_y);
        let k2 = self.rhs(self.state + k1 * (dt / 2.0), a_lat_x, a_lat_y);
        let k3 = self.rhs(self.state + k2 * (dt / 2.0), a_lat_x, a_lat_y);
        let k4 = self.rhs(self.state + k3 * dt, a_lat_x, a_lat_y);

        self.state = self.state + (k1 + k2 * 2.0 + k3 * 2.0 + k4) * (dt / 6.0);

        // 4. Force on the vehicle: -m_eq * relative slosh acceleration
        let relative = self.rhs(self.state, a_lat_x, a_lat_y);
        Vector3::new(-self.m_eq * relative.x_dot, -self.m_eq * relative.y_dot, 0.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn model() -> SloshModel {
        SloshModel::new(TankConfig::new(0.127, 0.63, 745.0, 9.81), SloshParams::default(), 0.7, SloshState::default())
    }

    #[test]
    fn settled_slosh_puts_no_net_force_on_the_vehicle() {
        // A steady lateral acceleration: the liquid leans over and then moves with the tank, so the
        // rigid body (which already carries the liquid mass) needs no further correction.
        let mut slosh = model();
        slosh.params.damping_ratio = 0.2; // settles well inside the 30 s
        let mass = slosh.m_liquid;
        let mut force = Vector3::zeros();
        for _ in 0..3000 {
            force = slosh.step(0.01, Vector3::new(2.0, 0.0, 0.0), UnitQuaternion::identity(), mass);
        }
        assert!(slosh.state.x.abs() > 1e-4, "the liquid should lean");
        assert!(force.norm() < 1e-6, "force {force:?}");
    }

    #[test]
    fn slosh_stays_bounded_as_the_tank_empties() {
        let mut slosh = model();
        let full = slosh.m_liquid;
        for k in 0..10_000 {
            let mass = full * (1.0 - k as f64 / 10_000.0);
            let push = if (k / 50) % 2 == 0 { 2.0 } else { -2.0 };
            let force = slosh.step(0.01, Vector3::new(push, 0.0, 0.0), UnitQuaternion::identity(), mass);
            // Swinging at resonance builds up tens of m/s^2 at most, never a numerical blow-up.
            assert!(force.norm() <= 100.0 * slosh.m_eq + 1e-9, "force {force:?} with {mass:.3} kg of liquid");
        }
    }

    #[test]
    fn world_acceleration_is_rotated_into_the_body_frame() {
        // Yawed 90 deg: a world +x acceleration is a body -y acceleration
        let attitude = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), std::f64::consts::FRAC_PI_2);
        let mut slosh = model();
        let mass = slosh.m_liquid;
        for _ in 0..200 {
            slosh.step(0.01, Vector3::new(2.0, 0.0, 0.0), attitude, mass);
        }
        assert!(slosh.state.x.abs() < 1e-9, "x {}", slosh.state.x);
        assert!(slosh.state.y > 1e-4, "y {}", slosh.state.y);
    }

    #[test]
    fn slosh_mass_follows_the_plant_liquid_mass() {
        let mut slosh = model();
        slosh.step(0.01, Vector3::zeros(), UnitQuaternion::identity(), 4.0);
        assert_eq!(slosh.m_liquid, 4.0);
        slosh.step(0.01, Vector3::zeros(), UnitQuaternion::identity(), 0.0);
        assert_eq!(slosh.m_liquid, 0.0);
    }
}
