//! Monoprop's ground-side hover/land loop, for the `--plant monoprop` sim.
//!
//! The monoprop-sim branch called `GroundControl::MonopropController` from a `sim-lib` branch of
//! monoprop-flight-software that never landed. In this repo `vehicles/monoprop/ground-control` is a binary with
//! the loop inline in `main.rs`, so this module carries the same loop as a library type: MPC from
//! the shared `MPC` crate, integral action on the position reference, an exponential filter on the
//! command, and the 2 s thrust ramp-down once the land altitude is reached. Delete it once
//! GroundControl exposes the loop as a library.

use MPC::mpc_crate::{OpEnSolveWithPlant, PlantModel};
use ndarray::{Array1, Array2, Axis};
use optimization_engine::panoc::PANOCCache;

/// The vehicle as the MPC model sees it.
#[derive(Debug, Clone, Copy)]
pub struct VehicleParams {
    pub mass: f64,
    pub ixx: f64,
    pub iyy: f64,
    pub izz: f64,
    pub gimbal_arm: f64,
    pub thrust_min: f64,
    pub thrust_max: f64,
    pub gimbal_limit: f64,
}

/// Same fields as `Common::DroneTelemetry` (legacy/Monoprop/Common).
#[derive(Debug, Clone, Copy)]
pub struct DroneTelemetry {
    pub timestamp_us: u64,
    /// Body to world, [x, y, z, w].
    pub orientation: [f32; 4],
    pub position: [f32; 3],
    pub velocity: [f32; 3],
    pub angular_vel: [f32; 3],
}

/// Same fields as `Common::GroundCommand`, without the sequence id.
#[derive(Debug, Clone, Copy)]
pub struct GroundCommand {
    pub thrust_seq: [f32; HORIZON],
    pub gimbal_theta_seq: [f32; HORIZON],
    pub gimbal_phi_seq: [f32; HORIZON],
}

const HORIZON: usize = 10;
const N_STATE: usize = 13;
const N_INPUT: usize = 3;
/// MPC prediction step [s].
const MPC_DT: f64 = 0.1;
/// Integral gains on the x, y, z reference (ground-control main.rs).
const KI: [f64; 3] = [0.01, 0.01, 0.2];
/// Weight on the newest solution in the command filter.
const FILTER_ALPHA: f64 = 0.4;
/// Thrust ramps from the MPC command to zero over this long once landed [s].
const LAND_RAMP_S: f64 = 2.0;
/// The landing target moves down at this rate instead of stepping to `land_alt` [m/s].
const LAND_DESCENT_RATE: f64 = 0.3;

pub struct MonopropController {
    pub params: VehicleParams,
    pub hover_alt: f64,
    pub land_alt: f64,
    pub landing_complete: bool,
    active: bool,
    landing: bool,
    landing_ramp_start: Option<f64>,
    /// Height of the moving landing target, set from the vehicle's height at the first landing step.
    landing_target_z: Option<f64>,
    integral: [f64; 3],
    u_warm: Array2<f64>,
    u_prev: Option<Array2<f64>>,
    q: Array2<f64>,
    r: Array2<f64>,
    qn: Array2<f64>,
    smoothing_weight: Array1<f64>,
    panoc_cache: PANOCCache,
}

impl MonopropController {
    pub fn new(params: VehicleParams) -> Self {
        let mut u_warm = Array2::<f64>::zeros((HORIZON, N_INPUT));
        u_warm.column_mut(2).fill(params.mass * vehicle::G0);
        let diag = |v: [f64; N_STATE]| Array2::from_diag(&Array1::from(v.to_vec()));
        Self {
            params,
            hover_alt: 1.0,
            land_alt: 0.07,
            landing_complete: false,
            active: false,
            landing: false,
            landing_ramp_start: None,
            landing_target_z: None,
            integral: [0.0; 3],
            u_warm,
            u_prev: None,
            // Weights from vehicles/monoprop/ground-control/src/main.rs
            q: diag([20.0, 20.0, 200.0, 0.0, 0.0, 0.0, 0.0, 3.0, 3.0, 1.0, 1.0, 1.0, 1.0]),
            r: Array2::zeros((N_INPUT, N_INPUT)),
            qn: diag([200.0, 200.0, 5000.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 5.0, 5.0, 5.0]),
            smoothing_weight: Array1::from(vec![1500.0, 1500.0, 0.02]),
            panoc_cache: PANOCCache::new(HORIZON * N_INPUT, 1e-4, 20),
        }
    }

    /// The operator's `go`: hover at `hover_alt`.
    pub fn go(&mut self) {
        self.active = true;
        self.landing = false;
        self.integral = [0.0; 3];
    }

    /// The operator's `land`: descend to `land_alt`, then ramp thrust to zero.
    pub fn land(&mut self) {
        self.active = true;
        self.landing = true;
        self.landing_target_z = None;
        self.integral = [0.0; 3];
    }

    /// One control cycle. `period` is the time since the last call [s].
    pub fn step(&mut self, telem: &DroneTelemetry, period: f64) -> Option<GroundCommand> {
        if !self.active || self.landing_complete {
            return None;
        }
        let mut x = Array1::<f64>::zeros(N_STATE);
        for i in 0..3 {
            x[i] = telem.position[i] as f64;
            x[7 + i] = telem.velocity[i] as f64;
            x[10 + i] = telem.angular_vel[i] as f64;
        }
        for i in 0..4 {
            x[3 + i] = telem.orientation[i] as f64;
        }

        let z_target = if self.landing {
            let z = self.landing_target_z.get_or_insert(x[2]);
            *z = (*z - LAND_DESCENT_RATE * period).max(self.land_alt);
            *z
        } else {
            self.hover_alt
        };
        let target = [0.0, 0.0, z_target];
        let mut xref = Array1::<f64>::zeros(N_STATE);
        xref[6] = 1.0;
        for i in 0..3 {
            self.integral[i] += (target[i] - x[i]) * period;
            xref[i] = target[i] + KI[i] * self.integral[i];
        }
        let xref_traj = vec![xref; HORIZON + 1];

        let p = self.params;
        let moi = Array2::from_diag(&Array1::from(vec![p.ixx, p.iyy, p.izz]));
        let u_seq: Vec<Array1<f64>> = self.u_warm.axis_iter(Axis(0)).map(|row| row.to_owned()).collect();
        // The monoprop's own model: electric, so no mass loss, and its own gimbal arm. (OpEnSolve
        // would predict with the full-scale hybrid's dry mass, lever arm and mass flow.)
        let plant = PlantModel {
            mass_kg: p.mass,
            dry_mass_kg: p.mass,
            moi,
            thrust_arm_m: p.gimbal_arm,
            mdot_per_newton: 0.0,
            gravity: vehicle::G0,
        };
        let (_, u_new, _) = OpEnSolveWithPlant(
            &x, &u_seq, &xref_traj, &self.q, &self.r, &self.qn, &self.smoothing_weight,
            &mut self.panoc_cache, &plant, p.thrust_min, p.thrust_max, p.gimbal_limit, MPC_DT, None,
        );
        self.u_warm = u_new.clone();
        let u = match &self.u_prev {
            Some(prev) => FILTER_ALPHA * &u_new + (1.0 - FILTER_ALPHA) * prev,
            None => u_new,
        };
        self.u_prev = Some(u.clone());

        let mut scale = 1.0;
        if self.landing && telem.position[2] as f64 <= self.land_alt + 0.02 {
            let now = telem.timestamp_us as f64 * 1e-6;
            let start = *self.landing_ramp_start.get_or_insert(now);
            scale = (1.0 - (now - start) / LAND_RAMP_S).max(0.0);
            if scale == 0.0 {
                self.landing_complete = true;
                self.active = false;
            }
        }
        let column = |j: usize, k: f64| -> [f32; HORIZON] {
            std::array::from_fn(|i| (u[[i, j]] * k) as f32)
        };
        Some(GroundCommand {
            gimbal_theta_seq: column(0, 1.0),
            gimbal_phi_seq: column(1, 1.0),
            thrust_seq: column(2, scale),
        })
    }
}
