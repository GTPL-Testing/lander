//! CoP-SOCP landing guidance (`planner_f`), the algorithm of the AIAA algorithm paper, for Descent.
//!
//! The first plan of a descent searches for the shortest time of flight (about ten convex solves);
//! every replan after it is one solve over the remaining time. Unlike LCvx it plans the attitude,
//! body rate and gimbal of a vehicle that steers only with its gimbal, not a point mass.

use nalgebra::Vector3;
use planner_f::config::MassPoint;
use planner_f::{LandingGuidance, PlanStatus, PlannerConfig, VehicleModel, VehicleState};

use super::{GuidanceInput, GuidanceOutcome, GuidancePlanner, Planner, PoseNode, Trajectory};
use crate::state::STANDARD_GRAVITY_M_S2;
use crate::vehicle::VehicleParameters;

/// How often Descent replans while it flies a CoP-SOCP plan [Hz].
pub const LANDING_REPLAN_RATE_HZ: f64 = 2.0;
/// No replans this close to the planned touchdown [s]; the controller finishes the last plan.
pub const LAST_REPLAN_S: f64 = 0.8;
/// No replans this close above the target height [m] either. A replan that cannot make the planned
/// time gets more time, and at this height that only means hovering over the pad.
pub const LAST_REPLAN_HEIGHT_M: f64 = 1.0;
/// Tilt limit of the first plan [rad]; replans get the planner's full limit. The fastest descent leans
/// as far as it may, so planning it at the full limit leaves nothing for tracking errors: later
/// replans start beyond the limit and are refused, and gusts tip the vehicle over.
const FIRST_PLAN_TILT_RAD: f64 = 10.0 * std::f64::consts::PI / 180.0;
/// Added to the shortest time of flight [s], for the same reason.
const TIME_OF_FLIGHT_MARGIN_S: f64 = 0.75;
/// Extra time tried, shortest first, when a replan cannot land at the planned time [s].
const TIME_EXTENSIONS_S: [f64; 5] = [0.25, 0.5, 1.0, 2.0, 4.0];
/// Control updates per second, to turn the TVC's per-update slew limits into rates.
const CONTROL_RATE_HZ: f64 = 50.0;
/// Spacing of the nodes handed to the controller [s].
const NODE_SPACING_S: f64 = 0.05;

pub struct CopLanding {
    /// Vehicle model and planning limits. None when the vehicle parameters lack something the planner
    /// needs (inertia, lever arm, Isp); every plan then fails and `FlightGuidance` uses LCvx.
    pub config: Option<PlannerConfig>,
    guide: Option<LandingGuidance>,
    phase_id: Option<u32>,
    /// `guide` has a time of flight for this descent.
    searched: bool,
    /// Plan the first plan with `FIRST_PLAN_TILT_RAD`. Off after it failed in this descent.
    gentle: bool,
}

impl CopLanding {
    pub fn new() -> Self {
        let vehicle = VehicleParameters::default();
        let alpha = vehicle.engines[0].propulsion.alpha();
        let mut landing = Self { config: None, guide: None, phase_id: None, searched: false, gentle: true };
        landing.set_vehicle(&vehicle, alpha);
        landing
    }

    /// Forget the plan and the time of flight.
    fn restart(&mut self, gentle: bool) {
        self.guide = None;
        self.searched = false;
        self.gentle = gentle;
    }

    /// The hover before a descent can lean or swing past the gentle first plan's tilt limit, so try
    /// once more with the full limit before giving up. Either way the next call searches again.
    fn no_first_plan(&mut self) -> GuidanceOutcome {
        let retry = self.gentle;
        self.restart(false);
        if retry { GuidanceOutcome::Pending } else { GuidanceOutcome::Failed }
    }

    /// `alpha`: propellant used per unit impulse [kg/(N s)].
    pub fn set_vehicle(&mut self, vehicle: &VehicleParameters, alpha: f64) {
        self.config = vehicle_model(vehicle, alpha).map(PlannerConfig::with_vehicle);
        self.guide = None;
        self.searched = false;
    }
}

/// The planner's vehicle: mass, transverse inertia and lever arm, full and empty. The offset of the
/// centre of percussion, eps = J / (m L), follows from them.
fn vehicle_model(vehicle: &VehicleParameters, alpha: f64) -> Option<VehicleModel> {
    let mut empty = vehicle.clone();
    for component in &mut empty.mass_components {
        component.propellant_mass_kg = 0.0;
    }
    let point = |v: &VehicleParameters, fraction: f64| {
        let p = v.mass_properties();
        let point = MassPoint {
            mass_kg: p.mass_kg,
            j_t: 0.5 * (p.inertia_kg_m2[(0, 0)] + p.inertia_kg_m2[(1, 1)]),
            lever_arm_m: vehicle.tvc.lever_arm_m(fraction)?,
        };
        (point.mass_kg > 0.0 && point.j_t > 0.0 && point.lever_arm_m > 0.0).then_some(point)
    };
    let (dry, wet) = (point(&empty, 0.0)?, point(vehicle, 1.0)?);
    if !(alpha > 0.0 && alpha.is_finite()) {
        return None;
    }
    Some(VehicleModel {
        m_wet: wet.mass_kg,
        m_dry: dry.mass_kg,
        isp_s: 1.0 / (alpha * STANDARD_GRAVITY_M_S2),
        t_min_n: vehicle.min_thrust_n(),
        t_max_n: vehicle.max_thrust_n(),
        gimbal_max_rad: vehicle.tvc.max_angle_rad,
        gimbal_rate_max_rad_s: vehicle.tvc.max_angle_step_rad * CONTROL_RATE_HZ,
        thrust_rate_max_n_s: vehicle.tvc.max_thrust_step_n * CONTROL_RATE_HZ,
        j_t_wet: wet.j_t,
        lever_arm_wet_m: wet.lever_arm_m,
        mass_table: vec![dry, wet],
    })
}

impl GuidancePlanner for CopLanding {
    fn plan(&mut self, input: &GuidanceInput) -> GuidanceOutcome {
        let Some(config) = self.config.clone() else {
            return GuidanceOutcome::Failed;
        };
        if self.phase_id != Some(input.phase_id) {
            self.phase_id = Some(input.phase_id);
            self.restart(true);
        }
        let gentle = self.gentle;
        let guide = self.guide.get_or_insert_with(|| {
            let mut config = config;
            config.vehicle.m_dry = input.dry_mass_kg;
            config.limits.max_speed = Some(input.max_velocity_m_s);
            config.lock_time_s = LAST_REPLAN_S;
            if gentle {
                config.replan_tilt_margin = (config.limits.tilt_max - FIRST_PLAN_TILT_RAD).max(0.0);
                config.limits.tilt_max = config.limits.tilt_max.min(FIRST_PLAN_TILT_RAD);
            }
            config.tof_margin_s = TIME_OF_FLIGHT_MARGIN_S;
            config.tf_extensions = TIME_EXTENSIONS_S.to_vec();
            // Plans longer than the cap are never made, so do not search for them.
            config.tof_search.3 = config.tf_cap_s - config.tof_margin_s;
            LandingGuidance::new(Vector3::from(input.target), config)
        });
        let q = input.attitude.quaternion();
        let state = VehicleState {
            position: Vector3::from(input.position),
            velocity: Vector3::from(input.velocity),
            attitude: [q.w, q.i, q.j, q.k],
            body_rate: input.angular_velocity,
            mass: input.mass_kg,
        };
        // Plan from a centred gimbal. The controller moves the gimbal from step to step, so its angle
        // right now says little about the plan and can make the program infeasible.
        let actuators = None;
        if !self.searched {
            // The search takes long enough for the vehicle to move. Do it first, then plan from the
            // state at the next call, so the plan does not start in the past.
            return match guide.search_time_of_flight(input.time, &state, actuators) {
                Ok(()) => {
                    self.searched = true;
                    GuidanceOutcome::Pending
                }
                Err(_) => self.no_first_plan(),
            };
        }
        if guide.plan().is_some() && input.position[2] - input.target[2] < LAST_REPLAN_HEIGHT_M {
            return GuidanceOutcome::Unchanged;
        }
        match guide.update(input.time, &state, actuators) {
            Ok(PlanStatus::NewPlan(_)) => match sample(guide) {
                Some(trajectory) => GuidanceOutcome::Ready { trajectory, planned_at: input.time },
                None => GuidanceOutcome::Failed,
            },
            Ok(PlanStatus::KeptPrevious(_) | PlanStatus::Locked) => GuidanceOutcome::Unchanged,
            Err(_) => self.no_first_plan(),
        }
    }
}

/// The current plan on evenly spaced nodes.
fn sample(guide: &LandingGuidance) -> Option<Trajectory> {
    let plan = guide.plan()?;
    let tf = plan.traj.tf;
    let spans = (tf / NODE_SPACING_S).ceil().max(1.0) as usize;
    let mut out = Trajectory { planner: Planner::CopSocp, time_of_flight_s: tf, ..Default::default() };
    for i in 0..=spans {
        let r = guide.reference(plan.t0 + tf * i as f64 / spans as f64)?;
        out.positions.push(r.position.into());
        out.velocities.push(r.velocity.into());
        out.masses.push(r.mass);
        out.thrusts.push((r.thrust_world / r.mass).into());
        out.poses.push(PoseNode { body_axis: r.body_axis, body_rate: r.body_rate_world, thrust_n: r.thrust_world });
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::{FlightPhase, PAD_COM_HEIGHT_M};
    use nalgebra::UnitQuaternion;

    pub(crate) fn hover_at(position: [f64; 3], time: f64, phase_id: u32) -> GuidanceInput {
        GuidanceInput {
            time,
            phase: FlightPhase::Descent,
            phase_id,
            position,
            velocity: [0.0; 3],
            attitude: UnitQuaternion::identity(),
            angular_velocity: Vector3::zeros(),
            mass_kg: 72.0,
            dry_mass_kg: 55.88,
            target: [0.0, 0.0, PAD_COM_HEIGHT_M],
            max_velocity_m_s: 15.0,
        }
    }

    #[test]
    fn the_planner_flies_the_vehicle_file() {
        let ours = CopLanding::new().config.unwrap().vehicle;
        let direct = VehicleModel::from_vehicle(&vehicle::full_scale()).unwrap();
        for (a, b) in [
            (ours.m_wet, direct.m_wet),
            (ours.m_dry, direct.m_dry),
            (ours.isp_s, direct.isp_s),
            (ours.t_min_n, direct.t_min_n),
            (ours.t_max_n, direct.t_max_n),
            (ours.gimbal_max_rad, direct.gimbal_max_rad),
            (ours.gimbal_rate_max_rad_s, direct.gimbal_rate_max_rad_s),
            (ours.thrust_rate_max_n_s, direct.thrust_rate_max_n_s),
            (ours.eps_at(79.9), direct.eps_at(79.9)),
            (ours.eps_at(68.0), direct.eps_at(68.0)),
            (ours.eps_at(55.88), direct.eps_at(55.88)),
        ] {
            assert!((a - b).abs() < 1e-9 * b.abs(), "{a} vs {b}");
        }
    }

    #[test]
    fn plans_a_landing_with_attitude_and_starts_over_in_a_new_phase() {
        let mut landing = CopLanding::new();
        // The first call only finds the time of flight; the plan starts at the second call's state.
        assert!(matches!(landing.plan(&hover_at([3.0, -2.0, 50.2], 9.4, 1)), GuidanceOutcome::Pending));
        let GuidanceOutcome::Ready { trajectory, planned_at } = landing.plan(&hover_at([3.0, -2.0, 50.0], 10.0, 1)) else {
            panic!("no plan from hover");
        };
        assert_eq!((planned_at, trajectory.planner), (10.0, Planner::CopSocp));
        assert_eq!(trajectory.poses.len(), trajectory.positions.len());
        let near = |a: [f64; 3], b: [f64; 3]| (Vector3::from(a) - Vector3::from(b)).norm() < 1e-4;
        assert!(near(trajectory.positions[0], [3.0, -2.0, 50.0]));
        assert!(near(*trajectory.positions.last().unwrap(), [0.0, 0.0, PAD_COM_HEIGHT_M]));
        assert!(near(*trajectory.velocities.last().unwrap(), [0.0; 3]));
        assert!((trajectory.poses.last().unwrap().body_axis - Vector3::z()).norm() < 1e-4);

        // In its last moments the plan is kept, but a new descent plans afresh.
        let late = 10.0 + trajectory.time_of_flight_s - 0.3;
        assert!(matches!(landing.plan(&hover_at([0.0, 0.0, 1.6], late, 1)), GuidanceOutcome::Unchanged));
        // Close above the pad too, however much time is left.
        assert!(matches!(landing.plan(&hover_at([0.0, 0.0, PAD_COM_HEIGHT_M + 0.9], 12.0, 1)), GuidanceOutcome::Unchanged));
        assert!(matches!(landing.plan(&hover_at([0.0, 0.0, 40.0], late, 2)), GuidanceOutcome::Pending));
        assert!(matches!(landing.plan(&hover_at([0.0, 0.0, 40.0], late, 2)), GuidanceOutcome::Ready { .. }));
    }

    #[test]
    fn plans_from_a_hover_that_leans_past_the_gentle_tilt() {
        let mut landing = CopLanding::new();
        let mut input = hover_at([1.0, 0.0, 50.0], 0.0, 1);
        input.attitude = UnitQuaternion::from_euler_angles(0.0, 14f64.to_radians(), 0.0);
        // Gentle search fails, full search, plan.
        assert!(matches!(landing.plan(&input), GuidanceOutcome::Pending));
        assert!(!landing.gentle);
        assert!(matches!(landing.plan(&input), GuidanceOutcome::Pending));
        assert!(matches!(landing.plan(&input), GuidanceOutcome::Ready { .. }));
    }

    #[test]
    fn a_vehicle_without_a_lever_arm_has_no_landing_planner() {
        let mut vehicle = VehicleParameters::default();
        vehicle.tvc.lever_arm_dry_m = None;
        vehicle.tvc.lever_arm_wet_m = None;
        let mut landing = CopLanding::new();
        landing.set_vehicle(&vehicle, 5e-4);
        assert!(matches!(landing.plan(&hover_at([0.0, 0.0, 50.0], 0.0, 1)), GuidanceOutcome::Failed));
    }
}
