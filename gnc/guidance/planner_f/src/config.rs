//! Vehicle model (physical values) and planner configuration (planning limits and settings).
//!
//! Physical values come from the `vehicle` crate ([`VehicleModel::from_vehicle`]). Planning limits are
//! deliberately tighter than the physical ones so the tracking loop keeps authority; their defaults
//! are the Python reference's `params.PlannerConfig`. [`PlannerConfig::paper`] reproduces the
//! Python reference (`params.py`) exactly, including its vehicle constants.

use std::fmt;

use vehicle::VehicleParams;

/// Standard gravity, m/s^2 (same constant as the Python reference and the `vehicle` crate).
pub const G0: f64 = vehicle::G0;

/// One row of the mass-property table: transverse inertia and gimbal lever arm at a given mass.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MassPoint {
    pub mass_kg: f64,
    /// Transverse inertia about the CG, kg m^2.
    pub j_t: f64,
    /// Gimbal pivot to CG along the thrust axis, m.
    pub lever_arm_m: f64,
}

/// Physical vehicle values used by the planner and the limit check.
#[derive(Debug, Clone, PartialEq)]
pub struct VehicleModel {
    pub m_wet: f64,
    pub m_dry: f64,
    /// Specific impulse used by guidance, s.
    pub isp_s: f64,
    /// Physical throttle range, N.
    pub t_min_n: f64,
    pub t_max_n: f64,
    /// Physical per-axis gimbal limit, rad.
    pub gimbal_max_rad: f64,
    /// Gimbal slew limit used by the limit check, rad/s. Not in the `vehicle` crate yet.
    pub gimbal_rate_max_rad_s: f64,
    /// Throttle slew limit used by the limit check, N/s. Not in the `vehicle` crate yet.
    pub thrust_rate_max_n_s: f64,
    /// Wet transverse inertia and lever arm: the nominal centre of percussion
    /// eps = J_t / (m_wet L) used by the time-of-flight search.
    pub j_t_wet: f64,
    pub lever_arm_wet_m: f64,
    /// (mass, J_t, L) rows sorted by mass; linearly interpolated (clamped at the ends) for the
    /// centre-of-percussion offset at the current mass.
    pub mass_table: Vec<MassPoint>,
}

/// Why a vehicle file cannot be turned into a planner model.
#[derive(Debug, Clone, PartialEq)]
pub struct MissingField(pub &'static str);

impl fmt::Display for MissingField {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "vehicle parameters lack `{}`, which planner F needs",
            self.0
        )
    }
}

impl std::error::Error for MissingField {}

impl VehicleModel {
    /// Physical values from a `vehicle` crate file. Gimbal and throttle slew limits are not in the
    /// vehicle files yet; they default to the Python reference's 100 deg/s and 2000 N/s.
    pub fn from_vehicle(v: &VehicleParams) -> Result<Self, MissingField> {
        let iw = v
            .mass
            .inertia_wet_kg_m2
            .ok_or(MissingField("mass.inertia_wet_kg_m2"))?;
        let id = v
            .mass
            .inertia_dry_kg_m2
            .ok_or(MissingField("mass.inertia_dry_kg_m2"))?;
        let lw = v
            .tvc
            .lever_arm_wet_m
            .ok_or(MissingField("tvc.lever_arm_wet_m"))?;
        let ld = v
            .tvc
            .lever_arm_dry_m
            .ok_or(MissingField("tvc.lever_arm_dry_m"))?;
        let isp = v.propulsion.isp_s.ok_or(MissingField("propulsion.isp_s"))?;
        let jw = 0.5 * (iw[0] + iw[1]);
        let jd = 0.5 * (id[0] + id[1]);
        Ok(Self {
            m_wet: v.mass.wet_kg,
            m_dry: v.mass.dry_kg,
            isp_s: isp,
            t_min_n: v.propulsion.min_thrust_n,
            t_max_n: v.propulsion.max_thrust_n,
            gimbal_max_rad: v.tvc.max_gimbal_rad(),
            gimbal_rate_max_rad_s: 100f64.to_radians(),
            thrust_rate_max_n_s: 2000.0,
            j_t_wet: jw,
            lever_arm_wet_m: lw,
            mass_table: vec![
                MassPoint {
                    mass_kg: v.mass.dry_kg,
                    j_t: jd,
                    lever_arm_m: ld,
                },
                MassPoint {
                    mass_kg: v.mass.wet_kg,
                    j_t: jw,
                    lever_arm_m: lw,
                },
            ],
        })
    }

    /// The Python reference's `params.Vehicle` (J_t = 63.6 kg m^2, L = 0.589 m, Isp 180 s,
    /// eps = 1.35 m). These inertia values predate the sim mass-properties fix; use them only to
    /// reproduce the Python results.
    pub fn paper() -> Self {
        let tab = [
            (55.88, 40.2, 0.543),
            (60.88, 48.6, 0.581),
            (70.37, 51.7, 0.556),
            (79.88, 63.6, 0.589),
        ];
        Self {
            m_wet: 80.0,
            m_dry: 55.88,
            isp_s: 180.0,
            t_min_n: 400.0,
            t_max_n: 1000.0,
            gimbal_max_rad: 15f64.to_radians(),
            gimbal_rate_max_rad_s: 100f64.to_radians(),
            thrust_rate_max_n_s: 2000.0,
            j_t_wet: 63.6,
            lever_arm_wet_m: 0.589,
            mass_table: tab
                .iter()
                .map(|&(m, j, l)| MassPoint {
                    mass_kg: m,
                    j_t: j,
                    lever_arm_m: l,
                })
                .collect(),
        }
    }

    /// Mass flow per newton of thrust, 1 / (Isp g0), kg/(N s).
    pub fn alpha(&self) -> f64 {
        1.0 / (self.isp_s * G0)
    }

    /// (J_t, L) at mass `m`: linear interpolation of the table, clamped at its ends (`np.interp`).
    pub fn inertia_lever(&self, m: f64) -> (f64, f64) {
        let tab = &self.mass_table;
        if tab.is_empty() {
            return (self.j_t_wet, self.lever_arm_wet_m);
        }
        if m <= tab[0].mass_kg {
            return (tab[0].j_t, tab[0].lever_arm_m);
        }
        let last = tab[tab.len() - 1];
        if m >= last.mass_kg {
            return (last.j_t, last.lever_arm_m);
        }
        for w in tab.windows(2) {
            let (a, b) = (w[0], w[1]);
            if m <= b.mass_kg {
                let s = (m - a.mass_kg) / (b.mass_kg - a.mass_kg);
                return (
                    a.j_t + s * (b.j_t - a.j_t),
                    a.lever_arm_m + s * (b.lever_arm_m - a.lever_arm_m),
                );
            }
        }
        (last.j_t, last.lever_arm_m)
    }

    /// Nominal centre-of-percussion offset J_t / (m_wet L), m.
    pub fn eps_nominal(&self) -> f64 {
        self.j_t_wet / (self.m_wet * self.lever_arm_wet_m)
    }

    /// Centre-of-percussion offset at mass `m` from the mass table, m.
    pub fn eps_at(&self, m: f64) -> f64 {
        let (j, l) = self.inertia_lever(m);
        j / (m * l)
    }
}

/// Planning limits: the constraint set the convex program imposes. Keep them inside the physical
/// limits; the gaps are the tracking loop's authority.
#[derive(Debug, Clone, PartialEq)]
pub struct PlanningLimits {
    /// Throttle range for planning, N.
    pub t_min_plan: f64,
    pub t_max_plan: f64,
    /// Gimbal cone half-angle for planning, rad.
    pub gimbal_plan: f64,
    /// Gimbal slew used by the optional slew surrogate (`slew = true`), rad/s.
    pub gimbal_rate_plan: f64,
    /// Throttle slew used by the optional slew surrogate, N/s.
    pub thrust_rate_plan: f64,
    /// Body tilt from vertical, rad.
    pub tilt_max: f64,
    /// Minimum elevation angle seen from the target, rad. `None` disables it.
    pub glide_slope: Option<f64>,
    /// Speed limit, m/s (not in the Python reference). Sampled rows on the centre of percussion's
    /// velocity, 3% inside the limit, then checked on the CG in `check_limits`. It only removes
    /// plans, so what is accepted is still flyable. `None` (the default) disables it.
    pub max_speed: Option<f64>,
}

impl Default for PlanningLimits {
    /// `params.PlannerConfig` defaults: 440 to 920 N, 10 deg gimbal, 20 deg tilt, 10 deg glide slope.
    fn default() -> Self {
        Self {
            t_min_plan: 440.0,
            t_max_plan: 920.0,
            gimbal_plan: 10f64.to_radians(),
            gimbal_rate_plan: 60f64.to_radians(),
            thrust_rate_plan: 1500.0,
            tilt_max: 20f64.to_radians(),
            glide_slope: Some(10f64.to_radians()),
            max_speed: None,
        }
    }
}

/// Everything `LandingGuidance` needs besides the target.
///
/// Not configurable on purpose: the centred-gimbal touchdown rows are always imposed and the
/// landing position is always a hard constraint (Theorem F holds only for that program).
#[derive(Debug, Clone, PartialEq)]
pub struct PlannerConfig {
    pub vehicle: VehicleModel,
    pub limits: PlanningLimits,
    /// Fixed centre-of-percussion offset, m. `None`: J_t(m) / (m L(m)) from the mass table at
    /// each replan (and J_t / (m_wet L) for the time-of-flight search), as the Python reference does.
    pub eps_override: Option<f64>,
    /// Spline spans of the first plan (16: 21 coefficients per axis, 63 in all).
    pub spans: usize,
    /// Replans keep the span length roughly constant: spans = round(S tf / tf_first), at least
    /// `min_spans`, at most tf / `span_min_s`.
    pub min_spans: usize,
    pub span_min_s: f64,
    /// Sampled CG altitude / glide-slope points per span (soft, penalised).
    pub samples_per_span: usize,
    /// Small regulariser on the torque term.
    pub reg: f64,
    /// Default tangent point for the gimbal row, m/s^2.
    pub phi0: f64,
    /// Add the gimbal and throttle slew surrogates to the program. Not part of the guarantee;
    /// turn on if the real gimbal is slower than 100 deg/s.
    pub slew: bool,
    /// Ask for zero vertical acceleration at touchdown (thrust = weight). Dropped first when a
    /// replan is infeasible.
    pub arrive_in_hover: bool,
    /// Added to the smallest feasible time of flight, s.
    pub tof_margin_s: f64,
    /// Time-of-flight search: start bracket [lo, hi], tolerance and give-up horizon, s.
    pub tof_search: (f64, f64, f64, f64),
    /// Final-time extensions tried, in order, when a replan is infeasible, s.
    pub tf_extensions: Vec<f64>,
    /// Never plan past this time to go, s.
    pub tf_cap_s: f64,
    /// Replans may use this much of the throttle margin (lower, upper), N: a min-fuel plan rides
    /// the upper planning limit while braking, so after any tracking lag the same limits are
    /// infeasible. The first plan uses the plain planning limits.
    pub replan_margin_n: (f64, f64),
    /// Replans may also tilt this much further than the first plan, rad (0 as in the Python reference).
    /// A replan starts at the attitude the vehicle has, so a first plan near the tilt limit leaves
    /// replans infeasible as soon as the tracking loop leans past it.
    pub replan_tilt_margin: f64,
    /// Dense grid points for the per-plan limit check.
    pub check_points: usize,
    /// No replans when less than this time to go remains, s.
    pub lock_time_s: f64,
    /// Wall-clock cap on one replan's fallback chain, s. A time-out counts as infeasible.
    pub fallback_budget_s: Option<f64>,
}

impl PlannerConfig {
    /// Physical values from `v`, planning limits and settings at their defaults.
    pub fn from_vehicle(v: &VehicleParams) -> Result<Self, MissingField> {
        Ok(Self::with_vehicle(VehicleModel::from_vehicle(v)?))
    }

    /// The Python reference's vehicle and settings (`params.py`), for reproducing its results.
    pub fn paper() -> Self {
        Self::with_vehicle(VehicleModel::paper())
    }

    pub fn with_vehicle(vehicle: VehicleModel) -> Self {
        Self {
            vehicle,
            limits: PlanningLimits::default(),
            eps_override: None,
            spans: 16,
            min_spans: 6,
            span_min_s: 0.3,
            samples_per_span: 3,
            reg: 1e-6,
            phi0: 7.5,
            slew: false,
            arrive_in_hover: true,
            tof_margin_s: 0.25,
            tof_search: (1.0, 3.0, 0.05, 40.0),
            tf_extensions: vec![0.25, 0.5, 1.0],
            tf_cap_s: 20.0,
            replan_margin_n: (20.0, 40.0),
            replan_tilt_margin: 0.0,
            check_points: 401,
            lock_time_s: 0.6,
            fallback_budget_s: None,
        }
    }

    /// Planning limits used by replans (the first plan uses `limits`).
    pub fn replan_limits(&self) -> PlanningLimits {
        PlanningLimits {
            t_min_plan: self.limits.t_min_plan - self.replan_margin_n.0,
            t_max_plan: self.limits.t_max_plan + self.replan_margin_n.1,
            tilt_max: self.limits.tilt_max + self.replan_tilt_margin,
            // Tracking overshoot at the limit must not make every replan infeasible.
            max_speed: self.limits.max_speed.map(|v| 1.05 * v),
            ..self.limits.clone()
        }
    }

    /// Centre-of-percussion offset used for plans at mass `m`.
    pub fn eps_at(&self, m: f64) -> f64 {
        self.eps_override.unwrap_or_else(|| self.vehicle.eps_at(m))
    }

    /// Centre-of-percussion offset used by the time-of-flight search.
    pub fn eps_nominal(&self) -> f64 {
        self.eps_override
            .unwrap_or_else(|| self.vehicle.eps_nominal())
    }
}

impl Default for PlannerConfig {
    /// The full-scale vehicle (`vehicle::full_scale()`) with default planning limits.
    fn default() -> Self {
        Self::from_vehicle(&vehicle::full_scale())
            .expect("vehicles/monarch/vehicle.toml has every field planner F needs (checked by a test)")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn paper_eps_is_1_35() {
        let v = VehicleModel::paper();
        assert!((v.eps_nominal() - 1.3497).abs() < 1e-3);
        // np.interp(79.0, ...) on the table
        let (j, l) = v.inertia_lever(79.0);
        assert!((j - (51.7 + (79.0 - 70.37) / (79.88 - 70.37) * 11.9)).abs() < 1e-12);
        assert!((l - (0.556 + (79.0 - 70.37) / (79.88 - 70.37) * 0.033)).abs() < 1e-12);
        assert_eq!(v.inertia_lever(80.0), (63.6, 0.589));
        assert_eq!(v.inertia_lever(50.0), (40.2, 0.543));
    }

    #[test]
    fn full_scale_vehicle_has_every_field() {
        let c = PlannerConfig::default();
        let eps = c.eps_nominal();
        assert!(eps > 0.5 && eps < 0.6, "eps from vehicle crate {eps}");
        assert!(c.limits.t_min_plan > c.vehicle.t_min_n && c.limits.t_max_plan < c.vehicle.t_max_n);
        assert!(c.limits.gimbal_plan < c.vehicle.gimbal_max_rad);
    }
}
