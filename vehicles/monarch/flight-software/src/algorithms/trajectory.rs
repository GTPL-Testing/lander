//! The reference trajectory guidance hands to the controller, whichever planner made it.

use nalgebra::{UnitQuaternion, Vector3};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Planner {
    /// Lossless convexification of a point mass (`rust_lossless`): ascent, and landing backup.
    #[default]
    Lcvx,
    /// The landing planner of the AIAA algorithm paper (`planner_f`).
    CopSocp,
}

impl std::fmt::Display for Planner {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Planner::Lcvx => "LCvx",
            Planner::CopSocp => "CoP-SOCP",
        })
    }
}

/// Planned attitude and actuators at one node.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PoseNode {
    /// Body +z (thrust axis) and angular velocity, navigation frame.
    pub body_axis: Vector3<f64>,
    pub body_rate: Vector3<f64>,
    /// Thrust vector, navigation frame [N].
    pub thrust_n: Vector3<f64>,
}

impl PoseNode {
    pub fn lerp(&self, other: &Self, f: f64) -> Self {
        Self {
            body_axis: self.body_axis.lerp(&other.body_axis, f),
            body_rate: self.body_rate.lerp(&other.body_rate, f),
            thrust_n: self.thrust_n.lerp(&other.thrust_n, f),
        }
    }
}

/// Nodes evenly spaced from the start to `time_of_flight_s`, navigation frame.
#[derive(Debug, Clone, Default)]
pub struct Trajectory {
    pub planner: Planner,
    pub positions: Vec<[f64; 3]>,
    pub velocities: Vec<[f64; 3]>,
    pub masses: Vec<f64>,
    /// Thrust per unit mass [m/s^2].
    pub thrusts: Vec<[f64; 3]>,
    /// One per position when the planner plans the attitude too, otherwise empty: the vehicle is
    /// then pointed along the thrust.
    pub poses: Vec<PoseNode>,
    pub time_of_flight_s: f64,
}

impl Trajectory {
    /// The same trajectory with every vector turned by `rotation`.
    pub fn rotated(&self, rotation: &UnitQuaternion<f64>) -> Self {
        let turn = |list: &[[f64; 3]]| list.iter().map(|v| (rotation * Vector3::from(*v)).into()).collect();
        Self {
            positions: turn(&self.positions),
            velocities: turn(&self.velocities),
            thrusts: turn(&self.thrusts),
            poses: self.poses.iter().map(|pose| PoseNode {
                body_axis: rotation * pose.body_axis,
                body_rate: rotation * pose.body_rate,
                thrust_n: rotation * pose.thrust_n,
            }).collect(),
            ..self.clone()
        }
    }
}

impl From<rust_lossless::TrajectoryResult> for Trajectory {
    fn from(t: rust_lossless::TrajectoryResult) -> Self {
        Self {
            planner: Planner::Lcvx,
            positions: t.positions,
            velocities: t.velocities,
            masses: t.masses,
            thrusts: t.thrusts,
            poses: Vec::new(),
            time_of_flight_s: t.time_of_flight_s,
        }
    }
}
