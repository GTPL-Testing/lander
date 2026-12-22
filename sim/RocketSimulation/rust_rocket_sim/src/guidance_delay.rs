//! Guidance that takes time. The flight computer solves on its own thread and flies on while it
//! waits (`AsyncGuidance`); here the same planner answers after a fixed simulated delay, so flights
//! see a late plan and still repeat exactly.
use Lander::algorithms::{GuidanceInput, GuidanceOutcome, GuidancePlanner};

/// The landing planner's search for a time of flight [s]: about ten solves.
pub const SEARCH_DELAY_S: f64 = 0.8;
/// Every plan [s]: one solve, or a few when the first is infeasible.
pub const PLAN_DELAY_S: f64 = 0.2;

pub struct DelayedGuidance<P> {
    planner: P,
    search_s: f64,
    plan_s: f64,
    /// The finished solve, its phase, and when the flight software may see it.
    waiting: Option<(f64, u32, GuidanceOutcome)>,
}

impl<P: GuidancePlanner> DelayedGuidance<P> {
    pub fn new(planner: P, search_s: f64, plan_s: f64) -> Self {
        Self { planner, search_s, plan_s, waiting: None }
    }
}

impl<P: GuidancePlanner> GuidancePlanner for DelayedGuidance<P> {
    fn plan(&mut self, input: &GuidanceInput) -> GuidanceOutcome {
        if let Some((ready_at, phase_id, outcome)) = self.waiting.take() {
            if input.time + 1e-9 < ready_at {
                self.waiting = Some((ready_at, phase_id, outcome));
                return GuidanceOutcome::Pending;
            }
            if phase_id == input.phase_id {
                return outcome;
            }
        }
        let outcome = self.planner.plan(input);
        // `Pending` from a planner that does not run on a thread: it searched, and plans next time.
        let delay = if matches!(outcome, GuidanceOutcome::Pending) { self.search_s } else { self.plan_s };
        if delay <= 0.0 {
            return outcome;
        }
        self.waiting = Some((input.time + delay, input.phase_id, outcome));
        GuidanceOutcome::Pending
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use Lander::algorithms::Trajectory;
    use Lander::state::FlightPhase;

    /// Searches on the first call of a phase, then plans.
    struct Searching(Option<u32>);

    impl GuidancePlanner for Searching {
        fn plan(&mut self, input: &GuidanceInput) -> GuidanceOutcome {
            if self.0 != Some(input.phase_id) {
                self.0 = Some(input.phase_id);
                return GuidanceOutcome::Pending;
            }
            GuidanceOutcome::Ready { trajectory: Trajectory::default(), planned_at: input.time }
        }
    }

    fn at(time: f64, phase_id: u32) -> GuidanceInput {
        GuidanceInput {
            time,
            phase: FlightPhase::Descent,
            phase_id,
            position: [0.0; 3],
            velocity: [0.0; 3],
            attitude: nalgebra::UnitQuaternion::identity(),
            angular_velocity: nalgebra::Vector3::zeros(),
            mass_kg: 72.0,
            dry_mass_kg: 55.88,
            target: [0.0; 3],
            max_velocity_m_s: 15.0,
        }
    }

    #[test]
    fn plans_arrive_late_and_only_for_their_own_phase() {
        let mut guidance = DelayedGuidance::new(Searching(None), 0.8, 0.2);
        let mut planned_at = |time, phase_id| match guidance.plan(&at(time, phase_id)) {
            GuidanceOutcome::Ready { planned_at, .. } => Some(planned_at),
            GuidanceOutcome::Pending => None,
            other => panic!("{other:?}"),
        };
        assert_eq!(planned_at(1.0, 1), None); // search until 1.8
        assert_eq!(planned_at(1.7, 1), None);
        assert_eq!(planned_at(1.8, 1), None); // search done
        assert_eq!(planned_at(1.82, 1), None); // plan until 2.02
        assert_eq!(planned_at(2.0, 1), None);
        assert_eq!(planned_at(2.02, 1), Some(1.82));
        // A solve left over from phase 1 is not flown in phase 2, which searches again.
        assert_eq!(planned_at(3.0, 1), None);
        assert_eq!(planned_at(3.2, 2), None);
        assert_eq!(planned_at(3.4, 2), None);
        assert_eq!(planned_at(4.0, 2), None);
        assert_eq!(planned_at(4.02, 2), None);
        assert_eq!(planned_at(4.22, 2), Some(4.02));
    }
}
