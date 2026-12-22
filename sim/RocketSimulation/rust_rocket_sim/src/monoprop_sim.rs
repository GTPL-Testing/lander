//! One Monoprop flight: launch from the pad, hover at 1 m, land. The plant is `monoprop.rs`; the
//! firmware and ground station that fly it are in `monoprop_controller.rs`.

use crate::monoprop::Monoprop;
use crate::monoprop_controller::MonopropController;
use crate::wind_sim::WindModel;
use monoprop_common::{ActuatorCommand, FlightPhase};
use nalgebra::Vector3;

#[derive(Debug, Clone, Copy)]
pub struct Sample {
    pub t: f64,
    pub pos: Vector3<f64>, // reported position (same frame the controller sees)
    pub vel: Vector3<f64>,
    pub tilt: f64,
    pub thrust: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Outcome {
    Landed,
    Crashed(&'static str),
    /// The firmware cut the motors, with its reason
    Terminated(String),
    Timeout,
}

pub struct MonopropSim {
    pub body: Monoprop,
    pub controller: MonopropController,
    pub t: f64,
    pub dt: f64,
    /// When the operator launches [s]
    pub launch_time: f64,
    /// When the operator sends `land` [s]
    pub land_time: f64,
    pub max_time: f64,
    pub cmd: ActuatorCommand,
    pub log: Vec<Sample>,
    /// Last touchdown: (time, position, vertical speed just before contact)
    pub touchdown: Option<(f64, Vector3<f64>, f64)>,
    pub outcome: Option<Outcome>,
    pub wind_model: Option<WindModel>,
    launched: bool,
    land_sent: bool,
}

impl MonopropSim {
    /// On the pad this waits a second and launches; in the air it is already flying.
    pub fn new(body: Monoprop) -> Self {
        let launch_time = if body.on_ground { 1.0 } else { 0.0 };
        Self {
            body,
            controller: MonopropController::new(),
            t: 0.0,
            dt: 0.01,
            launch_time,
            land_time: launch_time + 9.0,
            max_time: 30.0,
            cmd: ActuatorCommand::default(),
            log: Vec::new(),
            touchdown: None,
            outcome: None,
            wind_model: None,
            launched: false,
            land_sent: false,
        }
    }

    /// One physics tick. Returns false once the flight has an outcome.
    pub fn step(&mut self) -> bool {
        if self.outcome.is_some() {
            return false;
        }
        // The firmware's clock starts at 1 s: it treats time zero as "no time yet"
        let now_us = 1_000_000 + (self.t * 1e6).round() as u64;
        self.cmd = self.controller.step(&self.body, now_us);
        if !self.launched && self.t >= self.launch_time {
            self.launched = true;
            self.controller.launch(now_us, (self.body.thrust / self.body.p.thrust_max) as f32);
        }
        if !self.land_sent && self.t >= self.land_time {
            self.land_sent = true;
            self.controller.land(now_us);
        }

        if let Some(wind) = &mut self.wind_model {
            self.body.wind = wind.step(self.body.position.z, self.dt, self.t);
        }
        let was_on_ground = self.body.on_ground;
        let vz_before = self.body.velocity.z;
        let [theta, phi] = self.cmd.gimbal_rad.map(f64::from);
        self.body.step((theta, phi, self.cmd.thrust_norm as f64 * self.body.p.thrust_max), self.dt);
        self.t += self.dt;

        if self.body.on_ground && !was_on_ground {
            self.touchdown = Some((self.t, self.body.position, vz_before));
        }
        self.log.push(Sample {
            t: self.t,
            pos: self.body.reported_position(),
            vel: self.body.velocity,
            tilt: self.body.tilt(),
            thrust: self.body.thrust,
        });

        self.outcome = if let Some(reason) = self.controller.terminated() {
            Some(Outcome::Terminated(reason))
        } else if self.body.on_ground && !was_on_ground && vz_before < -1.5 {
            Some(Outcome::Crashed("hard touchdown > 1.5 m/s"))
        } else if self.controller.phase() == FlightPhase::Landed && self.body.on_ground && self.body.thrust < 0.1 {
            Some(Outcome::Landed)
        } else if self.t >= self.max_time {
            Some(Outcome::Timeout)
        } else {
            None
        };
        self.outcome.is_none()
    }

    pub fn run(&mut self) -> Outcome {
        while self.step() {}
        self.outcome.clone().unwrap()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{batch, monoprop::MonopropParams};

    /// The firmware's state machine and the ground station's MPC, together, from the pad and back.
    /// Before the MPC knew the throttle slew limit and the landing target moved down gradually, this
    /// flight bounced by 0.3 m at hover and hit the pad at 2.6 m/s.
    #[test]
    fn real_flight_code_hovers_and_lands_softly() {
        for (x, y, z) in [(0.0, 0.0, 0.0), (0.4, -0.3, 0.0), (0.3, 0.2, 1.3)] {
            let mut sim = batch::sim_from(MonopropParams::default(), Vector3::new(x, y, z), Vector3::zeros());
            sim.run();
            let m = batch::grade(&sim);
            assert_eq!(m.outcome, Outcome::Landed, "from ({x}, {y}, {z}): {m:?}");
            assert!(m.hover_rms_err < 0.05 && m.touchdown_xy_err < 0.05 && m.touchdown_vz > -0.6, "{m:?}");
        }
    }
}
