//! The robot's hardware as a system: the arm, the hand, or the arm with the hand, by what its file says it is made of. It does
//! as it is ordered, and is the only way to the world.

pub mod arm;
pub mod hand;
pub mod motors;

use super::{System, Version, arm_of, motors_of};
use crate::{Runner, Scene, State, Systems, built_from, setup};

pub struct Hardware {
    hand: Option<hand::Hand>,
    arm: Option<arm::Arm>,
    version: Version,
}

impl Hardware {
    pub fn new(scene: &Scene, systems: &Systems, runner: &Runner) -> Result<Self, String> {
        let has_hand = runner.state.parts.iter().any(|part| part.is_robot && !part.model.tendons.is_empty());
        let has_arm = runner.state.arm.is_some();
        let (name, made_of) = match (has_arm, has_hand) {
            (true, true) => ("arm with hand", [ARM, HAND].concat()),
            (true, false) => ("arm", ARM.to_vec()),
            (false, true) => ("hand", HAND.to_vec()),
            (false, false) => return Err("the robot has neither an arm nor a hand".into()),
        };
        // As its file says: other motors, and what is wrong with them, are the run's settings and no other version.
        let mut version = Version::of(name, &made_of);
        version.made_of += &setup::robot_text(&super::hardware(systems)?)?;
        Ok(Self {
            hand: has_hand.then(|| Ok::<_, String>(hand::Hand { motors: motors_of(systems, runner)? })).transpose()?,
            arm: has_arm.then(|| Ok::<_, String>(arm::Arm { body: arm_of(systems, scene)?, motors: motors_of(systems, runner)? })).transpose()?,
            version,
        })
    }
}

const HAND: &[(&str, &str)] = built_from!["runner/src/systems/hardware/hand.rs", "runner/src/systems/hardware/motors.rs"];
const ARM: &[(&str, &str)] = built_from!["runner/src/systems/hardware/arm.rs", "runner/src/systems/hardware/motors.rs"];

impl System for Hardware {
    fn update(&mut self, state: &mut State, dt: f64) {
        if let Some(hand) = &mut self.hand {
            hand.update(state, dt);
        }
        if let Some(arm) = &mut self.arm {
            arm.update(state, dt);
        }
    }

    fn version(&self) -> Version {
        self.version.clone()
    }

    fn told(&self, state: &State) -> Option<serde_json::Value> {
        self.arm.as_ref()?.told(state)
    }
}
