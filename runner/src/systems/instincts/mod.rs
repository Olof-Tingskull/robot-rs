//! The robot's instincts: what it does by itself, all the time, without being told each time. One system for the whole robot:
//! which of them there is a use for depends on what it is made of.
//!
//! They may look at everything, and can do nothing but order the hardware. A change here is a new version, and touches every
//! thing the robot can do.

pub mod arm;
pub mod hand;

use super::{System, Version};
use crate::{State, built_from};

pub struct Instincts {
    /// If it has an arm.
    pub arm: Option<arm::Steady>,
}

impl System for Instincts {
    fn update(&mut self, state: &mut State, dt: f64) {
        hand::update(state, dt);
        if let Some(arm) = &mut self.arm {
            arm.update(state, dt);
        }
    }

    fn version(&self) -> Version {
        Version::of("instincts", built_from![
            "runner/src/systems/instincts/mod.rs", "runner/src/systems/instincts/hand.rs", "runner/src/systems/instincts/arm.rs",
            "robot/src/arm/ropes.rs", "robot/src/arm/calm.rs", "robot/src/arm/reach.rs", "robot/src/arm/mod.rs",
        ])
    }
}
