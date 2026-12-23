//! The physics as a system: forces, collisions and joints. Without it, nothing moves.
//!
//! The physics itself is the crate `simulation`. It already works on the world, so there is nothing to translate.

use super::{System, Version};
use crate::{State, built_from};

pub struct Physics;

impl System for Physics {
    fn update(&mut self, state: &mut State, dt: f64) {
        state.world.step(dt);
    }

    fn version(&self) -> Version {
        Version::of("physics", PHYSICS)
    }
}

pub const PHYSICS: &[(&str, &str)] = built_from![
    "math/src/lib.rs",
    "simulation/src/api.rs",
    "simulation/src/body.rs",
    "simulation/src/collide.rs",
    "simulation/src/gjk.rs",
    "simulation/src/joint.rs",
    "simulation/src/lib.rs",
    "simulation/src/rope.rs",
    "simulation/src/solver.rs",
    "simulation/src/spec.rs",
    "simulation/src/tendon.rs",
    "simulation/src/world.rs",
];
