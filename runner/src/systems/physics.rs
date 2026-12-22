//! The physics as a system: forces, collisions and joints. Without it, nothing moves.
//!
//! The physics itself is the crate `simulation`. It already works on the world, so there is nothing to translate.

use sim_rs::World;

use super::System;

pub struct Physics;

impl System for Physics {
    fn update(&mut self, world: &mut World, dt: f64) {
        world.step(dt);
    }
}
