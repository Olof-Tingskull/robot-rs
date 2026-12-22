//! The systems: everything that gets its turn every step. One file each, and one name each in the files in `runner/systems`.

mod physics;
mod robot;

use serde_json::Value;
use sim_rs::World;

use crate::{Runner, Scene, Systems};

pub trait System {
    fn update(&mut self, world: &mut World, dt: f64);

    /// What it wants written down in the run, if anything.
    fn note(&self) -> Option<Value> {
        None
    }
}

/// From a name in a file to the system itself.
pub fn build(name: &str, scene: &Scene, systems: &Systems, runner: &Runner) -> Result<Box<dyn System>, String> {
    match name {
        "physics" => Ok(Box::new(physics::Physics)),
        "robot" => Ok(Box::new(robot::Robot::new(scene, systems, runner)?)),
        other => Err(format!("there is no system called '{other}'")),
    }
}
