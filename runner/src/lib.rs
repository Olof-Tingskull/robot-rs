//! The runner: builds a world from a scene, then steps a list of systems.
//!
//! - `setup`: the files a run is set up from (scenes, parts, systems)
//! - `systems`: what gets its turn every step (the physics, the robot)
//! - `bridge`: carries the robot's orders to the simulated hand, and what that hand feels back to the robot
//! - `record`: writes down what happened, and saves it as a run in the data folder
//! - `reading`: everything that reads a saved run: the benchmarks, and a run told in words

pub mod bridge;
pub mod reading;
pub mod record;
pub mod setup;
pub mod systems;

use std::collections::BTreeMap;

use sim_rs::{BodyId, ModelInstance, Quat, Vec3, World};

pub use setup::{Scene, Systems};
pub use systems::System;

/// A part that has been put into the world: its joints and motors by name, and where it was put.
pub struct Part {
    pub model: ModelInstance,
    pub at: Vec3,
    pub turn: Quat,
}

pub struct Runner {
    /// Everything there is and how it moves. Knows its bodies only by number.
    pub world: World,
    /// The number of every body, by its name in the part files.
    pub bodies: BTreeMap<String, BodyId>,
    pub parts: Vec<Part>,
    pub systems: Vec<Box<dyn System>>,
    pub dt: f64,
    pub steps: usize,
}

impl Runner {
    pub fn new(scene: &Scene, systems: &Systems) -> Result<Self, String> {
        let [x, y, z] = scene.gravity;
        let mut runner = Self {
            world: World::new(Vec3::new(x, y, z)),
            bodies: BTreeMap::new(),
            parts: Vec::new(),
            systems: Vec::new(),
            dt: systems.dt,
            steps: (scene.seconds / systems.dt).round() as usize,
        };
        runner.world.solver_cfg.iterations = systems.iterations;

        for add in &scene.add {
            runner.add_part(&add.file(), add.place(), add.turn())?;
        }
        for name in &systems.run {
            let system = systems::build(name, scene, systems, &runner)?;
            runner.systems.push(system);
        }
        Ok(runner)
    }

    fn add_part(&mut self, file: &std::path::Path, at: Vec3, turn: Quat) -> Result<(), String> {
        let model = setup::load_part(file)?.spawn(&mut self.world, at, turn)?;
        for (name, id) in &model.body_map {
            if self.bodies.insert(name.clone(), *id).is_some() {
                return Err(format!("two bodies are called '{name}'"));
            }
        }
        self.parts.push(Part { model, at, turn });
        Ok(())
    }

    /// One step: every system gets its turn, in order.
    pub fn step(&mut self) {
        for system in &mut self.systems {
            system.update(&mut self.world, self.dt);
        }
    }
}
