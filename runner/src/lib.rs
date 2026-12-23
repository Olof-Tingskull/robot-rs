//! The runner: builds a world from a scene, then steps a list of systems.
//!
//! - `setup`: the files a run is set up from (scenes, parts, systems)
//! - `furniture`: cupboards with doors and drawers, built out of a few words in a part
//! - `settings`: what a run is set to, and `unlike`: a world that is not as it is thought to be
//! - `systems`: what gets its turn every step (the instincts, the hardware, the physics)
//! - `bridge`: the same between the hand and the built-in brain (`robot`), the older way of steering
//! - `live`: a world that stays, to be steered piece by piece
//! - `record`: writes down what happened, and saves it as a run in the data folder

pub mod bridge;
mod furniture;
pub mod live;
pub mod record;
pub mod settings;
pub mod setup;
pub mod systems;
pub mod unlike;

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::atomic::{AtomicUsize, Ordering};

use sim_rs::{BodyId, ModelInstance, Quat, Vec3, World};

pub use setup::{Place, Scene, Systems};
pub use systems::System;
use systems::hardware::{arm, hand};
use systems::instincts;

/// Does something with every one in a list, six at a time: the owner's computer runs hot.
pub fn at_once<T: Sync>(list: &[T], work: impl Fn(&T) + Sync) {
    let next = AtomicUsize::new(0);
    std::thread::scope(|threads| {
        for _ in 0..list.len().min(6) {
            threads.spawn(|| {
                while let Some(one) = list.get(next.fetch_add(1, Ordering::Relaxed)) {
                    work(one);
                }
            });
        }
    });
}

/// A part that has been put into the world: its joints and motors by name, and where it was put.
#[derive(Clone)]
pub struct Part {
    pub file: PathBuf,
    pub model: ModelInstance,
    pub at: Vec3,
    pub turn: Quat,
    pub is_robot: bool,
    /// Its chairs and tables can be moved.
    pub loose: bool,
}

/// The number of every body, by its name in the part files.
pub type Names = BTreeMap<String, BodyId>;

/// Everything that is, at one moment. The systems work on it; a copy of it is all it takes to go back.
#[derive(Clone)]
pub struct State {
    /// Everything there is and how it moves. Knows its bodies only by number.
    pub world: World,
    pub bodies: Names,
    pub parts: Vec<Part>,
    /// What the hand is told.
    pub orders: hand::Orders,
    /// The instincts that are on.
    pub instincts: instincts::hand::Active,
    /// The same two for the arm that hangs in ropes, if that is the robot here.
    pub arm: Option<arm::Orders>,
    pub going: Option<instincts::arm::Going>,
    /// What the robot thinks of the bodies, where that is not how they are.
    pub thought: BTreeMap<BodyId, unlike::Thought>,
}

pub struct Runner {
    pub state: State,
    pub systems: Vec<Box<dyn System>>,
    pub dt: f64,
    pub steps: usize,
}

impl Runner {
    pub fn new(scene: &Scene, systems: &Systems) -> Result<Self, String> {
        let [x, y, z] = scene.gravity;
        let mut world = World::new(Vec3::new(x, y, z));
        world.solver_cfg.iterations = systems.iterations;
        let mut state = State {
            world,
            bodies: BTreeMap::new(),
            parts: Vec::new(),
            orders: Default::default(),
            instincts: Default::default(),
            arm: None,
            going: None,
            thought: BTreeMap::new(),
        };
        state.add_part("runner/parts/kitchen/room.toml", scene.kitchen()?, None, scene.loose)?;
        for add in &scene.add {
            state.add_part(&add.part, add.place(), None, false)?;
        }
        if let Some(chance) = scene.shuffle {
            state.shuffle(chance)?;
        }
        if let Some(hardware) = &systems.hardware {
            state.add_part(hardware, scene.robot_place(systems)?, Some(&systems.robot_text()?), false)?;
        }

        unlike::make(&mut state, &systems.name)?;
        if systems.has_arm()? {
            state.hang(&systems::arm_of(systems, scene)?);
        }

        let steps = (scene.seconds / systems.dt).round() as usize;
        let mut runner = Self { state, systems: Vec::new(), dt: systems.dt, steps };
        for name in &systems.run {
            let system = systems::build(name, scene, systems, &runner)?;
            runner.systems.push(system);
        }
        Ok(runner)
    }

    /// One step: every system gets its turn, in order.
    pub fn step(&mut self) {
        for system in &mut self.systems {
            system.update(&mut self.state, self.dt);
        }
    }
}

#[derive(serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct Shuffle {
    most_m: f64,
    most_deg: f64,
}

impl State {
    /// Moves everything loose a little along what it stands on, and turns it. The same chance gives the same places.
    fn shuffle(&mut self, chance: u64) -> Result<(), String> {
        let most: Shuffle = toml::from_str(include_str!("../shuffle.toml")).map_err(|e| format!("shuffle.toml: {e}"))?;
        let mut luck = chance.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
        let mut between = |most: f64| {
            luck ^= luck << 13;
            luck ^= luck >> 7;
            luck ^= luck << 17;
            most * (2.0 * (luck >> 11) as f64 / (1u64 << 53) as f64 - 1.0)
        };
        for id in self.bodies.values() {
            let hangs = self.world.joints.iter().any(|joint| joint.a == *id || joint.b == *id);
            let body = &mut self.world.bodies[*id];
            if body.is_static || body.part_of.is_some() || hangs {
                continue;
            }
            let (x, y, turn) = (between(most.most_m), between(most.most_m), between(most.most_deg.to_radians()));
            body.pos = body.pos + Vec3::new(x, y, 0.0);
            body.quat = Quat::from_axis_angle(Vec3::Z, turn).mul(body.quat).normalized();
            body.sync_inertia();
        }
        Ok(())
    }

    /// Hangs the arm in its ropes, each as tight as it has to be.
    fn hang(&mut self, body: &robot::arm::Arm) {
        let orders = arm::Orders::at_start(body);
        for (rope, length) in self.parts.iter().filter(|part| part.is_robot).flat_map(|part| &part.model.cable_ids).zip(&orders.ropes) {
            self.world.cables[*rope].rest_length = *length;
        }
        self.arm = Some(orders);
        self.going = arm::posture(self).map(|(posture, _)| instincts::arm::Going::stay(posture));
    }

    fn add_part(&mut self, part: &str, place: Place, robot: Option<&str>, loose: bool) -> Result<(), String> {
        let (file, at, turn) = (setup::part_file(part), place.at(), place.turn());
        let spec = robot.map_or_else(|| setup::load_part(&file, loose), |text| setup::part_from(text, &file, loose))?;
        let model = spec.spawn(&mut self.world, at, turn)?;
        for (name, id) in &model.body_map {
            if self.bodies.insert(name.clone(), *id).is_some() {
                return Err(format!("two bodies are called '{name}'"));
            }
        }
        self.parts.push(Part { file, model, at, turn, is_robot: robot.is_some(), loose });
        Ok(())
    }
}

/// How hard bodies whose names begin so press on a body (N): "thumb" is the whole thumb.
pub fn press(world: &World, bodies: &Names, by: &str, on: &str, dt: f64) -> f64 {
    let Some(&on) = bodies.get(on) else { return 0.0 };
    let named = |id| bodies.iter().any(|(name, b)| *b == id && name.starts_with(by));
    world.contacts_on(on, dt).filter(|c| c.normal_n > 0.0 && named(c.other)).map(|c| c.normal_n).sum()
}
