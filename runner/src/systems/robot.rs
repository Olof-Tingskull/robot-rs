//! Joins the robot to the world, as a system: every step it feels, decides, and moves its hand.
//!
//! The robot itself (how it plans and closes) is the crate `robot`, which knows nothing of any simulation. This file is
//! what would be replaced by motors and sensors on a real one.
//!
//! What it knows about the thing it reads straight from the world, exactly. That is to be made harder later, in `measure`.

use robot::{DEFAULT_GRIP_TOML, Feel, GraspPlan, GripConfig, HandCommand, Instinct, ThingShape, ThingSpec, plan_for};
use serde_json::{Value, json};
use sim_rs::{BodyId, Quat, Shape, Vec3, World};

use super::Version;

use crate::bridge::{Hand, read_feel};
use crate::record::{number, vector};
use crate::{Runner, Scene, State, System, Systems, built_from};

pub struct Robot {
    hand: Hand,
    thing: BodyId,
    plan: GraspPlan,
    brain: Instinct,
    numbers: GripConfig,
    /// Where the hand stood at first, and how long it takes to go from there to straight in front of the thing (s).
    from: Vec3,
    line_up_s: f64,
    time: f64,
    /// The last it felt and the last it ordered, for the run.
    felt: Feel,
    order: HandCommand,
    wrist: Vec3,
}

pub const BRAIN: &[(&str, &str)] = built_from![
    "math/src/lib.rs",
    "robot/config/grip.toml",
    "robot/src/edge.rs",
    "robot/src/grip.rs",
    "robot/src/hand.rs",
    "robot/src/lib.rs",
    "robot/src/thing.rs",
    "runner/src/bridge.rs",
    "runner/src/systems/robot.rs",
];

impl System for Robot {
    fn update(&mut self, state: &mut State, dt: f64) {
        let world = &mut state.world;
        self.time += dt;
        self.felt = read_feel(world, &self.hand, self.thing, dt);
        (self.order, self.wrist) = if self.time < self.line_up_s {
            self.line_up()
        } else {
            self.brain.step(&self.plan, &self.felt, &self.numbers, world.time, dt)
        };
        self.hand.apply_command(world, self.order, dt);
        self.hand.move_wrist(world, self.wrist, dt);
    }

    fn version(&self) -> Version {
        Version::of("brain instinct", BRAIN)
    }

    fn note(&self) -> Option<Value> {
        let lining_up = self.time < self.line_up_s;
        Some(json!({
            "doing": if lining_up { "LineUp".to_string() } else { format!("{:?}", self.brain.phase) },
            "feels": {
                "thumb_n": number(self.felt.thumb_n),
                "fingers_n": self.felt.fingers_n.map(number),
                "palm_n": number(self.felt.palm_n),
                "strings_n": self.felt.tendon_n.map(number),
            },
            "orders": {
                "close": self.order.close.map(number),
                "spread_rad": number(self.order.spread_rad),
                "thumb_swing_rad": number(self.order.thumb_swing_rad),
                "thumb_root_rad": number(self.order.thumb_root_rad),
                "wrist": vector(self.wrist),
            },
        }))
    }
}

impl Robot {
    pub fn new(scene: &Scene, systems: &Systems, runner: &Runner) -> Result<Self, String> {
        let task = scene.task.as_ref().ok_or("this scene has no [task] for a robot")?;
        match systems.brain.as_deref() {
            Some("instinct") => {}
            other => return Err(format!("there is no brain called '{}'", other.unwrap_or(""))),
        }
        let State { world, bodies, parts, .. } = &runner.state;
        let thing = *bodies.get(&task.take).ok_or(format!("there is no '{}' to take", task.take))?;
        let hand = parts.iter().find(|p| p.model.body("palm").is_some()).ok_or("there is no hand in the scene")?;

        let numbers = GripConfig::load_from_toml(DEFAULT_GRIP_TOML)?;
        let mut plan = plan_for(&measure(world, thing, &task.from)?, &numbers);
        let stands = world.body_state(thing);
        if !same_turn(stands.quat, plan.obj_quat) {
            return Err(format!("'{}' is turned a way the robot cannot take it", task.take));
        }
        if !same_turn(hand.turn, plan.wrist_quat) {
            return Err(format!("the hand is not turned for taking from {}", task.from));
        }

        // The plan is made for a thing at a place of its own choosing: move it to where the thing really stands.
        let mut away = stands.pos - plan.obj_pos;
        away.z = 0.0;
        plan.wrist_grasp = plan.wrist_grasp + away;
        plan.wrist_start = plan.wrist_start + away;
        let [x, y, z] = task.r#move;
        plan.carry_offset = Vec3::new(x, y, z);
        let line_up_s = (plan.wrist_start - hand.at).len() / numbers.timing.line_up_m_s;

        Ok(Self {
            hand: Hand::from_model(world, hand.model.clone(), hand.at, hand.turn)?,
            thing,
            brain: Instinct::new(&plan),
            plan,
            numbers,
            from: hand.at,
            line_up_s,
            time: 0.0,
            felt: Feel::default(),
            order: HandCommand::default(),
            wrist: hand.at,
        })
    }

    /// On its way to stand straight in front of the thing: the hand open, starting and stopping gently.
    fn line_up(&self) -> (HandCommand, Vec3) {
        let u = self.time / self.line_up_s;
        let share = u * u * (3.0 - 2.0 * u);
        (HandCommand::default(), self.from + (self.plan.wrist_start - self.from) * share)
    }
}

/// What the robot is told about the thing: its shape, size, weight and friction.
fn measure(world: &World, thing: BodyId, from: &str) -> Result<ThingSpec, String> {
    let body = &world.bodies[thing];
    let (shape, size_m) = match body.shape {
        Shape::Cylinder { radius, half_height } => (ThingShape::Cylinder, vec![2.0 * radius, 2.0 * half_height]),
        Shape::Box { half } => (ThingShape::Cuboid, vec![2.0 * half.x, 2.0 * half.y, 2.0 * half.z]),
        Shape::Sphere { radius } => (ThingShape::Sphere, vec![2.0 * radius; 3]),
        Shape::Ellipsoid { radii } => (ThingShape::Sphere, vec![2.0 * radii.x, 2.0 * radii.y, 2.0 * radii.z]),
        other => return Err(format!("the robot cannot take a {other:?}")),
    };
    Ok(ThingSpec {
        name: String::new(),
        shape,
        size_mm: size_m.iter().map(|m| m * 1000.0).collect(),
        standing: body.quat.rotate(Vec3::Z).z > 0.99,
        weight_g: 1000.0 / body.inv_mass,
        from_side: match from {
            "side" => true,
            "above" => false,
            other => return Err(format!("the hand comes from the 'side' or from 'above', not '{other}'")),
        },
        friction: body.material.friction,
        rolling: 0.0,
    })
}

/// Turned the same way, to within about a degree.
fn same_turn(a: Quat, b: Quat) -> bool {
    (a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z).abs() > 0.99996
}
