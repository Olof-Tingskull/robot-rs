//! The robot that hangs in ropes: what it knows of its own body, and the sums it needs.
//!
//! - here: where every part of it is for a posture, and how heavy it is to hold
//! - `ropes`: how hard each rope has to pull
//! - `calm`: how to let ropes out and in so that a swing dies, when they are too few to hold the box still
//! - `reach`: the posture that puts the hand somewhere
//! - `clash`: whether a posture is in the way of something
//! - `way`: how to get from one posture to another without hitting anything, and how fast
//! - `solid`: the things in the room, as it sees them

pub mod calm;
pub mod clash;
pub mod reach;
pub mod ropes;
pub mod solid;
pub mod way;

use math::{Quat, Vec3};
use serde::{Deserialize, Serialize};

use ropes::Rope;

pub const G: f64 = 9.81;
pub const JOINTS: usize = 7;

/// How it holds itself: where the box hangs, and each joint's angle, from the box to the hand.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Posture {
    pub body: [f64; 3],
    pub joints: [f64; JOINTS],
}

/// Where a part is, against where it was when the arm hung straight down at the start.
#[derive(Clone, Copy, Debug)]
pub struct Moved {
    pub turn: Quat,
    at: Vec3,
}

/// The robot as its own file describes it (`robot/config/arm.toml`).
#[derive(Clone, Debug)]
pub struct Arm {
    pub limits: Limits,
    /// The box: where its middle was at the start, half its sides, what it weighs.
    pub start: Vec3,
    pub half: Vec3,
    pub ropes: Vec<Rope>,
    pub rope_n_m: f64,
    /// Whether the box hangs as its weight will have it. With six ropes or more they hold it level.
    pub leans: bool,
    /// What the hand carries just now, if that makes it lean: seen as `weights`.
    pub load: Option<(Vec3, f64)>,
    pub joints: Vec<Joint>,
    /// Weights: what each joint carries nearest it (0: the box itself), where it was at the start, kg.
    pub weights: Vec<(usize, Vec3, f64)>,
    /// Its outside, as balls: the joint before it, the middle, the radius.
    pub balls: Vec<(usize, Vec3, f64)>,
    /// The hand's middle at the start. It points down.
    pub hand: Vec3,
    pub hand_radius: f64,
    /// Where the box is looked for: the least and the most, along the floor both ways.
    pub room: [(f64, f64); 2],
}

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Limits {
    pub winch_m_s: f64,
    pub least_n: f64,
    pub most_n: f64,
    pub touch_m: f64,
    pub holds_n: f64,
    pub holds_nm: f64,
    pub low_m: f64,
    pub high_m: f64,
    pub haste: f64,
    pub makes_up: f64,
    pub behind_m: f64,
    pub calms_s: f64,
    /// How hard the winches hold against the box's speed (N·s/m) and its turning (N·m·s).
    #[serde(default = "stills")]
    pub stills: (f64, f64),
    /// How fast a motor pushes harder when its joint hangs behind (a second).
    #[serde(default)]
    pub pushes: f64,
}

#[derive(Clone, Debug)]
pub struct Joint {
    pub name: String,
    pub anchor: Vec3,
    pub axis: Vec3,
    pub least: f64,
    pub most: f64,
    /// How fast it may turn (rad/s).
    pub speed: f64,
    /// Its motor's stiffness, and what brakes it.
    pub stiff: f64,
    pub brakes: f64,
}

/// What the hand holds, seen from the hand as it was at the start.
#[derive(Clone, Debug, Default)]
pub struct Held {
    pub name: String,
    pub kg: f64,
    pub middle: Vec3,
    pub points: Vec<Vec3>,
}

impl Moved {
    pub fn place(&self, was: Vec3) -> Vec3 {
        self.at + self.turn.rotate(was)
    }

    /// Where something that is here now would have been at the start.
    pub fn back(&self, is: Vec3) -> Vec3 {
        self.turn.conj().rotate(is - self.at)
    }
}

impl Arm {
    pub fn load(text: &str) -> Result<Self, String> {
        let file: File = toml::from_str(text).map_err(|e| e.to_string())?;
        let find = |name: &str| file.body.iter().find(|b| b.name == name).ok_or(format!("the arm has no '{name}'"));
        let (body, hand) = (find("body")?, find("hand")?);
        let start = vec3(body.pos);
        let ropes = file.cable.iter().map(|rope| Ok(Rope { hook: vec3(find(&rope.a)?.pos), on_body: vec3(rope.local_b) }));
        // What comes after the arm's own joints are the hand's fingers.
        let joints = file.joint.iter().take(JOINTS).map(|joint| {
            let motor = file.servo.iter().find(|m| m.joint == joint.name).ok_or(format!("'{}' has no motor", joint.name))?;
            let limits = joint.limits_deg.ok_or(format!("'{}' has no stops", joint.name))?;
            Ok(Joint {
                name: joint.name.clone(),
                anchor: vec3(joint.anchor),
                axis: vec3(joint.axis),
                least: limits[0].to_radians(),
                most: limits[1].to_radians(),
                speed: motor.degrees_s.ok_or(format!("how fast does '{}' turn? degrees_s", joint.name))?.to_radians(),
                stiff: motor.kp,
                brakes: joint.damping,
            })
        });
        // The joint a part hangs from, counted from 1.
        let after = |name: &str| file.joint.iter().position(|joint| joint.child == name).map_or(0, |at| (at + 1).min(JOINTS));
        let mut balls = Vec::new();
        for part in &file.body {
            let after = after(part.part_of.as_ref().unwrap_or(&part.name));
            if after == 0 {
                continue;
            }
            let (radius, half) = match (part.radius, part.half) {
                (Some(radius), _) => (radius, part.half_height.unwrap_or(0.0)),
                // A finger, or the palm: as wide as it is, and as long.
                (None, Some([x, y, z])) => (x.max(y), (z - x.max(y)).max(0.0)),
                _ => continue,
            };
            let turn = part.quat.map_or(Quat::IDENTITY, |[w, x, y, z]| Quat { w, x, y, z });
            let count = (2.0 * half / radius).ceil() as usize;
            let along = |k: usize| if count == 0 { 0.0 } else { half * (2.0 * k as f64 / count as f64 - 1.0) };
            balls.extend((0..=count).map(|k| (after, vec3(part.pos) + turn.rotate(Vec3::Z * along(k)), radius)));
        }
        Ok(Self {
            limits: file.arm,
            start,
            half: vec3(body.half.ok_or("the arm's body has no size")?),
            ropes: ropes.collect::<Result<_, String>>()?,
            rope_n_m: file.cable.first().ok_or("the arm has no ropes")?.elastic.stiffness,
            leans: file.cable.len() < 6,
            load: None,
            joints: joints.collect::<Result<_, String>>()?,
            weights: file.body.iter().filter_map(|b| Some((after(&b.name), vec3(b.pos), b.mass?))).collect(),
            balls,
            hand: vec3(hand.pos),
            hand_radius: hand.radius.ok_or("the hand has no radius")?,
            room: [(0.4, 4.2), (0.4, 3.8)],
        })
    }

    /// The same, hung up somewhere else.
    pub fn moved(mut self, by: Vec3) -> Self {
        self.start = self.start + by;
        self.hand = self.hand + by;
        self.ropes.iter_mut().for_each(|rope| rope.hook = rope.hook + by);
        self.joints.iter_mut().for_each(|joint| joint.anchor = joint.anchor + by);
        self.weights.iter_mut().for_each(|(_, at, _)| *at = *at + by);
        self.balls.iter_mut().for_each(|(_, at, _)| *at = *at + by);
        self.limits.low_m += by.z;
        self.limits.high_m += by.z;
        self.room = [(by.x, self.room[0]), (by.y, self.room[1])].map(|(by, (least, most))| (least + by, most + by));
        self
    }

    /// Where each part is: first the box, then what comes after each joint.
    pub fn parts(&self, posture: &Posture) -> [Moved; JOINTS + 1] {
        self.parts_of(vec3(posture.body), self.lean(posture), &posture.joints)
    }

    /// The same when the box is not level.
    pub fn parts_of(&self, body: Vec3, turn: Quat, joints: &[f64; JOINTS]) -> [Moved; JOINTS + 1] {
        let mut now = Moved { turn, at: body - turn.rotate(self.start) };
        let mut parts = [now; JOINTS + 1];
        for ((joint, angle), part) in self.joints.iter().zip(joints).zip(&mut parts[1..]) {
            let anchor = now.place(joint.anchor);
            let turn = now.turn.mul(Quat::from_axis_angle(joint.axis, *angle)).normalized();
            now = Moved { turn, at: anchor - turn.rotate(joint.anchor) };
            *part = now;
        }
        parts
    }

    /// How the box leans when it hangs still there: so that its weight, and the arm's, do not turn it in its ropes.
    pub fn lean(&self, posture: &Posture) -> Quat {
        const ENOUGH_NM: f64 = 0.005;
        const TINY: f64 = 1e-4;
        const MOST: f64 = 0.15;
        let mut turn = Quat::IDENTITY;
        if !self.leans {
            return turn;
        }
        let at = vec3(posture.body);
        let parts = self.parts_of(at, turn, &posture.joints);
        let loads = self.weights.iter().copied().chain(self.load.map(|(was, kg)| (JOINTS, was, kg)));
        let (kg, middle) = loads.fold((0.0, Vec3::ZERO), |(all, sum), (after, was, kg)| (all + kg, sum + (parts[after].place(was) - at) * kg));
        let turned_by = |turn: Quat| {
            let pulls = ropes::carry(&self.ropes, at, turn, kg * G);
            ropes::gives(&self.ropes, at, turn, &pulls).1 + turn.rotate(middle).cross(-Vec3::Z * G)
        };
        for _ in 0..8 {
            let now = turned_by(turn);
            if now.len() < ENOUGH_NM {
                break;
            }
            let by = [Vec3::X, Vec3::Y, Vec3::Z].map(|axis| (turned_by(Quat::from_axis_angle(axis, TINY).mul(turn)) - now) * (1.0 / TINY));
            let step = vec3(ropes::shares(by, -now).unwrap_or([0.0; 3]));
            let Some(axis) = (step.len() > 1e-9).then(|| step.normalized_or(Vec3::Z)) else { break };
            turn = Quat::from_axis_angle(axis, step.len().min(MOST)).mul(turn).normalized();
        }
        turn
    }

    /// The hand: its middle, and how it is turned against hanging straight down.
    pub fn hand_of(&self, parts: &[Moved; JOINTS + 1]) -> (Vec3, Quat) {
        let last = &parts[JOINTS];
        (last.place(self.hand), last.turn)
    }

    /// Each joint's line in the room: a point on it, and its way.
    pub fn line(&self, parts: &[Moved; JOINTS + 1], joint: usize) -> (Vec3, Vec3) {
        let (part, joint) = (&parts[joint], &self.joints[joint]);
        (part.place(joint.anchor), part.turn.rotate(joint.axis))
    }

    /// How hard the whole of it pulls down on the ropes (N), and how it turns the box about its middle (N·m).
    pub fn weight(&self, parts: &[Moved; JOINTS + 1], held: Option<&Held>) -> (f64, Vec3) {
        let middle = parts[0].place(self.start);
        self.all_weights(held).fold((0.0, Vec3::ZERO), |(down, turns), (after, was, kg)| {
            let arm = parts[after].place(was) - middle;
            (down + kg * G, turns + arm.cross(-Vec3::Z * (kg * G)))
        })
    }

    /// What each joint's motor has to hold up (N·m).
    pub fn carries(&self, parts: &[Moved; JOINTS + 1], held: Option<&Held>) -> [f64; JOINTS] {
        std::array::from_fn(|joint| {
            let (at, axis) = self.line(parts, joint);
            let after = self.all_weights(held).filter(|(after, ..)| *after > joint);
            after.map(|(after, was, kg)| axis.dot((parts[after].place(was) - at).cross(Vec3::Z * (kg * G)))).sum()
        })
    }

    fn all_weights<'a>(&'a self, held: Option<&'a Held>) -> impl Iterator<Item = (usize, Vec3, f64)> + 'a {
        self.weights.iter().copied().chain(held.map(|held| (JOINTS, held.middle, held.kg)))
    }

    /// How hard each rope is to pull for the posture to hang still.
    pub fn pulls(&self, posture: &Posture, held: Option<&Held>) -> Vec<f64> {
        let parts = self.parts(posture);
        let (down, turns) = self.weight(&parts, held);
        let within = (self.limits.least_n, self.limits.most_n);
        ropes::pulls(&self.ropes, vec3(posture.body), parts[0].turn, Vec3::Z * down, -turns, within, &[])
    }
}

pub fn vec3([x, y, z]: [f64; 3]) -> Vec3 {
    Vec3::new(x, y, z)
}

// ---- The file ----

#[derive(Deserialize)]
struct File {
    arm: Limits,
    body: Vec<Body>,
    joint: Vec<Hinge>,
    servo: Vec<Motor>,
    cable: Vec<Cable>,
}

#[derive(Deserialize)]
struct Body {
    name: String,
    pos: [f64; 3],
    quat: Option<[f64; 4]>,
    mass: Option<f64>,
    half: Option<[f64; 3]>,
    radius: Option<f64>,
    half_height: Option<f64>,
    part_of: Option<String>,
}

#[derive(Deserialize)]
struct Hinge {
    name: String,
    child: String,
    anchor: [f64; 3],
    axis: [f64; 3],
    limits_deg: Option<[f64; 2]>,
    damping: f64,
}

#[derive(Deserialize)]
struct Motor {
    joint: String,
    kp: f64,
    degrees_s: Option<f64>,
}

#[derive(Deserialize)]
struct Cable {
    a: String,
    local_b: [f64; 3],
    elastic: Elastic,
}

#[derive(Deserialize)]
struct Elastic {
    stiffness: f64,
}

/// SIM: what the first arm was stilled with.
fn stills() -> (f64, f64) {
    (450.0, 25.0)
}
