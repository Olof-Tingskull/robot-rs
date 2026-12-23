//! What the motors really are: the version of the hardware (`robot/config/builds.toml`), and what is wrong with them on purpose
//! (`runner/faults.toml`). Both are said after the robot's name: `arm_hand+lean+late`. Without them a motor gives what it is
//! asked, up to its most, and at once.

use std::collections::{BTreeMap, VecDeque};

use math::Vec3;
use robot::arm::JOINTS;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use sim_rs::{JointId, World};

use crate::setup;

/// The files, read when asked.
const BUILDS: &str = "robot/config/builds.toml";
const FAULTS: &str = "runner/faults.toml";
/// MAKER: a motor that holds still gets hotter than one that turns at the same load, as if it bore so much more; slower than this (rad/s) is still.
const STILL: (f64, f64) = (1.414, 0.035);
/// The speed under which friction holds instead of slowing (rad/s).
const CREEPS: f64 = 0.01;
/// How fast a motor runs through its play (rad/s).
const THROUGH_PLAY: f64 = 3.0;

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Motor {
    rated: f64,
    most: f64,
    gives: Vec<(f64, f64)>,
    kg: f64,
    usd: f64,
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Belt {
    keeps: f64,
    kg: f64,
    usd: f64,
    play_deg: f64,
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Build {
    words: String,
    motors: BTreeMap<String, String>,
    #[serde(default)]
    belts: BTreeMap<String, f64>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Builds {
    motor: BTreeMap<String, Motor>,
    belt: Belt,
    on: BTreeMap<String, String>,
    build: BTreeMap<String, Build>,
}

/// What is wrong, all of it together.
#[derive(Clone, Default, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields)]
struct Faults {
    late_ms: f64,
    weak: f64,
    winch: f64,
    strings: f64,
    friction: f64,
    play_deg: f64,
    ripple: f64,
    waves: f64,
    zero_deg: f64,
    fingers_deg: f64,
    rope_mm: f64,
    box_mm: f64,
    eye_mm: f64,
    dead: Option<String>,
    stuck: Option<String>,
    after_s: f64,
}

/// One joint's motor as it is.
#[derive(Clone, Default)]
struct Drive {
    name: String,
    /// What it gives for ever at the joint, and at most at each speed of the joint (rad/s, N·m).
    rated: f64,
    gives: Vec<(f64, f64)>,
    play: f64,
    zero: f64,
    phase: f64,
}

/// All that is true of the motors in a robot, from the words after its name.
#[derive(Clone, Default)]
pub struct Motors {
    /// Which version of the hardware it is, and what its motors cost.
    words: String,
    usd: f64,
    drives: Vec<Drive>,
    faults: Faults,
    ropes: Vec<f64>,
    box_at: Vec3,
    eye_at: Vec3,
    fingers: BTreeMap<String, f64>,
    dead: Option<usize>,
    stuck: Option<usize>,
}

/// What changes with them while the world lives.
#[derive(Clone, Default)]
pub struct Wear {
    t: f64,
    waiting: VecDeque<(Vec<f64>, [(f64, f64); JOINTS])>,
    gaps: [f64; JOINTS],
    /// How far each joint's angle is from what the motors say, and the box from where it is seen.
    pub misread: [f64; JOINTS],
    pub misplaced: Vec3,
    /// How far from where it is the hand is seen.
    pub misseen: Vec3,
    squares: [f64; JOINTS],
    most: [f64; JOINTS],
}

/// The words after a robot's name: the hardware's version, and the faults with their lot.
fn words(name: &str) -> impl Iterator<Item = (&str, u64)> {
    name.split('+').skip(1).map(|word| word.rsplit_once('-').and_then(|(word, lot)| Some((word, lot.parse().ok()?))).unwrap_or((word, 1)))
}

fn builds() -> Result<Builds, String> {
    toml::from_str(&setup::text(&setup::part_file(BUILDS))?).map_err(|e| format!("{BUILDS}: {e}"))
}

/// The run's settings, from the words after the robot's name: which motors it has, and what is wrong with them. They go into the
/// systems and change no system's version. Nothing said, nothing set.
pub fn settings(name: &str) -> Result<Value, String> {
    let builds = builds()?;
    let mut set = serde_json::Map::new();
    for (word, lot) in words(name) {
        let kind = if builds.build.contains_key(word) { "motors" } else { "faults" };
        let word = if lot == 1 { word.to_string() } else { format!("{word}, lot {lot}") };
        let before = set.get(kind).and_then(Value::as_str).filter(|_| kind == "faults").map(|before| format!("{before} + "));
        set.insert(kind.into(), (before.unwrap_or_default() + &word).into());
    }
    Ok(Value::Object(set))
}

/// The robot's file with the motors that are said: how strong each is, and what the part it hangs on then weighs.
pub fn put_in(robot: String, name: &str) -> Result<String, String> {
    let builds = builds()?;
    let Some(build) = words(name).find_map(|(word, _)| builds.build.get(word)) else { return Ok(robot) };
    let mut robot: toml::Table = robot.parse().map_err(|e| format!("{name}: {e}"))?;
    let motor = |name: &str| builds.motor.get(name).ok_or(format!("there is no motor '{name}'"));
    for (joint, part) in &builds.on {
        let (is, was) = (build.motors.get(joint).ok_or(format!("which motor is at '{joint}'?"))?, &builds.build["drawn"].motors[joint]);
        let gear = build.belts.get(joint);
        let more = motor(is)?.kg - motor(was)?.kg + gear.map_or(0.0, |_| builds.belt.kg);
        let most = motor(is)?.most * gear.map_or(1.0, |gear| gear * builds.belt.keeps);
        let mut change = |kind: &str, name: &str, key: &str, to: &dyn Fn(f64) -> f64| {
            let all = robot.get_mut(kind).and_then(toml::Value::as_array_mut).into_iter().flatten().filter_map(toml::Value::as_table_mut);
            let one = all.into_iter().find(|one| one["name"].as_str() == Some(name));
            let value = one.and_then(|one| one.get_mut(key)).ok_or(format!("the robot has no {kind} '{name}' with '{key}'"))?;
            *value = to(value.as_float().unwrap_or_default()).into();
            Ok::<_, String>(())
        };
        change("servo", joint, "max_torque", &|_| most)?;
        change("body", part, "mass", &|kg| kg + more)?;
    }
    toml::to_string(&robot).map_err(|e| e.to_string())
}

impl Motors {
    /// `joints` and `ropes`: their names, in the robot's order.
    pub fn load(name: &str, joints: &[String], ropes: &[String]) -> Result<Option<Self>, String> {
        if words(name).next().is_none() {
            return Ok(None);
        }
        let (builds, wrong): (Builds, BTreeMap<String, Faults>) = (builds()?, toml::from_str(&setup::text(&setup::part_file(FAULTS))?).map_err(|e| format!("{FAULTS}: {e}"))?);
        let (mut build, mut all, mut lot) = (&builds.build["drawn"], Faults::default(), 0);
        for (word, chance) in words(name) {
            if let Some(this) = builds.build.get(word) {
                build = this;
            } else {
                all.add(wrong.get(word).ok_or(format!("there is no hardware and no fault called '{word}'"))?);
                lot = chance;
            }
        }
        let mut luck = Luck(lot.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        let drives = joints.iter().take(JOINTS).map(|joint| {
            let name = build.motors.get(joint).ok_or(format!("which motor is at '{joint}'?"))?;
            let motor = builds.motor.get(name).ok_or(format!("there is no motor '{name}'"))?;
            let gear = build.belts.get(joint);
            let (faster, stronger) = gear.map_or((1.0, 1.0), |gear| (*gear, gear * builds.belt.keeps));
            let gives = motor.gives.iter().map(|(rpm, nm)| (rpm * std::f64::consts::TAU / 60.0 / faster, nm * stronger));
            Ok(Drive {
                name: gear.map_or(name.clone(), |gear| format!("{name} {gear}:1")),
                rated: motor.rated * stronger,
                gives: gives.collect(),
                // Seen after the belt, the motor's own play is smaller.
                play: (all.play_deg / faster + if gear.is_some() && all.play_deg > 0.0 { builds.belt.play_deg } else { 0.0 }).to_radians(),
                zero: luck.about(all.zero_deg / faster).to_radians(),
                phase: luck.about(std::f64::consts::PI),
            })
        });
        let drives = drives.collect::<Result<Vec<_>, String>>()?;
        let place = |name: &Option<String>, among: &[String]| {
            name.as_ref().map(|name| among.iter().position(|other| other == name).ok_or(format!("the robot has no '{name}'"))).transpose()
        };
        let motors_usd: f64 = build.motors.values().filter_map(|name| builds.motor.get(name)).map(|motor| motor.usd).sum();
        Ok(Some(Self {
            words: build.words.clone(),
            usd: motors_usd + builds.belt.usd * build.belts.len() as f64,
            drives,
            ropes: ropes.iter().map(|_| luck.about(all.rope_mm) / 1000.0).collect(),
            box_at: Vec3::new(luck.about(all.box_mm), luck.about(all.box_mm), luck.about(all.box_mm)) * 0.001,
            eye_at: Vec3::new(luck.about(all.eye_mm), luck.about(all.eye_mm), luck.about(all.eye_mm)) * 0.001,
            fingers: joints.iter().skip(JOINTS).map(|joint| (joint.clone(), luck.about(all.fingers_deg).to_radians())).collect(),
            dead: place(&all.dead, joints)?,
            stuck: place(&all.stuck, ropes)?,
            faults: all,
        }))
    }

    /// The orders that have reached the motors by now. Afterwards time has gone on.
    pub fn reached(&self, wear: &mut Wear, ropes: &[f64], motors: [(f64, f64); JOINTS], dt: f64) -> (Vec<f64>, [(f64, f64); JOINTS]) {
        wear.t += dt;
        let late = (self.faults.late_ms / 1000.0 / dt).round() as usize;
        wear.waiting.push_back((ropes.to_vec(), motors));
        while wear.waiting.len() > late + 1 {
            wear.waiting.pop_front();
        }
        for (k, drive) in self.drives.iter().enumerate() {
            wear.misread[k] = wear.gaps[k] + drive.zero;
        }
        (wear.misplaced, wear.misseen) = (self.box_at, self.eye_at);
        let (mut ropes, motors) = wear.waiting[0].clone();
        ropes.iter_mut().zip(&self.ropes).for_each(|(rope, off)| *rope += off);
        (ropes, motors)
    }

    /// Share of its speed a winch has left.
    pub fn winds(&self, wear: &Wear, rope: usize) -> f64 {
        if self.stuck == Some(rope) && wear.t >= self.faults.after_s { 0.0 } else { 1.0 - self.faults.winch }
    }

    /// What reaches the joint of what its motor was asked for (N·m). `brakes`: the drive's own damping, a part of what the motor gives.
    pub fn give(&self, wear: &mut Wear, world: &mut World, id: JointId, k: usize, asked: f64, brakes: f64, dt: f64) {
        let (drive, faults) = (&self.drives[k], &self.faults);
        let joint = &mut world.joints[id];
        let speed = joint.velocity;
        joint.damping = brakes + faults.friction * drive.rated / (speed.abs() + CREEPS);
        if self.dead == Some(k) && wear.t >= faults.after_s {
            // Only its gears still rub.
            joint.damping = 0.05 * drive.rated / (speed.abs() + CREEPS);
            joint.motor_effort = 0.0;
            return;
        }
        let most = between(&drive.gives, speed.abs());
        let uneven = faults.ripple * drive.rated * (faults.waves * joint.position + drive.phase).sin();
        let gives = ((asked - brakes * speed) * (1.0 - faults.weak) + uneven).clamp(-most, most);
        wear.works(k, gives, speed, dt);

        // Through the play it pushes at nothing.
        let to = gives.signum() * drive.play / 2.0;
        let left = to - wear.gaps[k];
        wear.gaps[k] += left.clamp(-THROUGH_PLAY * dt, THROUGH_PLAY * dt);
        let meets = left.abs() <= THROUGH_PLAY * dt;
        joint.motor_effort = if meets { gives + brakes * speed } else { brakes * speed };
    }

    /// Share of a string's pull that is left, and how far off a finger's motor stands.
    pub fn pulls(&self) -> f64 {
        1.0 - self.faults.strings
    }

    pub fn misses(&self, motor: &str) -> f64 {
        self.fingers.get(motor).copied().unwrap_or_default()
    }

    /// How hard each motor had to work: as heating counts it, and at most, both as shares of what it bears.
    pub fn told(&self, wear: &Wear) -> Value {
        let each = self.drives.iter().enumerate().map(|(k, drive)| {
            let warms = (wear.squares[k] / wear.t.max(1e-9)).sqrt() / drive.rated;
            json!({ "motor": drive.name, "warms": (warms * 1000.0).round() / 1000.0, "most": (wear.most[k] / drive.gives[0].1 * 1000.0).round() / 1000.0 })
        });
        json!({ "words": self.words, "usd": self.usd, "faults": self.faults, "each": each.collect::<Vec<_>>() })
    }
}

impl Wear {
    fn works(&mut self, k: usize, nm: f64, speed: f64, dt: f64) {
        let hot = if speed.abs() < STILL.1 { STILL.0 * nm } else { nm };
        self.squares[k] += hot * hot * dt;
        self.most[k] = self.most[k].max(nm.abs());
    }
}

impl Faults {
    fn add(&mut self, other: &Self) {
        let of = |a: f64, b: f64| 1.0 - (1.0 - a) * (1.0 - b);
        *self = Self {
            late_ms: self.late_ms + other.late_ms,
            weak: of(self.weak, other.weak),
            winch: of(self.winch, other.winch),
            strings: of(self.strings, other.strings),
            friction: self.friction + other.friction,
            play_deg: self.play_deg + other.play_deg,
            ripple: self.ripple + other.ripple,
            waves: self.waves.max(other.waves),
            zero_deg: self.zero_deg + other.zero_deg,
            fingers_deg: self.fingers_deg + other.fingers_deg,
            rope_mm: self.rope_mm + other.rope_mm,
            box_mm: self.box_mm + other.box_mm,
            eye_mm: self.eye_mm + other.eye_mm,
            dead: other.dead.clone().or(self.dead.take()),
            stuck: other.stuck.clone().or(self.stuck.take()),
            after_s: self.after_s.max(other.after_s),
        };
    }
}

/// Between the points of a curve, and nothing past its end.
fn between(curve: &[(f64, f64)], at: f64) -> f64 {
    let next = curve.iter().position(|(x, _)| *x >= at);
    match next {
        Some(0) => curve[0].1,
        Some(n) => {
            let ((a, from), (b, to)) = (curve[n - 1], curve[n]);
            from + (to - from) * (at - a) / (b - a)
        }
        None => 0.0,
    }
}

struct Luck(u64);

impl Luck {
    /// Up to so much, to either side.
    fn about(&mut self, most: f64) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        most * (2.0 * (self.0 >> 11) as f64 / (1u64 << 53) as f64 - 1.0)
    }
}
