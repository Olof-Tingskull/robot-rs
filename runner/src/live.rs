//! A world that stays, to be steered piece by piece: ask about anything by its name, order the hand, switch its instincts on
//! and off, let time go on, look back, go back.
//!
//! Every order is written down (`calls`), and so is every function that gave them: what steered the world can be read
//! afterwards, and done again. Nothing here can push a thing or move it: only the hand can.

use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};
use serde_json::{Map, Value, json};
use sim_rs::{JointKind, Quat, Shape, Vec3, World};

use robot::arm::way::Way;

use crate::record;
use crate::systems::Version;
use crate::systems::instincts::{Instinct, What};
use crate::{Runner, Scene, State, Systems};

mod arm;
pub use arm::Wanted;

pub struct Live {
    scene: Scene,
    systems: Systems,
    pub runner: Runner,
    /// What is said to be done just now.
    doing: String,
    /// Everything as it was, 60 times a second.
    past: Vec<Moment>,
    step: usize,
    /// Every order so far, and the functions that gave them: when, and how deep inside other functions.
    calls: Vec<Value>,
    deep: usize,
}

struct Moment {
    step: usize,
    state: State,
    doing: String,
    picture: Value,
}

/// All that can be ordered. Lengths in metres, angles in radians, forces in newtons.
#[derive(Clone, Serialize, Deserialize)]
#[serde(tag = "do", rename_all = "lowercase", deny_unknown_fields)]
pub enum Order {
    /// What is being done just now: Close, Lift, Carry ... The benchmarks and the page go by it.
    Doing { what: String },
    /// A string pulls this hard, as far as it goes.
    Pull { string: String, newtons: f64 },
    /// A string is wound in to a share of its way (0 open, 1 closed), pulling at most this hard.
    Wind { string: String, share: f64, newtons: f64 },
    /// A motor turns its joint to an angle, and holds it there.
    Turn { motor: String, radians: f64 },
    /// A body that is carried from outside (the palm) goes to a place and a turn (w, x, y, z), at these speeds, and stays there.
    Go { body: String, to: Option<[f64; 3]>, turn: Option<[f64; 4]>, m_s: f64, rad_s: f64 },
    /// All instincts off.
    Relax,
    /// The arm goes its way, posture after posture (`Live::way` finds one), and stays at its end.
    Follow { way: Way },
    /// The hand at the end of the arm holds on to what it touches, if it is that thing.
    Grab { thing: String },
    /// And lets go.
    Drop,
    /// The arm's instinct to still its box, on or off.
    Still { on: bool },
    /// An instinct on.
    #[serde(untagged)]
    Instinct(Instinct),
}

const NO_ARM: &str = "this robot has no arm";

impl Live {
    pub fn open(scene: &str) -> Result<Self, String> {
        Self::of(Scene::load(scene)?)
    }

    /// The same for a scene that is not in a file, or not yet.
    pub fn of(scene: Scene) -> Result<Self, String> {
        let systems = Systems::load(&scene.steered_by())?;
        let runner = Runner::new(&scene, &systems)?;
        let mut live = Self { scene, systems, runner, doing: String::new(), past: Vec::new(), step: 0, calls: Vec::new(), deep: 0 };
        live.remember();
        Ok(live)
    }

    /// A saved run done again, from the orders written down in it and nothing else.
    pub fn again(run: &Path) -> Result<Self, String> {
        let read = |name: &str| fs::read_to_string(run.join(name)).map_err(|e| format!("{}: {e}", run.join(name).display()));
        let parse = |text: &str| serde_json::from_str::<Value>(text).map_err(|e| e.to_string());
        let about = parse(&read("about.json")?)?;
        let scene = run.ancestors().find(|folder| folder.ends_with("data")).and_then(|data| run.parent()?.strip_prefix(data).ok());
        let scene = scene.ok_or("the run does not lie in the data folder")?.to_string_lossy();

        let calls = read("calls.jsonl")?.lines().map(parse).collect::<Result<Vec<_>, _>>()?;
        let mut live = Self::open(&format!("{scene}@{}", about["systems"].as_str().unwrap_or_default()))?;
        live.follow(&calls, about["seconds"].as_f64().unwrap_or_default())?;
        Ok(live)
    }

    /// All it takes to come back to how everything is now: see `from`.
    pub fn so_far(&self) -> Value {
        json!({ "calls": self.calls, "seconds": self.time() })
    }

    /// A world as it was when `so_far` was asked, done again from its orders.
    pub fn from(scene: &str, so_far: &Value) -> Result<Self, String> {
        let calls = so_far["calls"].as_array().ok_or("the orders are missing")?;
        let mut live = Self::open(scene)?;
        live.follow(calls, so_far["seconds"].as_f64().unwrap_or_default())?;
        live.calls = calls.clone(); // with the functions that gave them
        Ok(live)
    }

    fn follow(&mut self, calls: &[Value], seconds: f64) -> Result<(), String> {
        for call in calls {
            if let Ok(order) = Order::deserialize(&call["order"]) {
                self.run(call["t"].as_f64().unwrap_or_default() - self.time());
                self.order(order)?;
            }
        }
        self.run(seconds - self.time());
        Ok(())
    }

    pub fn time(&self) -> f64 {
        self.step as f64 * self.runner.dt
    }

    // ---- Time ----

    pub fn run(&mut self, seconds: f64) {
        let every = (1.0 / self.systems.remember / self.runner.dt).round().max(1.0) as usize;
        for _ in 0..(seconds / self.runner.dt).round() as usize {
            self.runner.step();
            self.step += 1;
            if self.step % every == 0 {
                self.remember();
            }
        }
    }

    /// Back to how everything was at a time. What came after is forgotten.
    pub fn back(&mut self, t: f64) {
        let at = self.at(t);
        self.past.truncate(at + 1);
        let moment = &self.past[at];
        (self.step, self.runner.state, self.doing) = (moment.step, moment.state.clone(), moment.doing.clone());
        let now = self.time();
        self.calls.retain(|call| call["t"].as_f64() < Some(now));
    }

    /// Lets time go on until something is true, at most so long. Says whether it came true.
    pub fn until(&mut self, at_most: f64, is_true: impl Fn(&Self) -> bool) -> bool {
        const LOOKS_EVERY_S: f64 = 0.01;
        for _ in 0..(at_most / LOOKS_EVERY_S).round() as usize {
            if is_true(self) {
                return true;
            }
            self.run(LOOKS_EVERY_S);
        }
        is_true(self)
    }

    /// Lets time go on until the robot's hand stands still where it was sent.
    pub fn arrive(&mut self) -> Result<(), String> {
        if self.runner.state.arm.is_some() {
            return self.arrive_arm();
        }
        let id = *self.runner.state.bodies.get(self.hand()).ok_or("there is no hand here")?;
        self.run(2.0 * self.runner.dt);
        self.until(5.0, |live| {
            let is = live.runner.state.world.body_state(id);
            is.vel.len() < 1e-6 && is.omega.len() < 1e-6
        });
        Ok(())
    }

    fn remember(&mut self) {
        let mut picture = record::picture(&self.runner, self.step);
        picture["notes"] = json!([{ "doing": self.doing }]);
        self.past.push(Moment { step: self.step, state: self.runner.state.clone(), doing: self.doing.clone(), picture });
    }

    /// The last remembered moment that is not after `t`.
    fn at(&self, t: f64) -> usize {
        self.past.partition_point(|m| m.step as f64 * self.runner.dt <= t + 1e-9).max(1) - 1
    }

    // ---- Taking hold ----

    pub fn order(&mut self, order: Order) -> Result<(), String> {
        let written = json!({ "t": self.time(), "deep": self.deep, "order": order });
        if let (Order::Go { to, turn, m_s, rad_s, .. }, true) = (&order, self.runner.state.arm.is_some()) {
            self.carry_palm(to.map(robot::arm::vec3), turn.map(|[w, x, y, z]| Quat { w, x, y, z }.normalized()), *m_s, *rad_s)?;
            self.calls.push(written);
            return Ok(());
        }
        let State { world, bodies, parts, orders, instincts, arm, going } = &mut self.runner.state;
        match order {
            Order::Doing { what } => self.doing = what,
            Order::Pull { string, newtons } => orders.pull(parts, &string, newtons)?,
            Order::Wind { string, share, newtons } => orders.wind(parts, &string, share, newtons)?,
            Order::Turn { motor, radians } => orders.turn(parts, &motor, radians)?,
            Order::Go { body, to, turn, m_s, rad_s } => {
                let id = *bodies.get(&body).ok_or(format!("there is no body '{body}'"))?;
                if !world.bodies[id].is_static {
                    return Err(format!("'{body}' moves by itself: only the hand can move it"));
                }
                let is = world.body_state(id);
                let to = to.map_or(is.pos, |[x, y, z]| Vec3::new(x, y, z));
                let turn = turn.map_or(is.quat, |[w, x, y, z]| Quat { w, x, y, z }).normalized();
                orders.go(id, to, turn, m_s, rad_s);
            }
            Order::Relax => instincts.off(),
            Order::Follow { way } => {
                if way.postures.is_empty() || way.every_s <= 0.0 {
                    return Err("an empty way".into());
                }
                going.as_mut().ok_or(NO_ARM)?.follow(way);
            }
            Order::Grab { thing } => {
                let arm = arm.as_mut().ok_or(NO_ARM)?;
                if let Some(holds) = &arm.holds {
                    return Err(format!("the hand already holds '{}'", holds.name));
                }
                bodies.get(&thing).ok_or(format!("there is no body '{thing}'"))?;
                (arm.grab, arm.lost) = (Some(thing), None);
            }
            Order::Drop => arm.as_mut().ok_or(NO_ARM)?.let_go(world),
            Order::Still { on } => going.as_mut().ok_or(NO_ARM)?.stills = on,
            Order::Instinct(instinct) => {
                let Instinct::Hold { thing, tighten, .. } = &instinct;
                bodies.get(thing).ok_or(format!("there is no body '{thing}'"))?;
                for one in tighten {
                    let is_motor = matches!(one.what, What::Turn);
                    let known = parts.iter().any(|part| match is_motor {
                        true => part.model.servos.iter().any(|s| s.name == one.name),
                        false => part.model.tendons.iter().any(|s| s.name == one.name),
                    });
                    if !known {
                        return Err(format!("there is no {} '{}'", if is_motor { "motor" } else { "string" }, one.name));
                    }
                }
                instincts.on(instinct);
            }
        }
        self.calls.push(written);
        Ok(())
    }

    /// Writes down that a function begins, and the numbers it is given. What is ordered until `returned` is its doing.
    pub fn called(&mut self, name: &str, with: Value) {
        self.calls.push(json!({ "t": self.time(), "deep": self.deep, "call": name, "with": with }));
        self.deep += 1;
    }

    pub fn returned(&mut self) {
        self.deep = self.deep.saturating_sub(1);
    }

    pub fn returned_from_all(&mut self) {
        self.deep = 0;
    }

    // ---- Asking ----

    /// The scene it was opened from, with what there is to do in it.
    pub fn scene(&self) -> &Scene {
        &self.scene
    }

    /// The remembered moments between two times, at least `every` apart. The first and the last are among them.
    pub fn times(&self, from: f64, to: f64, every: f64) -> Vec<f64> {
        let (first, last) = (self.at(from), self.at(to));
        let mut times: Vec<f64> = Vec::new();
        for moment in &self.past[first..=last.max(first)] {
            let t = moment.step as f64 * self.runner.dt;
            if times.last().is_none_or(|before| t >= before + every - 1e-6) {
                times.push(t);
            }
        }
        let end = self.past[last.max(first)].step as f64 * self.runner.dt;
        if times.last().is_some_and(|before| *before < end) {
            times.push(end);
        }
        times
    }

    /// What was being done.
    pub fn doing(&self, t: Option<f64>) -> &str {
        t.map_or(&self.doing, |t| &self.past[self.at(t)].doing)
    }

    /// Where a body has been between two times.
    pub fn trail(&self, name: &str, from: f64, to: f64) -> Result<Vec<Vec3>, String> {
        let id = *self.runner.state.bodies.get(name).ok_or(format!("there is no body '{name}'"))?;
        let (first, last) = (self.at(from), self.at(to));
        Ok(self.past[first..=last.max(first)].iter().map(|moment| moment.state.world.body_state(id).pos).collect())
    }

    /// How hard bodies whose names begin so press on a body (N), now or before: "thumb" is the whole thumb.
    pub fn press(&self, by: &str, on: &str, t: Option<f64>) -> f64 {
        let state = t.map_or(&self.runner.state, |t| &self.past[self.at(t)].state);
        crate::press(&state.world, &state.bodies, by, on, self.runner.dt)
    }

    /// Everything that has a name, part by part.
    pub fn list(&self) -> Value {
        let parts = self.runner.state.parts.iter().map(|part| {
            let m = &part.model;
            json!({
                "part": part.file.file_stem().map(|s| s.to_string_lossy()),
                "bodies": m.body_map.keys().collect::<Vec<_>>(),
                "joints": m.joint_names,
                "motors": m.servos.iter().map(|s| &s.name).collect::<Vec<_>>(),
                "strings": m.tendons.iter().map(|t| &t.name).collect::<Vec<_>>(),
            })
        });
        let arm = self.runner.state.arm.as_ref();
        json!({ "parts": parts.collect::<Vec<_>>(), "holds": arm.and_then(|arm| arm.holds.as_ref()).map(|h| &h.name), "lost": arm.and_then(|arm| arm.lost.as_ref()), "task": self.scene.task, "errand": self.scene.errand })
    }

    /// All there is to know about a name, now or at a time before: as a body, a joint, a motor and a string.
    pub fn look(&self, name: &str, t: Option<f64>) -> Result<Value, String> {
        let State { world, bodies, parts, orders, .. } = t.map_or(&self.runner.state, |t| &self.past[self.at(t)].state);
        let mut out = Map::new();
        if let Some(&id) = bodies.get(name) {
            out.insert("body".into(), self.look_at_body(world, id));
        }
        for model in parts.iter().map(|part| &part.model) {
            if let Some(id) = model.joint(name) {
                let (joint, limits) = (world.joint_state(id), world.joints[id].limits);
                let (_, _, axis) = world.joints[id].measure(&world.bodies);
                let frame = &world.bodies[world.joints[id].a];
                let through = frame.pos + frame.quat.rotate(world.joints[id].local_anchor_a);
                out.insert("joint".into(), json!({
                    "at": joint.position, "speed": joint.velocity, "effort": joint.effort,
                    "stops": limits.map(|(low, high)| [low, high]),
                    "slides": world.joints[id].kind == JointKind::Slide, "through": exact(through), "axis": exact(axis),
                }));
            }
            if let Some(motor) = model.servos.iter().find(|s| s.name == name) {
                out.insert("motor".into(), json!({ "told": orders.motor(&motor.name) }));
            }
            if let Some(string) = model.tendons.iter().find(|s| s.name == name) {
                let (is, whole) = (&string.tendon, string.full_travel);
                out.insert("string".into(), json!({
                    "pulls": is.tension, "strongest": string.strongest, "wound": is.length / whole,
                    "told": orders.string(&string.name).0, "may_pull": orders.string(&string.name).1,
                }));
            }
        }
        if out.is_empty() { Err(format!("nothing is called '{name}'")) } else { Ok(Value::Object(out)) }
    }

    fn look_at_body(&self, world: &World, id: usize) -> Value {
        let (is, name_of) = (world.body_state(id), |id| self.runner.state.bodies.iter().find(|(_, b)| **b == id).map(|(n, _)| n));
        let corners = corners(world, id).map(|all| all.map(exact));
        let touches: Vec<Value> = world
            .contacts_on(id, self.runner.dt)
            .filter(|c| c.normal_n > 0.0)
            .map(|c| json!({ "by": name_of(c.other), "at": exact(c.point), "force": exact(c.force()), "press": c.normal_n }))
            .collect();
        let body = &world.bodies[id];
        let whole = body.part_of.and_then(|(whole, ..)| name_of(whole));
        json!({
            "part_of": whole,
            "at": exact(is.pos),
            "turn": [is.quat.w, is.quat.x, is.quat.y, is.quat.z],
            "speed": exact(is.vel),
            "spin": exact(is.omega),
            "shape": format!("{:?}", world.shape(id)),
            "corners": corners,
            "kg": if body.inv_mass > 0.0 { Some(1.0 / body.inv_mass) } else { None },
            "friction": body.material.friction,
            "touches": touches,
        })
    }

    /// What a picture is drawn from: every body, and where everything is at a time.
    pub fn picture(&self, t: Option<f64>) -> Result<(Value, Value), String> {
        let picture = match t {
            None => record::picture(&self.runner, self.step),
            Some(t) => self.past[self.at(t)].picture.clone(),
        };
        Ok((json!(record::describe_bodies(&self.runner)?), picture))
    }

    pub fn pictures(&self) -> impl ExactSizeIterator<Item = &Value> {
        self.past.iter().map(|moment| &moment.picture)
    }

    /// Saves everything so far as a run, like any other. `functions`: the version of what ran them, if they steered it.
    pub fn save(&self, functions: Option<Version>, data: &Path) -> Result<PathBuf, String> {
        let pictures: Vec<Value> = self.past.iter().map(|m| m.picture.clone()).collect();
        let folder = record::save(&self.runner, &self.scene, &self.systems, &pictures, functions, 0.0, data)?;
        let text: String = self.calls.iter().map(|call| format!("{call}\n")).collect();
        fs::write(folder.join("calls.jsonl"), text).map_err(|e| e.to_string())?;
        Ok(folder)
    }
}

fn exact(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn corners(world: &World, id: usize) -> Option<[Vec3; 8]> {
    let half = match world.shape(id) {
        Shape::Box { half } => half,
        Shape::Sphere { radius } => Vec3::new(radius, radius, radius),
        Shape::Ellipsoid { radii } => radii,
        Shape::Cylinder { radius, half_height } => Vec3::new(radius, radius, half_height),
        Shape::Capsule { radius, half_height } => Vec3::new(radius, radius, half_height + radius),
        Shape::Point | Shape::Plane { .. } => return None,
    };
    let is = world.body_state(id);
    let side = |i: usize, bit: usize, h: f64| if i & bit == 0 { -h } else { h };
    Some(std::array::from_fn(|i| {
        is.pos + is.quat.rotate(Vec3::new(side(i, 1, half.x), side(i, 2, half.y), side(i, 4, half.z)))
    }))
}
