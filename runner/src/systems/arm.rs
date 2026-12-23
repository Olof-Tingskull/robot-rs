//! The arm that hangs in ropes, as a system: its winches, its motors, and the hand that holds what it touches. It does as it is
//! ordered, step after step, and what is ordered stays until it is ordered otherwise. (`robot/config/arm.toml` is what it is
//! made of.)

use math::{Quat, Vec3};
use robot::arm::solid::{self, Solid};
use robot::arm::{Arm as Body, Held, JOINTS, Posture};
use sim_rs::{BodyId, Joint, JointId, JointKind, Shape, World};

use super::motors::{Motors, Wear};
use super::{System, Version};
use crate::{Names, State};

pub struct Arm {
    pub body: Body,
    /// Its motors as they are, if they are not just as good as they are asked to be.
    pub motors: Option<Motors>,
    pub version: Version,
}

/// All that the arm is told, and what it holds.
#[derive(Clone)]
pub struct Orders {
    /// How long each rope is to be (m), unstretched.
    pub ropes: Vec<f64>,
    /// The angle each motor holds its joint at, and how hard it turns besides (N·m): to carry a weight without giving way first.
    pub motors: [(f64, f64); JOINTS],
    /// What the hand is to hold on to, as soon as it touches it.
    pub grab: Option<String>,
    pub holds: Option<Hold>,
    /// What was torn out of it, and how hard.
    pub lost: Option<String>,
    pub wear: Wear,
}

#[derive(Clone)]
pub struct Hold {
    /// What was taken hold of, and the whole that it is a part of: a handle, and its door.
    pub name: String,
    pub whole: BodyId,
    joint: JointId,
    /// For so many steps it has been pulled too hard.
    strained: usize,
}

/// This many steps of too hard a pull, and it slips.
const SLIPS_AFTER: usize = 50;

impl System for Arm {
    fn update(&mut self, state: &mut State, dt: f64) {
        let State { world, bodies, parts, arm, .. } = state;
        let (Some(orders), Some(part)) = (arm, parts.iter_mut().find(|part| part.is_robot)) else { return };
        let (ropes, motors) = match &self.motors {
            Some(real) => real.reached(&mut orders.wear, &orders.ropes, orders.motors, dt),
            None => (orders.ropes.clone(), orders.motors),
        };
        for (n, (rope, to)) in part.model.cable_ids.iter().zip(&ropes).enumerate() {
            let most = self.body.limits.winch_m_s * dt * self.motors.as_ref().map_or(1.0, |real| real.winds(&orders.wear, n));
            let rope = &mut world.cables[*rope];
            rope.rest_length += (to - rope.rest_length).clamp(-most, most);
        }
        for (motor, (angle, _)) in part.model.servos.iter_mut().zip(motors).zip(orders.wear.misread).map(|((motor, told), off)| (motor, (told.0 - off, told.1))) {
            motor.servo.target = motor.limits.map_or(angle, |(least, most)| angle.clamp(least, most));
        }
        part.model.apply_controls(world, dt);
        for (k, (motor, (_, besides))) in part.model.servos.iter().zip(motors).enumerate() {
            if let Some(real) = &self.motors {
                let asked = world.joints[motor.servo.joint].motor_effort + besides;
                real.give(&mut orders.wear, world, motor.servo.joint, k, asked, self.body.joints[k].brakes, dt);
                continue;
            }
            // What brakes the joint is the motor's drive: it is a part of what the motor gives, not something it works against.
            let joint = &mut world.joints[motor.servo.joint];
            let (brakes, most) = (joint.damping * joint.velocity, motor.servo.max_torque);
            joint.motor_effort = (joint.motor_effort + besides - brakes).clamp(-most, most) + brakes;
        }

        if let Some(name) = orders.grab.clone() {
            orders.holds = take_hold(world, bodies, &self.body, &name);
            orders.grab = orders.holds.is_none().then_some(name);
        }
        if let Some(hold) = &mut orders.holds {
            let (pull, turn) = world.joints[hold.joint].load(dt);
            let too_hard = pull > self.body.limits.holds_n || turn > self.body.limits.holds_nm;
            hold.strained = if too_hard { hold.strained + 1 } else { 0 };
            if hold.strained > SLIPS_AFTER {
                orders.lost = Some(format!("{}: pulled with {pull:.0} N, turned with {turn:.1} N·m", hold.name));
                orders.let_go(world);
            }
        }
    }

    fn version(&self) -> Version {
        self.version.clone()
    }

    fn told(&self, state: &State) -> Option<serde_json::Value> {
        Some(self.motors.as_ref()?.told(&state.arm.as_ref()?.wear))
    }
}

/// The hand sticks to a loose thing as it is. Round a handle it closes, and can turn about it.
fn take_hold(world: &mut World, bodies: &Names, arm: &Body, name: &str) -> Option<Hold> {
    let (hand, thing) = (*bodies.get("hand")?, *bodies.get(name)?);
    let at = world.bodies[hand].pos;
    let solid = solid_of(world, thing, name, name)?;
    if solid.distance(at) > arm.hand_radius + arm.limits.touch_m {
        return None;
    }
    let whole = world.bodies[thing].part_of.map_or(thing, |(whole, ..)| whole);
    let joint = match world.shape(thing) {
        Shape::Box { half } if whole != thing => {
            let long = [(half.x, Vec3::X), (half.y, Vec3::Y), (half.z, Vec3::Z)].into_iter().max_by(|a, b| a.0.total_cmp(&b.0))?.1;
            let bar = &world.bodies[thing];
            let along = bar.quat.rotate(long);
            let nearest = bar.pos + along * (at - bar.pos).dot(along);
            Joint { damping: 0.2, ..Joint::hinge(&world.bodies, hand, whole, nearest, along, None) }
        }
        _ => Joint::weld(&world.bodies, hand, whole, at),
    };
    Some(Hold { name: name.into(), whole, joint: world.add_joint(joint), strained: 0 })
}

impl Orders {
    /// As it hangs at the start: the ropes as long as they are, and tight.
    pub fn at_start(arm: &Body) -> Self {
        let posture = Posture { body: [arm.start.x, arm.start.y, arm.start.z], joints: [0.0; JOINTS] };
        let ropes = lengths(arm, &posture, &arm.pulls(&posture, None));
        Self { ropes, motors: [(0.0, 0.0); JOINTS], grab: None, holds: None, lost: None, wear: Wear::default() }
    }

    /// How what it holds pulls (N) and turns (N·m) at the hand: what a wrist feels.
    pub fn feels(&self, world: &World, dt: f64) -> Option<(Vec3, Vec3)> {
        let joint = &world.joints[self.holds.as_ref()?.joint];
        Some(joint.pulls(&world.bodies[joint.a], dt))
    }

    pub fn let_go(&mut self, world: &mut World) {
        self.grab = None;
        if let Some(hold) = self.holds.take() {
            world.joints[hold.joint].off = true;
        }
    }
}

/// How long each rope has to be for the box to hang there with that pull in it: a rope stretches.
pub fn lengths(arm: &Body, posture: &Posture, pulls: &[f64]) -> Vec<f64> {
    let (at, turn) = (robot::arm::vec3(posture.body), arm.lean(posture));
    arm.ropes.iter().zip(pulls).map(|(rope, pull)| (rope.hook - at - turn.rotate(rope.on_body)).len() - pull / arm.rope_n_m).collect()
}

/// How the arm holds itself, as its motors tell it, and where the box is seen.
pub fn posture(state: &State) -> Option<(Posture, Quat)> {
    let part = state.parts.iter().find(|part| part.is_robot)?;
    let body = &state.world.bodies[*state.bodies.get("body")?];
    let (off, misread) = state.arm.as_ref().map_or((Vec3::ZERO, [0.0; JOINTS]), |arm| (arm.wear.misplaced, arm.wear.misread));
    let joints = std::array::from_fn(|k| state.world.joints[part.model.servos[k].servo.joint].position + misread[k]);
    let at = body.pos + off;
    Some((Posture { body: [at.x, at.y, at.z], joints }, body.quat))
}

/// Where the hand is seen to be, and how turned: by an eye, not by the motors.
pub fn seen(state: &State) -> Option<(Vec3, Quat)> {
    let hand = &state.world.bodies[*state.bodies.get("hand")?];
    Some((hand.pos + state.arm.as_ref()?.wear.misseen, hand.quat))
}

/// What the hand holds, as the arm needs to know it; nothing if it is a door.
pub fn held(arm: &Body, state: &State) -> Option<Held> {
    let id = holding(state)?;
    let name = state.bodies.iter().find(|(_, other)| **other == id)?.0;
    let hand = &state.world.bodies[*state.bodies.get("hand")?];
    let thing = &state.world.bodies[id];
    let solid = solid_of(&state.world, id, name, name)?;
    let from_hand = |at: Vec3| arm.hand + hand.quat.conj().rotate(at - hand.pos);
    const APART_M: f64 = 0.045;
    Some(Held { name: name.clone(), kg: thing.mass(), middle: from_hand(thing.pos), points: solid.points(APART_M).into_iter().map(from_hand).collect() })
}

/// What goes with the hand: what the ball holds on to, or what both the thumb and a finger press and nothing else carries.
fn holding(state: &State) -> Option<BodyId> {
    if let Some(hold) = state.arm.as_ref().and_then(|arm| arm.holds.as_ref()) {
        return is_loose(state, hold).then_some(hold.whole);
    }
    if !state.bodies.contains_key("palm") {
        return None;
    }
    let world = &state.world;
    let mine = |id: BodyId| state.parts.iter().any(|part| part.is_robot && part.model.body_ids.contains(&id));
    let pressed_by = |finger: &str| -> Vec<BodyId> {
        let parts = state.bodies.iter().filter(|(name, _)| name.starts_with(finger));
        let others = parts.flat_map(|(_, id)| world.contacts_on(*id, 0.001)).map(|touch| touch.other);
        others.filter(|id| !mine(*id) && !world.bodies[*id].is_static && !world.joints.iter().any(|joint| joint.b == *id)).collect()
    };
    let thumb = pressed_by("thumb_");
    ["index_", "middle_", "ring_", "little_"].iter().flat_map(|finger| pressed_by(finger)).find(|id| {
        thumb.contains(id) && world.contacts_on(*id, 0.001).all(|touch| mine(touch.other))
    })
}

/// The fingers as they are bent just now, as balls that go with the hand.
pub fn fingers(arm: &Body, state: &State) -> Vec<(usize, Vec3, f64)> {
    let world = &state.world;
    let hand = &world.bodies[state.bodies["hand"]];
    let robot = state.parts.iter().filter(|part| part.is_robot).flat_map(|part| &part.model.body_map);
    let solids = robot.filter(|(name, id)| *name != "body" && !world.bodies[**id].is_static).filter_map(|(name, id)| solid_of(world, *id, name, name));
    solids.flat_map(|solid| {
        let (radius, half) = match solid.shape {
            solid::Shape::Box(half) => (half.x.max(half.y), (half.z - half.x.max(half.y)).max(0.0)),
            solid::Shape::Round { radius, half, .. } => (radius, half),
            solid::Shape::Floor => (0.0, 0.0),
        };
        let count = (2.0 * half / radius.max(1e-3)).ceil().max(1.0) as usize;
        let along = move |k: usize| half * (2.0 * k as f64 / count as f64 - 1.0);
        (0..=count).map(move |k| solid.at + solid.turn.rotate(Vec3::Z * along(k))).map(move |at| (at, radius)).collect::<Vec<_>>()
    }).map(|(at, radius)| (JOINTS, arm.hand + hand.quat.conj().rotate(at - hand.pos), radius)).collect()
}

/// Whether what is held goes with the hand, and is no door on its hinges.
fn is_loose(state: &State, hold: &Hold) -> bool {
    !state.world.joints.iter().any(|joint| joint.b == hold.whole && joint.kind != JointKind::Weld && !joint.off && joint.a != state.bodies["hand"])
}

/// Everything solid in the room but the robot and what it carries, where it is now. A door that is held is still in the way.
pub fn room(state: &State) -> Vec<Solid> {
    let world = &state.world;
    let held = holding(state);
    let mine = |id: &BodyId| state.parts.iter().any(|part| part.is_robot && part.model.body_ids.contains(id));
    let names = state.bodies.iter().filter(|(_, id)| !mine(id) && Some(**id) != held && world.bodies[**id].mask != 0);
    let whole = |id: BodyId| world.bodies[id].part_of.map_or(id, |(whole, ..)| whole);
    names.filter_map(|(name, id)| {
        let whole = state.bodies.iter().find(|(_, other)| **other == whole(*id)).map_or(name, |(name, _)| name);
        solid_of(world, *id, name, whole)
    }).collect()
}

fn solid_of(world: &World, id: BodyId, name: &str, whole: &str) -> Option<Solid> {
    let shape = match world.shape(id) {
        Shape::Box { half } => solid::Shape::Box(half),
        Shape::Sphere { radius } => solid::Shape::Round { radius, half: 0.0, ends: radius },
        Shape::Capsule { radius, half_height } => solid::Shape::Round { radius, half: half_height, ends: radius },
        Shape::Cylinder { radius, half_height } => solid::Shape::Round { radius, half: half_height, ends: 0.0 },
        Shape::Ellipsoid { radii } => solid::Shape::Box(radii),
        Shape::Plane { .. } => solid::Shape::Floor,
        Shape::Point => return None,
    };
    let body = &world.bodies[id];
    let at = if let Shape::Plane { normal, offset } = body.shape { normal * offset } else { body.pos };
    Some(Solid { name: name.into(), whole: whole.into(), at, turn: body.quat, shape })
}
