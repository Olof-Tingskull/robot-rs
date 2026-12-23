//! The instincts of the arm that hangs in ropes: what it does by itself, all the time.
//!
//! - it **carries itself**: every rope pulls as hard as the arm's posture just then needs, and every motor holds up what hangs from it
//! - it **stills the box**: when the box swings the winches give and take, so that the swing dies (`robot/src/arm/calm.rs`, if the ropes are few)
//! - it **keeps the hand where it is meant to be**: when the box is off, the arm makes up for it
//! - it **believes its eye**: when the hand is seen elsewhere than the motors say, it goes by what is seen
//! - it **gives way** when it holds a door or a drawer: that knows its own way, and is not to be fought to the sides
//! - it **pushes harder** where a joint hangs behind: so it feels what the hand carries, without being told
//! - it **follows its way**: posture after posture, and waits if it falls behind
//!
//! They look at everything and order nothing but the arm.

use math::{Quat, Vec3};
use robot::arm::calm::{self, Gains};
use robot::arm::reach::{Aim, reach};
use robot::arm::way::Way;
use robot::arm::{Arm as Body, JOINTS, Posture, ropes, vec3};

use super::arm::{held, lengths, posture, seen};
use super::{System, Version};
use crate::{State, built_from};

pub struct Steady {
    body: Body,
    /// The same as if its box were always level.
    level: Body,
}

/// What it is on its way through, or where it stays.
#[derive(Clone)]
pub struct Going {
    pub way: Way,
    /// How far on it is (s).
    pub t: f64,
    /// How much the arm makes up for just now (rad), each joint.
    makes_up: [f64; JOINTS],
    /// How far the hand is seen from where the motors say it is (m), and how much more turned (rad, about each way of the room).
    pub off: (Vec3, Vec3),
    /// How far it has given way to a door it holds: aside (m), and turned (rad).
    yields: (Vec3, Vec3),
    /// Which way the hand is on its way, or was last.
    along: Vec3,
    /// How much harder each motor pushes, because its joint has hung behind (N·m).
    pushes: [f64; JOINTS],
    /// Whether the winches still the box. Can be switched off, to see what it does.
    pub stills: bool,
    /// How it calms itself in few ropes, as it holds itself just now.
    calms: Option<Gains>,
    thinks: usize,
    longer: [f64; 3],
    steps: usize,
}

/// How often they act (s).
const EVERY_S: f64 = 0.002;
/// And so seldom they work out anew how to calm the box: only the arm's posture and what it holds change it.
const THINKS_EVERY: usize = 50;
/// So long it takes to reckon with what it has taken hold of (s).
const LOADS_S: f64 = 0.7;
/// No rope is let out or taken in more than this to calm it (m).
const CALMS_M: f64 = 0.15;
/// Which way it is to go is seen from so far on (s).
const AHEAD_S: f64 = 0.1;
/// So fast it comes to believe its eye (a second).
const BELIEVES: f64 = 4.0;
/// GUESS: so fast it gives way to a door that pulls it aside or turns it (m/s for each N, rad/s for each N·m), and comes back after (a second).
const YIELDS: (f64, f64) = (0.001, 0.02);
const FORGETS: f64 = 5.0;
/// The arm makes up for what is off with at most so much (rad).
const MOST: f64 = 0.15;
/// GUESS: a motor pushes at most so much harder, as if its joint hung so far behind (rad).
const PUSHES: f64 = 0.01;

impl Going {
    pub fn stay(posture: Posture) -> Self {
        Self { way: Way { every_s: 1.0, postures: vec![posture] }, t: 0.0, makes_up: [0.0; JOINTS], off: (Vec3::ZERO, Vec3::ZERO), yields: (Vec3::ZERO, Vec3::ZERO), along: Vec3::ZERO, pushes: [0.0; JOINTS], stills: true, calms: None, thinks: 0, longer: [0.0; 3], steps: 0 }
    }

    pub fn follow(&mut self, way: Way) {
        (self.way, self.t) = (way, 0.0);
    }

    pub fn is_there(&self) -> bool {
        self.t >= self.way.seconds()
    }

    /// Where it is meant to be now.
    pub fn meant(&self) -> Posture {
        self.way.at(self.t).0
    }
}

impl System for Steady {
    fn update(&mut self, state: &mut State, dt: f64) {
        let Some(mut going) = state.going.take() else { return };
        if going.steps % (EVERY_S / dt).round().max(1.0) as usize == 0 {
            self.act(state, &mut going, dt);
        }
        going.steps += 1;
        state.going = Some(going);
    }

    fn version(&self) -> Version {
        Version::of("arm instincts", built_from!["runner/src/systems/steady.rs", "robot/src/arm/ropes.rs", "robot/src/arm/calm.rs", "robot/src/arm/reach.rs", "robot/src/arm/mod.rs"])
    }
}

impl Steady {
    pub fn new(body: Body) -> Self {
        Self { level: Body { leans: false, ..body.clone() }, body }
    }

    fn act(&mut self, state: &mut State, going: &mut Going, dt: f64) {
        let held = held(&self.body, state);
        // What it has just taken still stands on something, and is lifted little by little. The same the other way.
        let (was, kg) = self.body.load.map_or((Vec3::ZERO, 0.0), |(was, kg)| (was, kg));
        let (was, to) = held.as_ref().map_or((was, 0.0), |held| (held.middle, held.kg));
        let kg = kg + (to - kg) * (EVERY_S / LOADS_S).min(1.0);
        self.body.load = (kg > 1e-9).then_some((was, kg));
        let arm = &self.body;
        let Some((is, turn)) = posture(state) else { return };
        let (meant, mut fast) = going.way.at(going.t);
        let (goal, goal_turn) = arm.hand_of(&arm.parts(&meant));

        // It follows its way, and waits if the hand falls behind.
        let (told, told_turn) = arm.hand_of(&arm.parts_of(vec3(is.body), turn, &is.joints));
        if let Some((at, turned)) = seen(state) {
            let (off, off_turn) = &mut going.off;
            let round = rounds(turned.mul(told_turn.conj()));
            *off += (at - told - *off) * (BELIEVES * EVERY_S);
            *off_turn += (round - *off_turn) * (BELIEVES * EVERY_S);
        }
        let (off, off_turn) = going.off;
        let hand = told + off;
        // What holds a door gives way to it, but not along the way it is to go.
        let holds_door = held.is_none() && state.arm.as_ref().is_some_and(|orders| orders.holds.is_some());
        let (yields, yields_turn) = &mut going.yields;
        if let (true, Some((pull, turns))) = (holds_door, state.arm.as_ref().and_then(|orders| orders.feels(&state.world, dt))) {
            let (next, _) = arm.hand_of(&arm.parts(&going.way.at(going.t + AHEAD_S).0));
            going.along = (next - goal).normalized_or(going.along);
            *yields += (pull - going.along * pull.dot(going.along)) * (YIELDS.0 * EVERY_S);
            *yields_turn += turns * (YIELDS.1 * EVERY_S);
        } else {
            *yields -= *yields * (FORGETS * EVERY_S);
            *yields_turn -= *yields_turn * (FORGETS * EVERY_S);
        }
        let (yields, yields_turn) = going.yields;
        if (hand - goal).len() < self.body.limits.behind_m {
            going.t = (going.t + EVERY_S).min(going.way.seconds());
        } else {
            fast = Posture { body: [0.0; 3], joints: [0.0; JOINTS] };
        }

        // The ropes carry it as it is, and still it.
        let parts = arm.parts_of(vec3(is.body), turn, &is.joints);
        let (down, turns) = arm.weight(&parts, held.as_ref());
        let body = &state.world.bodies[state.bodies["body"]];
        let (stills, stills_turn) = if going.stills && !arm.leans { arm.limits.stills } else { (0.0, 0.0) };
        let push = Vec3::Z * down - (body.vel - vec3(fast.body)) * stills;
        let twist = -turns - body.omega * stills_turn;
        let within = (arm.limits.least_n, arm.limits.most_n);
        let Some(orders) = &mut state.arm else { return };
        let pulls = if arm.leans {
            ropes::carry(&arm.ropes, vec3(meant.body), arm.lean(&meant), down)
        } else {
            ropes::pulls(&arm.ropes, vec3(meant.body), Quat::IDENTITY, push, twist, within, &[])
        };
        orders.ropes = lengths(arm, &meant, &pulls);
        if arm.leans && going.stills {
            if going.thinks == 0 {
                going.calms = calm::gains(arm, &meant);
            }
            going.thinks = (going.thinks + 1) % THINKS_EVERY;
            let off = turn.mul(arm.lean(&meant).conj());
            let off = Vec3::new(off.x, off.y, off.z) * (2.0 * off.w.signum());
            let at = vec3(is.body) - vec3(meant.body);
            let fast = going.calms.as_ref().map(|gains| calm::let_out(gains, at, off, body.vel - vec3(fast.body), body.omega, going.longer));
            for ((rope, longer), fast) in orders.ropes.iter_mut().zip(&mut going.longer).zip(fast.unwrap_or_default()) {
                *longer = (*longer + fast * EVERY_S).clamp(-CALMS_M, CALMS_M);
                *rope += *longer;
            }
        }

        // The arm makes up for where the box really is.
        let makes_up = self.make_up(&meant, vec3(is.body), turn, goal + yields - off, turned_by(yields_turn - off_turn).mul(goal_turn));
        for (now, to) in going.makes_up.iter_mut().zip(makes_up) {
            *now += (to.clamp(-MOST, MOST) - *now) * (arm.limits.makes_up * EVERY_S).min(1.0);
        }
        let carries = arm.carries(&parts, held.as_ref());
        let pushes = if holds_door { 0.0 } else { arm.limits.pushes };
        for (k, joint) in arm.joints.iter().enumerate() {
            let to = meant.joints[k] + going.makes_up[k];
            let push = &mut going.pushes[k];
            if holds_door {
                *push -= *push * (FORGETS * EVERY_S);
            }
            *push = (*push + (to - is.joints[k]) * joint.stiff * pushes * EVERY_S).clamp(-PUSHES * joint.stiff, PUSHES * joint.stiff);
            orders.motors[k] = (to, carries[k] + *push + joint.brakes * fast.joints[k]);
        }
    }

    /// What each joint has to turn besides for the hand to be where it is meant, with the box where it is and leaning as it does.
    fn make_up(&self, meant: &Posture, body: Vec3, turn: Quat, goal: Vec3, goal_turn: Quat) -> [f64; JOINTS] {
        // As if the box were level and the room were turned.
        let back = turn.conj();
        let at = body + back.rotate(goal - body);
        let hand = back.mul(goal_turn);
        let ways = [Vec3::X, Vec3::Z].map(|way| (list(way), list(hand.rotate(way))));
        let aim = Aim { at: Some(list(at)), keep: ways.to_vec(), ..Aim::default() };
        let from = Posture { body: list(body), joints: meant.joints };
        let to = reach(&self.level, &from, &aim, false, 0.0002).unwrap_or(from);
        std::array::from_fn(|k| to.joints[k] - meant.joints[k])
    }
}

/// A small turn as a vector: about which way, and how far (rad). And back.
fn rounds(turn: Quat) -> Vec3 {
    Vec3::new(turn.x, turn.y, turn.z) * (2.0 * turn.w.signum())
}

fn turned_by(round: Vec3) -> Quat {
    Quat::from_axis_angle(round.normalized_or(Vec3::Z), round.len())
}

fn list(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}
