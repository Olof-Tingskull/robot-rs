//! A living world with the arm in it: finding a way for its hand, and waiting until it is there.

use std::collections::BTreeMap;

use math::{Quat, Vec3};
use robot::arm::clash::{Clear, Room};
use robot::arm::reach::Aim;
use robot::arm::way::{self, Way};
use serde::Deserialize;
use sim_rs::JointKind;

use super::Live;
use crate::State;
use crate::systems::arm_of;
use crate::systems::hardware::arm;
use crate::systems::instincts::arm::Going;

/// Where the hand is to go: freely to the first place, then from one to the next without leaving the way between them.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Wanted {
    aims: Vec<At>,
    /// What the hand may touch on its way.
    #[serde(default)]
    touch: Vec<String>,
    /// Ways of the hand that are to point as they do all the time, more or less: what must not be tipped.
    #[serde(default)]
    level: Vec<([f64; 3], [f64; 3])>,
    /// How far to keep from everything (m): the robot and what it holds, on the free way and after the first place.
    free: [f64; 2],
    near: [f64; 2],
    /// Share of full speed.
    speed: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct At {
    at: [f64; 3],
    #[serde(default)]
    of: [f64; 3],
    #[serde(default)]
    keep: Vec<([f64; 3], [f64; 3])>,
    /// How far open doors and drawers are by then (rad, m).
    #[serde(default)]
    open: BTreeMap<String, f64>,
    /// Share of the speed on the way here: something is set down slower than it is carried.
    #[serde(default = "full")]
    speed: f64,
}

fn full() -> f64 {
    1.0
}

impl Live {
    /// A way for the hand from where it is, if there is one. Nothing is ordered by it: see `Order::Follow`.
    pub fn way(&self, wanted: &Wanted) -> Result<Way, String> {
        let state = &self.runner.state;
        let mut body = arm_of(&self.systems, &self.scene)?;
        body.load = arm::held(&body, state).map(|held| (held.middle, held.kg));
        if self.hand() == "palm" {
            body.balls.extend(arm::fingers(&body, state));
        }
        let meant = state.going.as_ref().ok_or("this robot has no arm")?.meant();
        // From where it is meant to be, which is where it is; but if something holds it off, from where it was held.
        const HELD_OFF_M: f64 = 0.006;
        const HELD_OFF: f64 = 0.03;
        let from = arm::posture(state).map_or(meant, |(is, turn)| {
            let (at, points) = body.hand_of(&body.parts_of(Vec3::new(is.body[0], is.body[1], is.body[2]), turn, &is.joints));
            let (to, to_point) = body.hand_of(&body.parts(&meant));
            let askew = (points.rotate(Vec3::Z) - to_point.rotate(Vec3::Z)).len().max((points.rotate(Vec3::X) - to_point.rotate(Vec3::X)).len());
            if (at - to).len() > HELD_OFF_M || askew > HELD_OFF { is } else { meant }
        });
        let held = arm::held(&body, state);
        let solids = arm::room(state);
        let rooms = wanted.aims.iter().map(|aim| {
            let mut solids = solids.clone();
            for (door, to) in &aim.open {
                open(state, door, *to, &mut solids)?;
            }
            Ok(Room { solids, touch: wanted.touch.clone() })
        });
        let clear = |[robot, held]: [f64; 2]| Clear { robot, held };
        let aims: Vec<Aim> = wanted.aims.iter().map(|aim| Aim { at: Some(aim.at), of: aim.of, keep: aim.keep.clone() }).collect();
        if aims.is_empty() {
            return Err("nowhere to go".into());
        }
        let slower: Vec<f64> = wanted.aims.iter().map(|aim| aim.speed.clamp(0.05, 1.0)).collect();
        way::find(&body, &way::Wish {
            from,
            aims: &aims,
            rooms: &rooms.collect::<Result<Vec<_>, String>>()?,
            held: held.as_ref(),
            is_tied: held.is_none() && state.arm.as_ref().is_some_and(|arm| arm.holds.is_some()),
            level: &wanted.level,
            free: clear(wanted.free),
            near: clear(wanted.near),
            speed: wanted.speed.clamp(0.05, 1.0) * body.limits.haste,
            slower: &slower,
        })
    }

    /// Lets time go on until the arm has gone its way and the hand is still.
    pub(super) fn arrive_arm(&mut self) -> Result<(), String> {
        const STILL_M_S: f64 = 0.004;
        const NEAR_M: f64 = 0.002;
        let mut body = arm_of(&self.systems, &self.scene)?;
        body.load = arm::held(&body, &self.runner.state).map(|held| (held.middle, held.kg));
        let going = self.runner.state.going.as_ref().ok_or("this robot has no arm")?;
        let left = going.way.seconds() - going.t;
        self.until(left + body.limits.calms_s, |live| {
            let state = &live.runner.state;
            let (Some(going), hand) = (&state.going, &state.world.bodies[state.bodies["hand"]]) else { return true };
            let Some(at) = hand_as_told(&body, state) else { return true };
            let meant = body.hand_of(&body.parts(&going.meant())).0;
            going.is_there() && hand.vel.len() < STILL_M_S && (at - meant).len() < NEAR_M
        });
        let state = &self.runner.state;
        if state.going.as_ref().is_some_and(Going::is_there) {
            return Ok(());
        }
        let mine = |id: usize| state.parts.iter().any(|part| part.is_robot && part.model.body_ids.contains(&id));
        let name = |id: usize| state.bodies.iter().find(|(_, other)| **other == id).map_or("?", |(name, _)| name);
        let hits = state.bodies.values().filter(|id| mine(**id)).flat_map(|id| state.world.contacts_on(*id, self.runner.dt).map(|touch| (*id, touch.other)));
        let hits: Vec<String> = hits.filter(|(_, other)| !mine(*other)).map(|(part, other)| format!("its {} against {}", name(part), name(other))).collect();
        Err(format!("it does not get to the end of its way: {}", if hits.is_empty() { "it hangs behind".into() } else { hits.join(", ") }))
    }

    /// The arm carries the palm to a place and a turn, at these speeds. A short way it goes straight, and the hand may touch
    /// everything. A long way it finds round what there is, to a little over the place, and then straight down.
    pub(super) fn carry_palm(&mut self, to: Option<Vec3>, turn: Option<Quat>, m_s: f64, rad_s: f64) -> Result<(), String> {
        const STRAIGHT: (f64, f64) = (0.3, 0.8);
        const OVER_M: f64 = 0.08;
        let mut body = arm_of(&self.systems, &self.scene)?;
        let state = &self.runner.state;
        body.balls.extend(arm::fingers(&body, state));
        body.load = arm::held(&body, state).map(|held| (held.middle, held.kg));
        let from = state.going.as_ref().ok_or("this robot has no arm")?.meant();
        let (hand, palm) = (&state.world.bodies[state.bodies["hand"]], &state.world.bodies[state.bodies["palm"]]);
        let of = hand.quat.conj().rotate(palm.pos - hand.pos);
        let (at, turned) = body.hand_of(&body.parts(&from));
        let at = at + turned.rotate(of);
        let place = way::Palm { of, at: to.unwrap_or(at), turn: turn.unwrap_or(turned) };
        let room = Room { touch: state.bodies.keys().cloned().collect(), solids: arm::room(state) };
        let far = (place.at - at).len() > STRAIGHT.0 || 2.0 * place.turn.mul(turned.conj()).w.abs().min(1.0).acos() > STRAIGHT.1;
        let way = if far {
            let over = way::Palm { at: place.at + Vec3::Z * OVER_M, ..place };
            let clear = Clear { robot: 0.02, held: 0.0 };
            let there = way::find(&body, &way::Wish {
                from, aims: &[over.aim()], rooms: &[Room { solids: room.solids.clone(), touch: Vec::new() }], held: None, is_tied: false, level: &[],
                free: clear, near: clear, speed: 0.8, slower: &[1.0],
            })?;
            let last = there.postures[there.postures.len() - 1];
            there.then(way::straight(&body, &last, &place, &room, m_s, rad_s)?)
        } else {
            way::straight(&body, &from, &place, &room, m_s, rad_s)?
        };
        self.runner.state.going.as_mut().ok_or("this robot has no arm")?.follow(way);
        Ok(())
    }

    /// How far the arm's hand is from where it is meant to be just now (m).
    pub fn behind_m(&self) -> f64 {
        let state = &self.runner.state;
        let (Some(going), Ok(body)) = (&state.going, arm_of(&self.systems, &self.scene)) else { return 0.0 };
        hand_as_told(&body, state).map_or(0.0, |at| (at - body.hand_of(&body.parts(&going.meant())).0).len())
    }

    /// The robot's hand: the palm that is carried from outside, or the ball at the end of the arm.
    pub fn hand(&self) -> &'static str {
        if self.runner.state.bodies.contains_key("palm") { "palm" } else { "hand" }
    }
}

/// Where the arm's hand is, by what its motors tell and its eye has seen.
fn hand_as_told(body: &robot::arm::Arm, state: &State) -> Option<Vec3> {
    let (is, turn) = arm::posture(state)?;
    let off = state.going.as_ref().map_or(Vec3::ZERO, |going| going.off.0);
    Some(body.hand_of(&body.parts_of(robot::arm::vec3(is.body), turn, &is.joints)).0 + off)
}

/// Puts a door's solids where they are when it is so far open.
fn open(state: &State, door: &str, to: f64, solids: &mut [robot::arm::solid::Solid]) -> Result<(), String> {
    let id = state.parts.iter().find_map(|part| part.model.joint(door)).ok_or(format!("there is no door or drawer '{door}'"))?;
    let joint = &state.world.joints[id];
    let frame = &state.world.bodies[joint.a];
    let (at, axis) = (frame.pos + frame.quat.rotate(joint.local_anchor_a), frame.quat.rotate(joint.local_axis_a));
    let more = to - joint.position;
    let (turn, slide) = match joint.kind {
        JointKind::Hinge => (Quat::from_axis_angle(axis, more), Vec3::ZERO),
        _ => (Quat::IDENTITY, axis * more),
    };
    for solid in solids.iter_mut().filter(|solid| solid.whole == door) {
        solid.at = at + turn.rotate(solid.at - at) + slide;
        solid.turn = turn.mul(solid.turn).normalized();
    }
    Ok(())
}
