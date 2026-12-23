//! The posture that puts the hand somewhere: from a posture near by, a few small steps, each the best there is for the hand.

use math::Vec3;
use serde::{Deserialize, Serialize};

use super::{Arm, JOINTS, Posture, vec3};

/// Where the hand is to be.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Aim {
    pub at: Option<[f64; 3]>,
    /// What of the hand is to be there: seen from its middle, as it hangs straight down. Nought: its middle; else for example the
    /// middle of what it holds.
    #[serde(default)]
    pub of: [f64; 3],
    /// Ways of the hand (as it hangs straight down) that are to point some way in the room: `[[0,0,-1], [1,0,0]]`: the hand points
    /// along x. One leaves it free to turn about that way, two say it all.
    #[serde(default)]
    pub keep: Vec<([f64; 3], [f64; 3])>,
}

/// Everything that can move: the box three ways, and the joints.
pub const FREE: usize = JOINTS + 3;
/// What a wrong turn counts for (m a radian).
const TURN_M: f64 = 0.3;
/// How gladly the box moves, against a joint: so many metres for a radian.
const BODY: f64 = 0.35;
const STEPS: usize = 40;

impl Aim {
    /// How far off a posture is (m, and a radian as `TURN_M`).
    pub fn misses(&self, arm: &Arm, posture: &Posture) -> f64 {
        let (at, turn) = arm.hand_of(&arm.parts(posture));
        let off = self.at.map_or(0.0, |to| (vec3(to) - at - turn.rotate(vec3(self.of))).len());
        self.keep.iter().fold(off, |off, (hand, room)| off.max(TURN_M * (vec3(*room) - turn.rotate(vec3(*hand))).len()))
    }
}

/// The posture for an aim, from a posture near by, or nothing. `box_moves`: whether the box may move too.
pub fn reach(arm: &Arm, from: &Posture, aim: &Aim, box_moves: bool, near: f64) -> Option<Posture> {
    let mut now = *from;
    for _ in 0..STEPS {
        if aim.misses(arm, &now) < near {
            return Some(now);
        }
        step(arm, &mut now, aim, box_moves);
    }
    (aim.misses(arm, &now) < near).then_some(now)
}

/// One step of least squares, not further than what is sure to be right.
fn step(arm: &Arm, now: &mut Posture, aim: &Aim, box_moves: bool) {
    const CALM: f64 = 1e-4;
    let parts = arm.parts(now);
    let (hand, turn) = arm.hand_of(&parts);
    let hand = hand + turn.rotate(vec3(aim.of));
    let lines: [(Vec3, Vec3); JOINTS] = std::array::from_fn(|joint| arm.line(&parts, joint));
    // A row for each number that is off: how much each thing that moves changes it.
    let mut sums = [[0.0; FREE]; FREE];
    let mut wants = [0.0; FREE];
    let mut row = |by: &dyn Fn(usize) -> Vec3, off: Vec3| {
        let ways: [Vec3; FREE] = std::array::from_fn(by);
        for i in 0..FREE {
            wants[i] += ways[i].dot(off);
            for k in 0..FREE {
                sums[i][k] += ways[i].dot(ways[k]);
            }
        }
    };
    let slide = |i: usize| if box_moves { [Vec3::X, Vec3::Y, Vec3::Z][i] * BODY } else { Vec3::ZERO };
    if let Some(to) = aim.at {
        let by = |i: usize| if i < 3 { slide(i) } else { lines[i - 3].1.cross(hand - lines[i - 3].0) };
        row(&by, shorter(vec3(to) - hand, 0.15));
    }
    for (way, room) in &aim.keep {
        let way = turn.rotate(vec3(*way));
        let by = |i: usize| if i < 3 { Vec3::ZERO } else { lines[i - 3].1.cross(way) * TURN_M };
        row(&by, shorter(vec3(*room) - way, 0.5) * TURN_M);
    }
    for (i, sum) in sums.iter_mut().enumerate() {
        sum[i] += CALM;
    }
    let change = solve(sums, wants);
    for (i, joint) in arm.joints.iter().enumerate() {
        now.joints[i] = (now.joints[i] + change[i + 3]).clamp(joint.least + KEEP_OFF, joint.most - KEEP_OFF);
    }
    for (i, at) in now.body.iter_mut().enumerate() {
        *at += change[i] * BODY;
    }
    now.body[2] = now.body[2].clamp(arm.limits.low_m, arm.limits.high_m);
}

/// Every joint stays this far from its stop (rad): room to put itself right.
const KEEP_OFF: f64 = 0.05;

fn shorter(v: Vec3, most: f64) -> Vec3 {
    v * (most / v.len().max(most))
}

/// Solves a set of equations whose table is the same on both sides of its middle (Cholesky).
fn solve(mut a: [[f64; FREE]; FREE], mut b: [f64; FREE]) -> [f64; FREE] {
    for i in 0..FREE {
        for k in 0..=i {
            let left: f64 = a[i][k] - (0..k).map(|j| a[i][j] * a[k][j]).sum::<f64>();
            a[i][k] = if i == k { left.max(1e-12).sqrt() } else { left / a[k][k] };
        }
        b[i] = (b[i] - (0..i).map(|j| a[i][j] * b[j]).sum::<f64>()) / a[i][i];
    }
    for i in (0..FREE).rev() {
        b[i] = (b[i] - (i + 1..FREE).map(|j| a[j][i] * b[j]).sum::<f64>()) / a[i][i];
    }
    b
}
