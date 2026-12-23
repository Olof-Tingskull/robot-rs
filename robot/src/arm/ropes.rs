//! The ropes the body hangs in: how hard each has to pull. Ropes only pull, so not every push and turn can be had.

use math::{Quat, Vec3};

/// A rope: where it is fastened in the ceiling, and where on the body, seen from its middle.
#[derive(Clone, Copy, Debug)]
pub struct Rope {
    pub hook: Vec3,
    pub on_body: Vec3,
}

/// Nearly nothing: how much an even pull in all ropes is worth against the right force.
const EVEN: f64 = 1e-4;
/// A wrong turn counts as a wrong push this far out (m).
const TURN_M: f64 = 0.15;
const ROUNDS: usize = 400;

/// How hard each rope pulls (N) to give the body this push and turn, each between `least` and `most`; as near as the ropes can.
/// `start`: the pulls just before, to begin from.
pub fn pulls(ropes: &[Rope], at: Vec3, turn: Quat, push: Vec3, twist: Vec3, (least, most): (f64, f64), start: &[f64]) -> Vec<f64> {
    let rows: Vec<(Vec3, Vec3)> = ropes.iter().map(|rope| {
        let arm = turn.rotate(rope.on_body);
        let way = (rope.hook - at - arm).normalized_or(Vec3::Z);
        (way, arm.cross(way) * (1.0 / TURN_M))
    }).collect();
    let even = push.len() / ropes.len() as f64;
    let mut pulls: Vec<f64> = (0..ropes.len()).map(|i| start.get(i).copied().unwrap_or(even).clamp(least, most)).collect();
    let (mut push, mut twist) = (push, twist * (1.0 / TURN_M));
    for ((a, b), pull) in rows.iter().zip(&pulls) {
        (push, twist) = (push - *a * *pull, twist - *b * *pull);
    }
    // One rope at a time takes what it can of what is left.
    for _ in 0..ROUNDS {
        let mut most_changed: f64 = 0.0;
        for ((a, b), pull) in rows.iter().zip(&mut pulls) {
            let better = (a.dot(push) + b.dot(twist) - EVEN * (*pull - even)) / (a.dot(*a) + b.dot(*b) + EVEN);
            let next = (*pull + better).clamp(least, most);
            let more = next - *pull;
            (push, twist, *pull) = (push - *a * more, twist - *b * more, next);
            most_changed = most_changed.max(more.abs());
        }
        if most_changed < 0.01 {
            break;
        }
    }
    pulls
}

/// The push and the turn that such pulls give the body.
pub fn gives(ropes: &[Rope], at: Vec3, turn: Quat, pulls: &[f64]) -> (Vec3, Vec3) {
    ropes.iter().zip(pulls).fold((Vec3::ZERO, Vec3::ZERO), |(push, twist), (rope, pull)| {
        let arm = turn.rotate(rope.on_body);
        let force = (rope.hook - at - arm).normalized_or(Vec3::Z) * *pull;
        (push + force, twist + arm.cross(force))
    })
}

/// How much of each of three ways makes up another, if they do not lie in a plane.
pub fn shares([a, b, c]: [Vec3; 3], to: Vec3) -> Option<[f64; 3]> {
    let whole = a.dot(b.cross(c));
    (whole.abs() > 1e-9).then(|| [to.dot(b.cross(c)), to.dot(c.cross(a)), to.dot(a.cross(b))].map(|part| part / whole))
}

/// How hard each of three ropes pulls when they carry a weight between them: there is only one answer, and it says nothing of turning.
pub fn carry(ropes: &[Rope], at: Vec3, turn: Quat, down: f64) -> Vec<f64> {
    let &[a, b, c] = ropes else { return vec![0.0; ropes.len()] };
    let ways = [a, b, c].map(|rope| (rope.hook - at - turn.rotate(rope.on_body)).normalized_or(Vec3::Z));
    shares(ways, Vec3::Z * down).map_or(vec![0.0; 3], Vec::from)
}
