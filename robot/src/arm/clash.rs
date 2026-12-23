//! Whether a posture is in the way of something: the arm, the box, the ropes and what is held, against the room and each other.

use math::{Quat, Vec3};

use super::ropes;
use super::solid::{Shape, Solid};
use super::{Arm, G, Held, JOINTS, Posture, vec3};

/// What the robot has to keep clear of.
#[derive(Clone, Debug, Default)]
pub struct Room {
    pub solids: Vec<Solid>,
    /// What the hand may touch, but nothing else of the robot: by its name, or the name of what it is a part of.
    pub touch: Vec<String>,
}

/// How far everything is to keep from everything else (m).
#[derive(Clone, Copy, Debug)]
pub struct Clear {
    pub robot: f64,
    /// What is held. Less than nothing: it may still stand on something.
    pub held: f64,
}

const ROPE_M: f64 = 0.004;
/// No part of the arm is further than this from the box's middle, with something in the hand.
const REACH_M: f64 = 1.35;

/// Whether something is in the way of the box and its ropes, wherever the arm is.
pub fn box_clash(arm: &Arm, middle: Vec3, turn: Quat, room: &Room, clear: f64) -> Option<String> {
    let around = Solid { name: String::new(), whole: String::new(), at: middle, turn, shape: Shape::Box(arm.half) };
    room.solids.iter().find_map(|solid| {
        if arm.ropes.iter().any(|rope| solid.is_crossed(rope.hook, middle + turn.rotate(rope.on_body), ROPE_M + clear)) {
            return Some(format!("a rope against {}", solid.name));
        }
        boxes_meet(&around, solid, clear).then(|| format!("the box against {}", solid.name))
    })
}

/// What is in the way of what, if anything.
pub fn clash(arm: &Arm, posture: &Posture, room: &Room, held: Option<&Held>, clear: Clear) -> Option<String> {
    let parts = arm.parts(posture);
    let (middle, turn) = (vec3(posture.body), parts[0].turn);
    let balls: Vec<(usize, Vec3, f64)> = arm.balls.iter().map(|(after, was, radius)| (*after, parts[*after].place(*was), *radius)).collect();
    let points: Vec<Vec3> = held.map_or(Vec::new(), |held| held.points.iter().map(|was| parts[JOINTS].place(*was)).collect());
    let name = |after: usize| arm.joints[after - 1].name.as_str();
    let corners: Vec<(Vec3, Vec3)> = arm.ropes.iter().map(|rope| (rope.hook, middle + turn.rotate(rope.on_body))).collect();
    let around = Solid { name: String::new(), whole: String::new(), at: middle, turn, shape: Shape::Box(arm.half) };

    // Itself.
    for &(after, at, radius) in balls.iter().filter(|(after, ..)| *after >= 4) {
        if around.distance(at) < radius + 0.01 {
            return Some(format!("{} against the box", name(after)));
        }
        if corners.iter().any(|(a, b)| from_line(at, *a, *b) < radius + 0.01) {
            return Some(format!("{} against a rope", name(after)));
        }
    }
    let upper = || balls.iter().filter(|(after, ..)| (2..=3).contains(after));
    if let Some((_, hand, radius)) = balls.iter().find(|(after, ..)| *after == JOINTS) {
        if upper().any(|(_, at, r)| (*at - *hand).len() < r + radius + 0.01) {
            return Some("the hand against the upper arm".into());
        }
    }
    for point in &points {
        let on_arm = balls.iter().any(|(after, at, r)| *after <= 5 && (*at - *point).len() < *r + 0.005);
        if on_arm || around.distance(*point) < 0.01 || corners.iter().any(|(a, b)| from_line(*point, *a, *b) < 0.01) {
            return Some("what is held against the robot".into());
        }
    }

    // The room.
    if let Some(hit) = box_clash(arm, middle, turn, room, clear.robot) {
        return Some(hit);
    }
    for solid in &room.solids {
        let reach = solid.reach();
        if (solid.at - middle).len() > reach + REACH_M && !matches!(solid.shape, Shape::Floor) {
            continue;
        }
        let near = |at: Vec3, room: f64| (at - solid.at).len() < reach + room;
        let may_touch = room.touch.iter().any(|name| *name == solid.name || *name == solid.whole);
        for &(after, at, radius) in &balls {
            let hits = near(at, radius + clear.robot) && solid.distance(at) < radius + clear.robot;
            if hits && !(may_touch && after == JOINTS) {
                return Some(format!("{} against {}", name(after), solid.name));
            }
        }
        if points.iter().any(|at| near(*at, clear.held) && solid.distance(*at) < clear.held) {
            return Some(format!("what is held against {}", solid.name));
        }
    }
    None
}

/// Whether the ropes can carry a posture: they only pull.
pub fn hangs(arm: &Arm, posture: &Posture, held: Option<&Held>) -> bool {
    const PUSH_N: f64 = 3.0;
    const TWIST_NM: f64 = 0.5;
    // Somewhat more than what it weighs: where the ropes can only just hold it level, it sways.
    const MORE: f64 = 1.08;
    // It is not to lean more than this (cos): the arm has then little left to put right with.
    const LEANS: f64 = 0.97;
    let parts = arm.parts(posture);
    let turn = parts[0].turn;
    let (down, turns) = arm.weight(&parts, held);
    let turns = if arm.leans { turns } else { turns * MORE };
    let within = (arm.limits.least_n, arm.limits.most_n);
    let pulls = ropes::pulls(&arm.ropes, vec3(posture.body), turn, Vec3::Z * down, -turns, within, &[]);
    let (push, twist) = ropes::gives(&arm.ropes, vec3(posture.body), turn, &pulls);
    down > G && turn.rotate(Vec3::Z).z > LEANS && (push - Vec3::Z * down).len() < PUSH_N && (twist + turns).len() < TWIST_NM
}

fn from_line(point: Vec3, a: Vec3, b: Vec3) -> f64 {
    let way = b - a;
    let along = ((point - a).dot(way) / way.len_sq()).clamp(0.0, 1.0);
    (a + way * along - point).len()
}

/// Whether two boxes are nearer each other than this: they are not, if they lie apart along any of these ways.
fn boxes_meet(a: &Solid, b: &Solid, room: f64) -> bool {
    let half = |solid: &Solid| match solid.shape {
        Shape::Box(half) => half,
        Shape::Round { radius, half, ends } => Vec3::new(radius, radius, half + ends),
        Shape::Floor => Vec3::ZERO,
    };
    if matches!(b.shape, Shape::Floor) {
        return a.at.z - half(a).z < b.at.z + room;
    }
    let sides = |solid: &Solid| [Vec3::X, Vec3::Y, Vec3::Z].map(|way| solid.turn.rotate(way));
    let (sa, sb, ha, hb, between) = (sides(a), sides(b), half(a), half(b), b.at - a.at);
    let apart = |way: Vec3| {
        let long = way.len();
        let spread = |sides: &[Vec3; 3], half: Vec3| (0..3).map(|k| (sides[k].dot(way) * half.get(k)).abs()).sum::<f64>();
        long > 1e-6 && between.dot(way).abs() > spread(&sa, ha) + spread(&sb, hb) + room * long
    };
    let crossed = sa.iter().flat_map(|x| sb.iter().map(|y| x.cross(*y)));
    !sa.iter().chain(&sb).copied().chain(crossed).any(apart)
}
