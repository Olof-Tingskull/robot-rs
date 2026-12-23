//! How to get there: a posture for where the hand is to go, a way to it without hitting anything, and how fast.
//!
//! The way is found by growing two trees of postures, one from here and one from there, until they meet (RRT-connect). Then every
//! needless turn is taken out, and it is run through at an even speed that begins and ends softly: what jerks makes the box swing.

use serde::{Deserialize, Serialize};

use super::clash::{Clear, Room, box_clash, clash, hangs};
use super::reach::{Aim, reach};
use super::{Arm, Held, JOINTS, Posture, vec3};
use math::{Quat, Vec3};

/// Postures, so far apart in time.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Way {
    pub every_s: f64,
    pub postures: Vec<Posture>,
}

/// Something the hand is to do: go freely to the first aim, then from one to the next without leaving the way between them.
pub struct Wish<'a> {
    pub from: Posture,
    pub aims: &'a [Aim],
    /// The room as it is at each aim: a door that is opened stands otherwise at each.
    pub rooms: &'a [Room],
    pub held: Option<&'a Held>,
    /// It holds a door: the hand can go nowhere but along with that, from how it is now.
    pub is_tied: bool,
    /// Ways of the hand that must point as they do, all the time, more or less: a mug is not tipped.
    pub level: &'a [([f64; 3], [f64; 3])],
    /// How far to keep from everything on the free way, and when it is near its work.
    pub free: Clear,
    pub near: Clear,
    /// Share of full speed, and of that on the way to each aim.
    pub speed: f64,
    pub slower: &'a [f64],
}

/// Where the palm of a hand on the arm is to be, and how turned. `of`: where the palm is, seen from the arm's last piece.
#[derive(Clone, Copy, Debug)]
pub struct Palm {
    pub of: Vec3,
    pub at: Vec3,
    pub turn: Quat,
}

impl Palm {
    pub fn aim(&self) -> Aim {
        let list = |v: Vec3| [v.x, v.y, v.z];
        let keep = [Vec3::X, Vec3::Z].map(|way| (list(way), list(self.turn.rotate(way))));
        Aim { at: Some(list(self.at)), of: list(self.of), keep: keep.to_vec() }
    }
}

/// How fast the box moves (m/s).
const BODY_M_S: f64 = 0.45;
/// And the hand.
const HAND_M_S: f64 = 0.9;
/// How long it takes to get up to speed, and how long that itself takes to begin (s).
const SOFT_S: [f64; 2] = [0.45, 0.25];
/// So short that it hardly cuts a corner.
const CORNER_S: f64 = 0.12;
const EVERY_S: f64 = 0.05;
/// The hand is as good as there (m).
const THERE_M: f64 = 0.0015;
/// So near the first aim it need not go there first: what is lifted hangs a little lower than it was meant to.
const HERE_M: f64 = 0.012;
/// The same where a new load may have made the box lean, and how long it may take the arm to right itself (s at full speed).
const LEANT_M: f64 = 0.08;
const LEANT_S: f64 = 1.5;
/// A thing that is to be kept level may lean so much (as `Aim::misses` counts: 0.3 m a radian): 8 degrees.
const LEAN: f64 = 0.042;
/// Postures looked at: so far apart on the way (s at full speed).
const LOOK_S: f64 = 0.035;
const STRIDE_S: f64 = 0.25;
/// Places tried for the box, no further off than this (m), and then postures.
const PLACES: usize = 1500;
const FAR_M: f64 = 1.25;
const TRIES: usize = 8000;
const GROWS: usize = 6000;
/// So often it looks near by, and not anywhere.
const NEARBY: f64 = 0.4;

/// The way with the most room round it that there is.
pub fn find(arm: &Arm, wish: &Wish) -> Result<Way, String> {
    const NARROWER: [f64; 3] = [1.0, 0.6, 0.3];
    let mut found = Err(String::new());
    for share in NARROWER {
        let free = Clear { robot: wish.free.robot * share, held: wish.free.held * share };
        // Where it is narrow it goes slower, and so nearer its way.
        found = find_with(arm, &Wish { free, speed: wish.speed * share.sqrt(), ..*wish });
        if found.is_ok() {
            break;
        }
    }
    found
}

fn find_with(arm: &Arm, wish: &Wish) -> Result<Way, String> {
    let mut luck = Luck(0x9E37_79B9_7F4A_7C15);
    let mut why = Why::default();
    // It may already be where the first aim is: then there is nothing free to go.
    let here = (wish.aims[0].misses(arm, &wish.from) < HERE_M).then(|| follow(arm, wish, &wish.from, &mut why)).flatten();
    // Or nearly there: what is taken hold of makes a box in few ropes lean, and the arm has to hold itself otherwise to lift it.
    let here = here.or_else(|| {
        let near = arm.leans && wish.aims[0].misses(arm, &wish.from) < LEANT_M;
        let first = near.then(|| reach(arm, &wish.from, &wish.aims[0], true, THERE_M)).flatten().filter(|first| apart(arm, &wish.from, first) < LEANT_S)?;
        let mut way = follow(arm, wish, &first, &mut why)?;
        way.insert(0, wish.from);
        Some(way)
    });
    if let Some(ways) = here {
        return Ok(timed(arm, wish, &ways, true));
    }
    if wish.is_tied {
        return Err(format!("no way on from how it holds it: {}", why.most()));
    }
    let ends = ends(arm, wish, &mut luck, &mut why);
    if ends.is_empty() {
        return Err(format!("no posture reaches there: {}", why.most()));
    }
    let free = grow(arm, wish, &ends, &mut luck).ok_or("no way there without hitting something")?;
    let last = free.last().copied().unwrap_or(wish.from);
    let rest = ends.into_iter().find(|end| end[0] == last).unwrap_or_default();
    let mut way = timed(arm, wish, &shorten(arm, wish, free, &mut luck), false);
    way.postures.extend(timed(arm, wish, &rest, true).postures.into_iter().skip(1));
    Ok(way)
}

/// Straight to a place, the palm turning evenly on the way, at these speeds but no faster than the arm can.
pub fn straight(arm: &Arm, from: &Posture, to: &Palm, room: &Room, m_s: f64, rad_s: f64) -> Result<Way, String> {
    const STEP: (f64, f64) = (0.005, 0.03);
    /// Up to speed and down again (s).
    const SOFT_S: f64 = 0.2;
    const EXACT_M: f64 = 0.0002;
    const HASTE: f64 = 0.8;
    const CLEAR: Clear = Clear { robot: 0.003, held: 0.0 };
    let (at, turned) = arm.hand_of(&arm.parts(from));
    let at = at + turned.rotate(to.of);
    let mut left = to.turn.mul(turned.conj()).normalized();
    if left.w < 0.0 {
        left = Quat { w: -left.w, x: -left.x, y: -left.y, z: -left.z };
    }
    let axis = Vec3::new(left.x, left.y, left.z);
    let (far, angle) = ((to.at - at).len(), 2.0 * axis.len().atan2(left.w));
    let axis = axis.normalized_or(Vec3::Z);
    let steps = (far / STEP.0).max(angle / STEP.1).ceil() as usize;
    let mut way = vec![*from];
    let mut seconds = vec![0.0];
    for k in 1..=steps {
        let share = k as f64 / steps as f64;
        let aim = Palm { of: to.of, at: at + (to.at - at) * share, turn: Quat::from_axis_angle(axis, angle * share).mul(turned) }.aim();
        let now = &way[k - 1];
        let next = [true, false].into_iter().find_map(|box_moves| reach(arm, now, &aim, box_moves, EXACT_M));
        let next = next.ok_or("the arm does not reach there with the hand turned so")?;
        if let Some(hit) = clash(arm, &next, room, None, CLEAR) {
            return Err(format!("the arm would not get there: {hit}"));
        }
        if !hangs(arm, &next, None) {
            return Err("the ropes cannot carry it there".into());
        }
        let takes = (far / m_s).max(angle / rad_s) / steps as f64;
        seconds.push(seconds[k - 1] + takes.max(apart(arm, now, &next) / HASTE));
        way.push(next);
    }
    // At an even speed, but softly up to it and down from it: the average over a while.
    let whole = seconds[steps];
    let when = |t: f64| {
        let t = t.clamp(0.0, whole);
        let k = seconds.partition_point(|at| *at <= t).clamp(1, steps.max(1)).min(steps);
        if k == 0 { way[0] } else { between(&way[k - 1], &way[k], (t - seconds[k - 1]) / (seconds[k] - seconds[k - 1]).max(1e-9)) }
    };
    const EVERY_S: f64 = 0.02;
    const LOOKS: usize = 10;
    let count = ((whole + SOFT_S) / EVERY_S).ceil() as usize;
    let soft = |t: f64| average((0..LOOKS + 1).map(|j| when(t - SOFT_S * j as f64 / LOOKS as f64)));
    let mut postures: Vec<Posture> = (0..=count).map(|k| soft(k as f64 * EVERY_S)).collect();
    postures.push(way[steps]);
    Ok(Way { every_s: EVERY_S, postures })
}

/// What most often stood in the way, to say when nothing was found.
#[derive(Default)]
struct Why(std::collections::BTreeMap<String, usize>);

impl Why {
    fn not(&mut self, why: impl Into<String>) {
        *self.0.entry(why.into()).or_default() += 1;
    }

    fn most(&self) -> String {
        let mut all: Vec<_> = self.0.iter().collect();
        all.sort_by_key(|(_, count)| std::cmp::Reverse(**count));
        all.iter().take(4).map(|(why, count)| format!("{why} ({count})")).collect::<Vec<_>>().join(", ")
    }
}

/// Postures for the first aim from which all the others can be followed; the nearest first.
fn ends(arm: &Arm, wish: &Wish, luck: &mut Luck, why: &mut Why) -> Vec<Vec<Posture>> {
    const ENOUGH: usize = 12;
    let mut ends: Vec<(f64, Vec<Posture>)> = Vec::new();
    let at = wish.aims[0].at.unwrap_or({
        let hand = arm.hand_of(&arm.parts(&wish.from)).0;
        [hand.x, hand.y, hand.z]
    });
    // First where the box can hang at all, near enough: in a corner that is what is hard to find.
    let mut hangs_at = Vec::new();
    for _ in 0..PLACES {
        let (round, away) = (luck.between(-3.15, 3.15), luck.between(0.0, FAR_M));
        let high = (at[2] + luck.between(-0.5, 1.2)).clamp(arm.limits.low_m, arm.limits.high_m);
        let place = [at[0] + away * round.cos(), at[1] + away * round.sin(), high];
        match box_clash(arm, vec3(place), math::Quat::IDENTITY, &wish.rooms[0], wish.free.robot) {
            Some(hit) => why.not(hit),
            None => hangs_at.push(place),
        }
    }
    if hangs_at.is_empty() {
        return Vec::new();
    }
    for n in 0..TRIES {
        // The first tries stay near how it holds itself now.
        let mut guess = wish.from;
        let wide = (n as f64 / 40.0).min(1.0);
        let place = hangs_at[(luck.between(0.0, hangs_at.len() as f64) as usize).min(hangs_at.len() - 1)];
        for (guess, to) in guess.body.iter_mut().zip(place) {
            *guess += (to - *guess) * if n % 2 == 1 { 1.0 } else { wide.max(0.5) };
        }
        for (joint, guess) in arm.joints.iter().zip(&mut guess.joints) {
            let (least, most) = (joint.least.max(-3.15), joint.most.min(3.15));
            *guess = (*guess + wide * luck.between(-1.0, 1.0) * (most - least) / 2.0).clamp(least, most);
        }
        // Every other time the box stays there, and only the arm reaches out.
        let Some(first) = reach(arm, &guess, &wish.aims[0], n % 2 == 0, THERE_M) else {
            why.not("it does not reach");
            continue;
        };
        if let Some(hit) = clash(arm, &first, &wish.rooms[0], wish.held, wish.free) {
            why.not(hit);
            continue;
        }
        if !hangs(arm, &first, wish.held) {
            why.not("the ropes cannot carry it");
            continue;
        }
        if let Some(way) = follow(arm, wish, &first, why) {
            let far = way.windows(2).map(|two| apart(arm, &two[0], &two[1])).sum::<f64>();
            ends.push((apart(arm, &wish.from, &first) + far, way));
            if ends.len() >= ENOUGH {
                break;
            }
        }
    }
    ends.sort_by(|a, b| a.0.total_cmp(&b.0));
    ends.into_iter().map(|(_, way)| way).collect()
}

/// From the first aim through all the others, in small steps, or nothing if it cannot.
fn follow(arm: &Arm, wish: &Wish, first: &Posture, why: &mut Why) -> Option<Vec<Posture>> {
    let mut way = vec![*first];
    let mut now = *first;
    for (n, (aim, room)) in wish.aims.iter().zip(wish.rooms).enumerate().skip(1) {
        // With the box moving along, or if that does not go, with the arm alone.
        let mut wrong = String::new();
        let next = [true, false].into_iter().find_map(|box_moves| {
            let next = reach(arm, &now, aim, box_moves, THERE_M).filter(|next| apart(arm, &now, next) < 0.6);
            // All the way there, too: the arm may have to swing round for a small step of the hand.
            let hit = next.as_ref().map_or(Some("it cannot go on".into()), |next| {
                if strays(arm, aim, &now, next) {
                    return Some("it does not go straight".into());
                }
                let steps = (apart(arm, &now, next) / LOOK_S).ceil().max(1.0) as usize;
                let hit = (1..=steps).rev().find_map(|k| clash(arm, &between(&now, next, k as f64 / steps as f64), room, wish.held, wish.near));
                hit.or_else(|| (!hangs(arm, next, wish.held)).then(|| "the ropes cannot carry it".into()))
            });
            if let Some(hit) = hit {
                wrong = hit;
                return None;
            }
            next
        });
        let Some(next) = next else {
            why.not(format!("{wrong} at place {n}"));
            return None;
        };
        way.push(next);
        now = next;
    }
    Some(way)
}

/// Whether the hand leaves the straight way between two postures, when all joints turn evenly from one to the other: what it holds may
/// not let it.
fn strays(arm: &Arm, aim: &Aim, a: &Posture, b: &Posture) -> bool {
    const ASIDE_M: f64 = 0.003;
    const ASKEW: f64 = 0.02;
    const LOOKS: usize = 6;
    let hand = |share: f64| arm.hand_of(&arm.parts(&between(a, b, share)));
    let (first, last) = (hand(0.0), hand(1.0));
    let place = |(at, turn): (math::Vec3, math::Quat)| at + turn.rotate(vec3(aim.of));
    let way = |(_, turn): (math::Vec3, math::Quat), way: [f64; 3]| turn.rotate(vec3(way));
    let off = |is: math::Vec3, a: math::Vec3, b: math::Vec3, share: f64| (a + (b - a) * share - is).len();
    (1..LOOKS).any(|k| {
        let (share, now) = (k as f64 / LOOKS as f64, hand(k as f64 / LOOKS as f64));
        off(place(now), place(first), place(last), share) > ASIDE_M
            || aim.keep.iter().any(|(hand, _)| off(way(now, *hand), way(first, *hand), way(last, *hand), share) > ASKEW)
    })
}

// ---- The free way ----

struct Tree {
    postures: Vec<Posture>,
    before: Vec<usize>,
}

impl Tree {
    fn nearest(&self, arm: &Arm, to: &Posture) -> usize {
        let far = |at: &usize| apart(arm, &self.postures[*at], to);
        (0..self.postures.len()).min_by(|a, b| far(a).total_cmp(&far(b))).unwrap_or(0)
    }

    fn back(&self, mut at: usize) -> Vec<Posture> {
        let mut way = vec![self.postures[at]];
        while self.before[at] != at {
            at = self.before[at];
            way.push(self.postures[at]);
        }
        way
    }
}

fn grow(arm: &Arm, wish: &Wish, ends: &[Vec<Posture>], luck: &mut Luck) -> Option<Vec<Posture>> {
    let goals: Vec<Posture> = ends.iter().map(|way| way[0]).collect();
    // As the crow flies, if it can.
    if let Some(goal) = goals.iter().find(|goal| is_free(arm, wish, &wish.from, goal)) {
        return Some(vec![wish.from, *goal]);
    }
    let (mut a, mut b) = (
        Tree { postures: vec![wish.from], before: vec![0] },
        Tree { before: (0..goals.len()).collect(), postures: goals },
    );
    let mut turned = false;
    for _ in 0..GROWS {
        let to = if luck.between(0.0, 1.0) < NEARBY {
            let ends = [&a, &b].map(|tree| tree.postures[(luck.between(0.0, tree.postures.len() as f64) as usize).min(tree.postures.len() - 1)]);
            near(arm, &ends[usize::from(luck.between(0.0, 1.0) < 0.5)], luck)
        } else {
            anywhere(arm, &wish.from, &b.postures[0], luck)
        };
        if let Some(new) = stretch(arm, wish, &mut a, &to, false) {
            let met = a.postures[new];
            if let Some(end) = stretch(arm, wish, &mut b, &met, true) {
                if apart(arm, &b.postures[end], &met) < 1e-6 {
                    let (mut one, mut two) = (a.back(new), b.back(end));
                    if turned {
                        std::mem::swap(&mut one, &mut two);
                    }
                    one.reverse();
                    one.extend(two.into_iter().skip(1));
                    return Some(one);
                }
            }
        }
        std::mem::swap(&mut a, &mut b);
        turned = !turned;
    }
    None
}

/// Grows a tree towards a posture: one stride, or `all_the_way` as long as nothing is in the way. Gives the last it came to.
fn stretch(arm: &Arm, wish: &Wish, tree: &mut Tree, to: &Posture, all_the_way: bool) -> Option<usize> {
    let mut at = tree.nearest(arm, to);
    let mut grown = None;
    loop {
        let from = tree.postures[at];
        let far = apart(arm, &from, to);
        if far < 1e-9 {
            return Some(at);
        }
        let next = level(arm, wish, if far <= STRIDE_S { *to } else { between(&from, to, STRIDE_S / far) });
        let next = next.filter(|next| apart(arm, next, to) < far && is_free(arm, wish, &from, next));
        let Some(next) = next else { return grown };
        tree.postures.push(next);
        tree.before.push(at);
        at = tree.postures.len() - 1;
        grown = Some(at);
        if !all_the_way {
            return grown;
        }
    }
}

/// The posture with what is held made level again, if it has to be.
fn level(arm: &Arm, wish: &Wish, posture: Posture) -> Option<Posture> {
    if wish.level.is_empty() {
        return Some(posture);
    }
    let aim = Aim { keep: wish.level.to_vec(), ..Aim::default() };
    if aim.misses(arm, &posture) < LEAN { Some(posture) } else { reach(arm, &posture, &aim, false, LEAN / 2.0) }
}

/// Whether nothing is in the way between two postures.
fn is_free(arm: &Arm, wish: &Wish, a: &Posture, b: &Posture) -> bool {
    let steps = (apart(arm, a, b) / LOOK_S).ceil().max(1.0) as usize;
    let aim = Aim { keep: wish.level.to_vec(), ..Aim::default() };
    (1..=steps).all(|k| {
        let posture = between(a, b, k as f64 / steps as f64);
        (wish.level.is_empty() || aim.misses(arm, &posture) < 1.5 * LEAN)
            && clash(arm, &posture, &wish.rooms[0], wish.held, wish.free).is_none()
            && (k % 7 != 0 && k != steps || hangs(arm, &posture, wish.held))
    })
}

/// Not far from a posture it has found: that is how it gets out of a narrow place.
fn near(arm: &Arm, posture: &Posture, luck: &mut Luck) -> Posture {
    let body: [f64; 3] = std::array::from_fn(|k| posture.body[k] + luck.between(-0.3, 0.3));
    let joints = std::array::from_fn(|k| (posture.joints[k] + luck.between(-0.7, 0.7)).clamp(arm.joints[k].least, arm.joints[k].most));
    Posture { body: [body[0], body[1], body[2].clamp(arm.limits.low_m, arm.limits.high_m)], joints }
}

fn anywhere(arm: &Arm, one: &Posture, two: &Posture, luck: &mut Luck) -> Posture {
    let mut posture = *one;
    let walls = [arm.room[0], arm.room[1], (arm.limits.low_m, arm.limits.high_m)];
    for (k, (least, most)) in walls.into_iter().enumerate() {
        posture.body[k] = luck.between(least, most);
    }
    for (k, joint) in arm.joints.iter().enumerate() {
        let (a, b) = (one.joints[k], two.joints[k]);
        posture.joints[k] = luck.between((a.min(b) - 1.6).max(joint.least), (a.max(b) + 1.6).min(joint.most));
    }
    posture
}

/// Takes a straight way past every turn that is not needed.
fn shorten(arm: &Arm, wish: &Wish, mut way: Vec<Posture>, luck: &mut Luck) -> Vec<Posture> {
    for _ in 0..250 {
        if way.len() < 3 {
            break;
        }
        // Between any two points on it, also in the middle of a stretch.
        let (a, b) = (luck.between(0.0, way.len() as f64 - 1.0), luck.between(0.0, way.len() as f64 - 1.0));
        let (a, b) = (a.min(b), a.max(b));
        let (i, k) = (a as usize, b as usize);
        if i == k {
            continue;
        }
        let point = |x: f64| between(&way[x as usize], &way[(x as usize + 1).min(way.len() - 1)], x.fract());
        let (from, to) = (point(a), point(b));
        if is_free(arm, wish, &from, &to) {
            let mut new = way[..=i].to_vec();
            new.extend([from, to]);
            new.extend_from_slice(&way[k + 1..]);
            new.dedup_by(|a, b| apart(arm, a, b) < 1e-9);
            way = new;
        }
    }
    way
}

// ---- How fast ----

/// The way at an even speed, softened. Softening cuts the corners a little: if that hits something, it goes slower.
fn timed(arm: &Arm, wish: &Wish, way: &[Posture], near: bool) -> Way {
    let mut speed = wish.speed;
    for _ in 0..3 {
        let soft = softened(arm, way, speed, if near { wish.slower } else { &[] }, wish.is_tied);
        let clear = if near { wish.near } else { Clear { robot: wish.free.robot * 0.6, held: wish.free.held * 0.6 } };
        // Near its work every room is another: it was looked at when it was followed.
        let is_clear = |posture: &Posture| clash(arm, posture, &wish.rooms[0], wish.held, clear).is_none();
        if near || soft.postures.windows(2).all(|two| is_clear(&between(&two[0], &two[1], 0.5)) && is_clear(&two[1])) {
            return soft;
        }
        speed *= 0.65;
    }
    // Or it stops at every corner, and cuts none.
    let mut stops = Way { every_s: EVERY_S, postures: vec![way[0]] };
    for two in way.windows(2) {
        stops.postures.extend(softened(arm, two, wish.speed, &[], true).postures.into_iter().skip(1));
    }
    stops
}

/// `keeps_to_it`: begins and ends softly, but goes round no corner on the way: a hand that holds a door cannot leave its arc.
fn softened(arm: &Arm, way: &[Posture], speed: f64, slower: &[f64], keeps_to_it: bool) -> Way {
    let mut times = vec![0.0];
    for (n, two) in way.windows(2).enumerate() {
        let hand = |posture: &Posture| arm.hand_of(&arm.parts(posture)).0;
        let takes = apart(arm, &two[0], &two[1]).max((hand(&two[1]) - hand(&two[0])).len() / HAND_M_S);
        times.push(times[times.len() - 1] + takes / (speed * slower.get(n + 1).unwrap_or(&1.0)));
    }
    let whole = times[times.len() - 1];
    let even = |t: f64| {
        let k = times.partition_point(|at| *at <= t).clamp(1, way.len().max(2) - 1);
        if way.len() < 2 { way[0] } else { between(&way[k - 1], &way[k], ((t - times[k - 1]) / (times[k] - times[k - 1]).max(1e-9)).clamp(0.0, 1.0)) }
    };
    // Twice the average over a while: first of where it is, then of that.
    const FINE: usize = 5;
    let dt = EVERY_S / FINE as f64;
    let count = |s: f64| (s / dt).round() as usize;
    let mut fine: Vec<Posture> = if keeps_to_it {
        let mut times: Vec<f64> = (0..=count(whole) + 1).map(|k| (k as f64 * dt).min(whole)).collect();
        for soft in SOFT_S {
            let wide = count(soft) as isize;
            let at = |k: isize| times[k.clamp(0, times.len() as isize - 1) as usize];
            times = (0..times.len() as isize + wide).map(|k| (0..=wide).map(|j| at(k - j)).sum::<f64>() / (wide + 1) as f64).collect();
        }
        times.into_iter().map(even).collect()
    } else {
        (0..=count(whole) + 1).map(|k| even(k as f64 * dt)).collect()
    };
    for soft in if keeps_to_it { &[CORNER_S][..] } else { &SOFT_S[..] } {
        let wide = count(*soft);
        let at = |k: isize| fine[k.clamp(0, fine.len() as isize - 1) as usize];
        fine = (0..fine.len() + wide).map(|k| average((0..wide + 1).map(|j| at(k as isize - j as isize)))).collect();
    }
    let mut postures: Vec<Posture> = fine.iter().step_by(FINE).copied().collect();
    postures.push(way[way.len() - 1]);
    Way { every_s: EVERY_S, postures }
}

impl Way {
    pub fn seconds(&self) -> f64 {
        self.every_s * (self.postures.len() - 1) as f64
    }

    /// And then another, that begins where this ends.
    pub fn then(self, next: Self) -> Self {
        let every_s = self.every_s.min(next.every_s);
        let count = |way: &Self| (way.seconds() / every_s).ceil() as usize;
        let pieces = |way: &Self| (0..=count(way)).map(|k| way.at(k as f64 * every_s).0).collect::<Vec<_>>();
        Self { every_s, postures: [pieces(&self), pieces(&next)].concat() }
    }

    /// The posture at a time, and how fast it changes there (a second).
    pub fn at(&self, t: f64) -> (Posture, Posture) {
        let last = self.postures.len() - 1;
        let k = ((t / self.every_s).max(0.0) as usize).min(last);
        let posture = between(&self.postures[k], &self.postures[(k + 1).min(last)], (t / self.every_s - k as f64).clamp(0.0, 1.0));
        // Smooth: the middle of the speeds on both sides.
        let speed = |k: usize| each(&self.postures[k.min(last)], &self.postures[(k + 1).min(last)], |a, b| (b - a) / self.every_s);
        let share = (t / self.every_s - k as f64).clamp(0.0, 1.0);
        let (before, now, after) = (speed(k.saturating_sub(1)), speed(k), speed(k + 1));
        let fast = if share < 0.5 { between(&before, &now, share + 0.5) } else { between(&now, &after, share - 0.5) };
        (posture, fast)
    }
}

/// How long it takes from one posture to another at full speed (s), all that moves counted.
pub fn apart(arm: &Arm, a: &Posture, b: &Posture) -> f64 {
    let body: f64 = a.body.iter().zip(&b.body).map(|(a, b)| ((a - b) / BODY_M_S).powi(2)).sum();
    let joints: f64 = arm.joints.iter().enumerate().map(|(k, joint)| ((a.joints[k] - b.joints[k]) / joint.speed).powi(2)).sum();
    (body + joints).sqrt()
}

fn between(a: &Posture, b: &Posture, share: f64) -> Posture {
    each(a, b, |a, b| a + (b - a) * share)
}

fn each(a: &Posture, b: &Posture, of: impl Fn(f64, f64) -> f64) -> Posture {
    Posture { body: std::array::from_fn(|k| of(a.body[k], b.body[k])), joints: std::array::from_fn(|k| of(a.joints[k], b.joints[k])) }
}

fn average(postures: impl ExactSizeIterator<Item = Posture>) -> Posture {
    let share = 1.0 / postures.len() as f64;
    let none = Posture { body: [0.0; 3], joints: [0.0; JOINTS] };
    postures.fold(none, |sum, posture| each(&sum, &posture, |sum, x| sum + x * share))
}

/// Chance that is the same every time.
struct Luck(u64);

impl Luck {
    fn between(&mut self, least: f64, most: f64) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        least + (most - least) * (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
}
