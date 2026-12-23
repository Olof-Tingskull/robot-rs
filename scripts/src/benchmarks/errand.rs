//! How well an errand was done: whether everything stands where it was to, and whether anything else shows that somebody was there.
//!
//! What is to be done is said in `errand.md`, for whoever steers.

use std::collections::BTreeSet;

use math::{Quat, Vec3};
use serde::Deserialize;
use serde_json::json;

use super::{Benchmark, Level, Verdict};
use crate::{Body, Picture, Saved};

pub const BENCHMARK: Benchmark = Benchmark {
    name: "errand",
    goal: include_str!("errand.md"),
    levels: &[
        Level { tag: "clean", settle: Some("only clean") },
        Level { tag: "bumped", settle: Some("it may run into things") },
        Level { tag: "untidy", settle: Some("other things may be moved") },
        Level { tag: "unfinished", settle: None },
    ],
};

/// What the limits mean is said in `errand.toml`, beside this file.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Limits {
    upright_deg: f64,
    still_mm: f64,
    shut_deg: f64,
    shut_mm: f64,
    under_mm: f64,
    moved_mm: f64,
    fallen_deg: f64,
    touch_n: f64,
    knock_m_s: f64,
    press_n: f64,
}

pub fn judge(run: &Saved) -> Result<Option<Verdict>, String> {
    let limits: Limits = toml::from_str(include_str!("errand.toml")).map_err(|e| format!("errand.toml: {e}"))?;
    let (Some(errand), Some(first), Some(last)) = (&run.errand, run.pictures.first(), run.pictures.last()) else { return Ok(None) };
    if run.pictures.iter().all(|p| p.doing().is_empty()) {
        return Ok(None); // no robot ran
    }
    let body = |name: &str| run.body(name).ok_or(format!("there is no '{name}' in the run"));
    let plain = |name: &str| name.replace(['_', '/'], " ");

    // ---- What was to be done ----
    let mut undone = Vec::new();
    for (thing, place) in &errand.put {
        let (id, on) = (body(thing)?, body(place)?);
        let ends = |body: &Body, at: Vec3, turn: Quat| (at.z - tall(body, turn), at.z + tall(body, turn));
        let (at, under) = (last.place(id), last.place(on));
        let bottom = ends(&run.bodies[id], at, last.turn(id)).0;
        let is_place = run.bodies[on].is == "place";
        let (low, high) = ends(&run.bodies[on], under, last.turn(on));
        let [x, y, _] = run.bodies[on].size;
        let is_there = (at.x - under.x).abs() < x && (at.y - under.y).abs() < y;
        let stands = 1000.0 * (bottom - if is_place { low } else { high }).abs() < limits.under_mm;
        let upright = degrees(last.turn(id).rotate(Vec3::Z), first.turn(id).rotate(Vec3::Z)) < limits.upright_deg;
        let still = run.pictures.iter().filter(|p| p.t > last.t - 0.3).all(|p| 1000.0 * (p.place(id) - at).len() < limits.still_mm);
        let wrong = match () {
            _ if !is_there => "is not in its place",
            _ if !upright => "has fallen",
            _ if !stands => "does not stand in its place",
            _ if !still => "is still moving",
            _ => continue,
        };
        undone.push(format!("the {} {wrong}", plain(thing)));
    }
    for door in &errand.shut {
        let id = body(door)?;
        let open_deg = degrees(last.turn(id).rotate(Vec3::X), first.turn(id).rotate(Vec3::X)).max(degrees(last.turn(id).rotate(Vec3::Z), first.turn(id).rotate(Vec3::Z)));
        let out_mm = 1000.0 * (last.place(id) - first.place(id)).len();
        if open_deg > limits.shut_deg || open_deg < 0.1 && out_mm > limits.shut_mm {
            undone.push(format!("the {} is open", plain(door)));
        }
    }

    // ---- Everything else ----
    let about = |name: &str| errand.put.iter().any(|(thing, _)| name == thing) || errand.shut.iter().any(|door| name.split('/').next() == Some(door));
    let mut moved = Vec::new();
    for (id, other) in run.bodies.iter().enumerate().filter(|(_, other)| other.is == "loose" && !other.name.contains('/') && !about(&other.name)) {
        let mm = 1000.0 * run.pictures.iter().map(|p| (p.place(id) - first.place(id)).len()).fold(0.0, f64::max);
        let fell = degrees(last.turn(id).rotate(Vec3::Z), first.turn(id).rotate(Vec3::Z)) > limits.fallen_deg;
        if mm > limits.moved_mm || fell {
            moved.push(format!("the {} {}", plain(&other.name), if fell { "fell".into() } else { format!("was moved {mm:.0} mm") }));
        }
    }
    let mut bumps = BTreeSet::new();
    for touch in run.pictures.iter().flat_map(|p| &p.touches) {
        let n = Vec3::new(touch.force[0], touch.force[1], touch.force[2]).len();
        for (one, other) in [(touch.on, touch.by), (touch.by, touch.on)].map(|(a, b)| (&run.bodies[a], &run.bodies[b])) {
            if one.is == "robot" && other.is != "robot" && n > limits.touch_n && !(one.name == "hand" && about(&other.name)) {
                bumps.insert(format!("its {} ran into the {}", plain(&one.name), plain(&other.name)));
            }
        }
    }
    // What it carries: how fast it was when it met something, and how hard it was pressed against it. The force of the blow itself says
    // little: it is over before the next picture, and as hard as the engine's things are stiff.
    let (mut fastest, mut hardest) = (0.0_f64, 0.0_f64);
    let press = |p: &Picture, one: usize, other: usize| {
        let both = p.touches.iter().filter(|t| (t.on, t.by) == (one, other) || (t.on, t.by) == (other, one));
        both.map(|t| Vec3::new(t.force[0], t.force[1], t.force[2]).len()).sum::<f64>()
    };
    for three in run.pictures.windows(3) {
        let [before, last, now] = three else { continue };
        let pairs: BTreeSet<(usize, usize)> = now.touches.iter().flat_map(|t| [(t.on, t.by), (t.by, t.on)]).collect();
        for (one, other) in pairs {
            let (thing, against) = (&run.bodies[one], &run.bodies[other]);
            if thing.is != "loose" || !about(&thing.name) || against.is == "robot" {
                continue;
            }
            let (was, is) = (press(last, one, other), press(now, one, other));
            let speed = if was > 0.0 { 0.0 } else { (last.place(one) - before.place(one)).len() / (last.t - before.t).max(1e-9) };
            (fastest, hardest) = (fastest.max(speed), hardest.max(was.min(is)));
            if speed > limits.knock_m_s {
                bumps.insert(format!("the {} was knocked against the {}", plain(&thing.name), plain(&against.name)));
            }
            if was.min(is) > limits.press_n {
                bumps.insert(format!("the {} was pressed against the {}", plain(&thing.name), plain(&against.name)));
            }
        }
    }

    let tag = match () {
        _ if !undone.is_empty() => "unfinished",
        _ if !moved.is_empty() => "untidy",
        _ if !bumps.is_empty() => "bumped",
        _ => "clean",
    };
    let lean = |id: usize| run.pictures.iter().map(|p: &Picture| degrees(p.turn(id).rotate(Vec3::Z), Vec3::Z)).fold(0.0, f64::max);
    Ok(Some(Verdict {
        tag: tag.into(),
        why: undone.into_iter().chain(moved).chain(bumps).collect(),
        measured: json!({ "seconds": last.t.round(), "fastest_knock_m_s": (fastest * 100.0).round() / 100.0, "hardest_press_n": hardest.round(), "box_leant_deg": run.body("body").map(|id| (lean(id) * 100.0).round() / 100.0) }),
    }))
}

/// Half of how high a body is, as it is turned.
fn tall(body: &Body, turn: Quat) -> f64 {
    let [x, y, z] = body.size;
    let up = turn.conj().rotate(Vec3::Z);
    match body.shape.as_str() {
        "box" => (up.x * x).abs() + (up.y * y).abs() + (up.z * z).abs(),
        _ => x * up.x.hypot(up.y) + z * up.z.abs(),
    }
}

fn degrees(a: Vec3, b: Vec3) -> f64 {
    a.dot(b).clamp(-1.0, 1.0).acos().to_degrees()
}
