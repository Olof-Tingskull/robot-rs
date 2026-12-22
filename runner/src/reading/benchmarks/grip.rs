//! How well a thing was taken, moved and put down.
//!
//! The tags, best first: clean, tilted, slipped, misplaced, dropped, gripped, no grip.

use std::fs;

use serde::Deserialize;
use serde_json::json;
use sim_rs::Vec3;

use super::Verdict;
use crate::reading::{Body, Picture, Saved};
use crate::record::number;
use crate::setup;

/// What the limits mean is said in `runner/benchmarks/grip.toml`.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Limits {
    min_lift_mm: f64,
    max_push_mm: f64,
    max_slip_mm: f64,
    max_carry_tilt_deg: f64,
    max_end_tilt_deg: f64,
    max_off_mm: f64,
    min_pad: f64,
    dropped_off_mm: f64,
    fallen_deg: f64,
    press_n: f64,
    push_until_s: f64,
    pads_from_s: f64,
    still_mm: f64,
}

pub fn judge(run: &Saved) -> Result<Option<Verdict>, String> {
    let file = setup::runner_folder().join("benchmarks/grip.toml");
    let text = fs::read_to_string(&file).map_err(|e| format!("{}: {e}", file.display()))?;
    let limits: Limits = toml::from_str(&text).map_err(|e| format!("{}: {e}", file.display()))?;

    let (Some(task), Some(palm)) = (&run.task, run.body("palm")) else { return Ok(None) };
    let thing = run.body(&task.take).ok_or("the thing to take is not in the run")?;
    let (Some(first), Some(last)) = (run.pictures.first(), run.pictures.last()) else { return Ok(None) };
    if first.doing().is_empty() {
        return Ok(None); // no robot ran
    }

    // ---- What happened ----
    let start = first.place(thing);
    let lift_mm = 1000.0 * most(run.pictures.iter().map(|p| p.place(thing).z - start.z));
    let closes = run.pictures.iter().find(|p| p.doing() == "Close").map_or(last.t, |p| p.t);
    let before = run.pictures.iter().take_while(|p| p.t < closes + limits.push_until_s);
    let push_mm = 1000.0 * most(before.map(|p| flat(p.place(thing) - start)));

    let carried: Vec<&Picture> =
        run.pictures.iter().filter(|p| ["Lift", "Carry", "Lower"].contains(&p.doing())).collect();
    let in_hand = |p: &Picture| p.turn(palm).conj().rotate(p.place(thing) - p.place(palm));
    let slip = |p: &Picture| (in_hand(p) - in_hand(carried[0])).len();
    let slip_mm = 1000.0 * most(carried.iter().map(|p| slip(p)));
    let tilt = |a: &Picture, b: &Picture| tilt_deg(&run.bodies[thing], a.turn(thing), b.turn(thing));
    let carry_tilt_deg = most(carried.iter().map(|p| tilt(carried[0], p)));
    let lost = carried.iter().any(|p| slip(p) > 0.045 && p.place(thing).z - start.z < 0.4 * limits.min_lift_mm / 1000.0);

    let goal = start + Vec3::new(task.r#move[0], task.r#move[1], task.r#move[2]);
    let off_mm = 1000.0 * flat(last.place(thing) - goal);
    let end_tilt_deg = tilt(first, last);
    let resting = run.pictures.iter().filter(|p| p.t >= last.t - 0.3);
    let still = 1000.0 * most(resting.map(|p| (p.place(thing) - last.place(thing)).len())) < limits.still_mm;

    // How squarely the inside (its own x) of the worst thumb or finger that presses faces the thing.
    let pad = |is_thumb: bool| {
        let parts = run.bodies.iter().enumerate().filter(|(_, b)| is_finger(b) && b.name.starts_with("thumb") == is_thumb);
        let mut worst: Option<f64> = None;
        for (part, _) in parts {
            let holding = run.pictures.iter().filter(|p| p.t >= closes + limits.pads_from_s);
            for p in holding.filter(|p| p.press_n(part, thing) > limits.press_n) {
                let towards = (p.place(thing) - p.place(part)).normalized_or(Vec3::X);
                let pad = p.turn(part).rotate(Vec3::X).dot(towards);
                worst = Some(worst.map_or(pad, |w| w.min(pad)));
            }
        }
        worst
    };
    let (thumb_pad, finger_pad) = (pad(true), pad(false));

    // ---- What that is worth ----
    let mut why = Vec::new();
    let mut fault = |is: bool, words: String| {
        if is {
            why.push(words);
        }
        is
    };
    let low = fault(lift_mm < limits.min_lift_mm, format!("lifted only {lift_mm:.0} mm"));
    let dropped = fault(lost, "lost on the way".into()) | (off_mm > limits.dropped_off_mm);
    let misplaced = fault(off_mm > limits.max_off_mm, format!("put down {off_mm:.0} mm off"))
        | fault(end_tilt_deg > limits.fallen_deg, "fell over".into())
        | fault(!still, "still moving at the end".into());
    let slipped = fault(slip_mm > limits.max_slip_mm, format!("slipped {slip_mm:.0} mm in the hand"))
        | fault(push_mm > limits.max_push_mm, format!("pushed {push_mm:.0} mm before the lift"))
        | fault(thumb_pad.is_none(), "the thumb did not press".into())
        | fault(finger_pad.is_none(), "the fingers did not press".into())
        | fault(thumb_pad.is_some_and(|p| p < limits.min_pad), "the thumb pressed with its side".into())
        | fault(finger_pad.is_some_and(|p| p < limits.min_pad), "a finger pressed with its side".into());
    let tilted = fault(carry_tilt_deg > limits.max_carry_tilt_deg, format!("tilted {carry_tilt_deg:.0} degrees in the hand"))
        | fault(end_tilt_deg > limits.max_end_tilt_deg, format!("stands {end_tilt_deg:.0} degrees askew"));

    let tag = match () {
        _ if lift_mm < 10.0 => "no grip",
        _ if low => "gripped",
        _ if dropped => "dropped",
        _ if misplaced => "misplaced",
        _ if slipped => "slipped",
        _ if tilted => "tilted",
        _ => "clean",
    };
    Ok(Some(Verdict {
        tag: tag.into(),
        why,
        measured: json!({
            "lift_mm": number(lift_mm),
            "push_mm": number(push_mm),
            "slip_mm": number(slip_mm),
            "carry_tilt_deg": number(carry_tilt_deg),
            "end_tilt_deg": number(end_tilt_deg),
            "off_mm": number(off_mm),
            "thumb_pad": thumb_pad.map(number),
            "finger_pad": finger_pad.map(number),
        }),
    }))
}

fn is_finger(body: &Body) -> bool {
    ["thumb_", "index_", "middle_", "ring_", "little_"].iter().any(|f| body.name.starts_with(f)) && body.shape == "box"
}

fn most(values: impl Iterator<Item = f64>) -> f64 {
    values.fold(0.0, f64::max)
}

/// The length of the part along the table.
fn flat(v: Vec3) -> f64 {
    v.x.hypot(v.y)
}

/// How far a thing has tipped between two turns. Rolling about its own long axis is not tipping, and a true ball never tips.
fn tilt_deg(thing: &Body, a: sim_rs::Quat, b: sim_rs::Quat) -> f64 {
    let [x, y, z] = thing.size;
    let same = |a: f64, b: f64| (a - b).abs() < 0.00025;
    let axis = match thing.shape.as_str() {
        "ball" if same(x, y) && same(y, z) => return 0.0,
        "ball" if same(y, z) => Vec3::X,
        "ball" if same(x, z) => Vec3::Y,
        _ => Vec3::Z,
    };
    a.rotate(axis).dot(b.rotate(axis)).clamp(-1.0, 1.0).acos().to_degrees()
}
