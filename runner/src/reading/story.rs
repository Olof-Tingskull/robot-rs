//! A run told in words and numbers: what the robot does, when, and how things stand each time that changes.

use std::fmt::Write;

use super::{Picture, Saved};

/// One line each time the robot begins something new, and `per_second` lines a second between them.
pub fn tell(run: &Saved, per_second: f64) -> String {
    let Some(thing) = run.task.as_ref().and_then(|task| run.body(&task.take)) else {
        return "nothing is taken in this run\n".into();
    };
    let start = run.pictures[0].place(thing);
    let mut out = format!("{:>5}  {:<9} {:>7} {:>7}  what presses on {} (N)\n", "s", "doing", "up mm", "off mm", run.bodies[thing].name);
    let (mut doing, mut next) = ("", 0.0);
    for picture in &run.pictures {
        if picture.doing() == doing && picture.t < next {
            continue;
        }
        (doing, next) = (picture.doing(), picture.t + 1.0 / per_second);
        let moved = picture.place(thing) - start;
        let (up, aside) = (1000.0 * moved.z, 1000.0 * moved.x.hypot(moved.y));
        let _ = writeln!(out, "{:5.2}  {doing:<9} {up:7.1} {aside:7.1}  {}", picture.t, pressing(run, picture, thing));
    }
    out
}

fn pressing(run: &Saved, picture: &Picture, thing: usize) -> String {
    let mut words = Vec::new();
    for (part, body) in run.bodies.iter().enumerate() {
        let n = picture.press_n(part, thing);
        if n > 0.05 {
            words.push(format!("{} {n:.1}", body.name));
        }
    }
    words.join(", ")
}
