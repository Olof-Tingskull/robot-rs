//! Runs a runner to the end, writes down what happens, and saves it all as a run:
//!
//! ```text
//! data/<scene>/<when>_<systems>/
//!   about.json      what ran, when, with which version of each system
//!   run.json.gz     what happened, picture by picture, packed
//!   scene.toml, systems.toml, parts/      copies of the files it was set up from
//!   benchmarks/     what each benchmark said of it, put there afterwards
//! ```

use std::collections::BTreeMap;
use std::fs;
use std::io::{Read, Seek, Write};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::Instant;

use serde_json::{Value, json};
use sim_rs::{BodyKind, Shape, Vec3, World};

use crate::systems::Version;
use crate::{Runner, Scene, Systems, setup};

pub const PICTURES_PER_SECOND: f64 = 60.0;

/// Runs to the end. A picture is where everything is, what touches what, and what each system noted.
pub fn run(runner: &mut Runner) -> Vec<Value> {
    let every = (1.0 / PICTURES_PER_SECOND / runner.dt).round().max(1.0) as usize;
    let steps = if runner.systems.is_empty() { 0 } else { runner.steps };
    let mut pictures = vec![picture(runner, 0)];
    for step in 1..=steps {
        runner.step();
        if step % every == 0 || step == steps {
            pictures.push(picture(runner, step));
        }
    }
    pictures
}

/// Runs, and saves the run under `data`. Returns the run's folder.
pub fn run_and_save(scene: &Scene, systems: &Systems, data: &Path) -> Result<PathBuf, String> {
    let mut runner = Runner::new(scene, systems)?;
    let clock = Instant::now();
    let pictures = run(&mut runner);
    save(&runner, scene, systems, &pictures, None, clock.elapsed().as_secs_f64(), data)
}

/// Saves what happened as a run under `data`. Returns the run's folder.
pub fn save(
    runner: &Runner,
    scene: &Scene,
    systems: &Systems,
    pictures: &[Value],
    functions: Option<Version>,
    took_s: f64,
    data: &Path,
) -> Result<PathBuf, String> {
    let bodies = describe_bodies(runner)?;
    let joints: Vec<&String> = runner.state.parts.iter().flat_map(|p| &p.model.joint_names).collect();
    let about = json!({
        "systems": stem(systems),
        "settings": crate::settings::settings(&systems.name)?,
        "run": systems.run,
        "brain": systems.brain,
        "when": says("date", &["+%Y-%m-%d %H:%M:%S"]),
        "code": code_version(),
        "versions": versions(runner, systems, functions, data)?,
        "task": scene.task.as_ref().map(|t| json!({ "take": t.take, "from": t.from, "move": t.r#move, "opens": t.opens })),
        "errand": scene.errand,
        "seconds": pictures.last().map(|p| p["t"].clone()),
        "motors": runner.systems.iter().find_map(|system| system.told(&runner.state)),
        "took_s": number(took_s),
    });
    let folder = new_folder(&data.join(&scene.name), &stem(systems))?;
    write(&folder.join(scripts::RUN), scripts::pack(json!({ "bodies": bodies, "joints": joints, "pictures": pictures }).to_string().as_bytes()))?;
    copy(&scene.file, &folder.join("scene.toml"))?;
    copy(&systems.file, &folder.join("systems.toml"))?;
    for part in runner.state.parts.iter().map(|p| &p.file) {
        copy(part, &folder.join("parts").join(part.file_name().ok_or("a part has no file name")?))?;
    }
    // Last, so that a run that is listed is whole.
    write(&folder.join("about.json"), about.to_string())?;
    Ok(folder)
}

pub fn picture(runner: &Runner, step: usize) -> Value {
    let world = &runner.state.world;
    let mut touches = Vec::new();
    for body in 0..world.bodies.len() {
        // Every touch is seen from both bodies: keep one of the two.
        for c in world.contacts_on(body, runner.dt).filter(|c| c.other < body && c.normal_n > 0.0) {
            touches.push(json!({ "on": body, "by": c.other, "at": vector(c.point), "force": vector(c.force()) }));
        }
    }
    let places: Vec<Value> =
        (0..world.bodies.len()).map(|id| if stands_still(runner, id) { Value::Null } else { place(world, id) }).collect();
    let joints: Vec<f64> = (0..world.joints.len()).map(|j| number(world.joint_state(j).position)).collect();
    let notes: Vec<Value> = runner.systems.iter().filter_map(|s| s.note()).collect();
    json!({ "t": number(step as f64 * runner.dt), "bodies": places, "joints": joints, "touches": touches, "notes": notes })
}

/// Where a body is, and how it is turned.
fn place(world: &World, id: usize) -> Value {
    let b = &world.bodies[id];
    let at = if let Shape::Plane { normal, offset } = b.shape { normal * offset } else { b.pos };
    let ([x, y, z], q) = (vector(at), b.quat);
    json!([x, y, z, number(q.w), number(q.x), number(q.y), number(q.z)])
}

/// Never moves, so its place is said once, in what is told of the bodies (`at`).
fn stands_still(runner: &Runner, id: usize) -> bool {
    let bodies = &runner.state.world.bodies;
    let whole = bodies[id].part_of.map_or(id, |(whole, ..)| whole);
    bodies[whole].is_static && !runner.state.parts.iter().any(|part| part.is_robot && part.model.body_ids.contains(&whole))
}

/// Every body's name, shape, size (half its measures) and colour, in the order of their numbers; and what it is: "still" (a table),
/// "loose" (a thing), a part of the robot, or only a "place" (somewhere to put things: not to be seen).
pub fn describe_bodies(runner: &Runner) -> Result<Vec<Value>, String> {
    let mut out = vec![Value::Null; runner.state.world.bodies.len()];
    for (n, part) in runner.state.parts.iter().enumerate() {
        for body in &setup::load_part(&part.file, part.loose)?.bodies {
            let id = runner.state.bodies[&body.name];
            let is = match body.kind {
                _ if part.is_robot => "robot",
                BodyKind::Static if body.mask == 0 => "place",
                BodyKind::Dynamic => "loose",
                _ if body.part_of.is_some() => "loose",
                _ => "still",
            };
            let (shape, size) = match runner.state.world.shape(id) {
                Shape::Point => ("point", Vec3::ZERO),
                Shape::Plane { .. } => ("plane", Vec3::ZERO),
                Shape::Box { half } => ("box", half),
                Shape::Sphere { radius } => ("ball", Vec3::new(radius, radius, radius)),
                Shape::Ellipsoid { radii } => ("ball", radii),
                Shape::Cylinder { radius, half_height } => ("cylinder", Vec3::new(radius, radius, half_height)),
                Shape::Capsule { radius, half_height } => ("capsule", Vec3::new(radius, radius, half_height)),
            };
            out[id] = json!({ "name": body.name, "shape": shape, "size": vector(size), "color": body.color, "is": is });
            if n == 0 {
                out[id]["room"] = json!(true); // the kitchen, which is round every scene
            }
            if stands_still(runner, id) {
                out[id]["at"] = place(&runner.state.world, id);
            }
        }
    }
    // What a body of the robot hangs in: each rope's hook in the room, and where on the body it is fastened.
    let world = &runner.state.world;
    for part in runner.state.parts.iter().filter(|_| runner.state.arm.is_some()).filter(|part| part.is_robot) {
        for rope in part.model.cable_ids.iter().map(|id| &world.cables[*id]) {
            let hook = world.bodies[rope.a].pos + rope.local_a;
            match &mut out[rope.b]["ropes"] {
                Value::Array(ropes) => ropes.push(json!([vector(hook), vector(rope.local_b)])),
                none => *none = json!([[vector(hook), vector(rope.local_b)]]),
            }
        }
    }
    Ok(out)
}

/// A number short enough to save: to a hundredth of a millimetre, a newton, a radian.
pub fn number(x: f64) -> f64 {
    (x * 1e5).round() / 1e5
}

pub fn vector(v: Vec3) -> [f64; 3] {
    [number(v.x), number(v.y), number(v.z)]
}

/// Every system that ran, in the words the page shows, and its version: 1, 2, 3 ...
///
/// `data/versions.json` keeps a fingerprint of every version there has been, in order: a version is its place in that
/// list. The same files always give the same number, also when a change is taken back.
fn versions(runner: &Runner, systems: &Systems, functions: Option<Version>, data: &Path) -> Result<BTreeMap<String, usize>, String> {
    let mut ran: Vec<Version> = runner.systems.iter().map(|system| system.version()).chain(functions).collect();
    if let (Some(hardware), true) = (&systems.hardware, systems.brain.is_some()) {
        // The built-in brain moves the hand itself.
        ran.push(Version { name: format!("robot {}", setup::stem(hardware)), made_of: setup::text(&setup::part_file(hardware))? });
    }

    let file = data.join("versions.json");
    let wrong = |e: std::io::Error| format!("{}: {e}", file.display());
    fs::create_dir_all(data).map_err(wrong)?;
    let mut book = fs::OpenOptions::new().read(true).write(true).create(true).truncate(false).open(&file).map_err(wrong)?;
    book.lock().map_err(wrong)?; // several runs may be saved at once
    let mut text = String::new();
    book.read_to_string(&mut text).map_err(wrong)?;
    let mut known: BTreeMap<String, Vec<String>> = match text.as_str() {
        "" => BTreeMap::new(),
        text => serde_json::from_str(text).map_err(|e| format!("{}: {e}", file.display()))?,
    };
    let versions = ran.into_iter().map(|Version { name, made_of }| (name.clone(), place_in(known.entry(name).or_default(), fingerprint(&made_of))));
    let versions = versions.collect();
    book.rewind().map_err(wrong)?;
    book.write_all(json!(known).to_string().as_bytes()).map_err(wrong)?; // it only ever grows
    Ok(versions)
}

/// Which in the list it is, counted from 1. Something new is put last.
fn place_in(list: &mut Vec<String>, print: String) -> usize {
    let at = list.iter().position(|known| *known == print).unwrap_or(list.len());
    if at == list.len() {
        list.push(print);
    }
    at + 1
}

/// A short number that is another for another text (FNV-1a), the same on every computer.
fn fingerprint(text: &str) -> String {
    let hash = text.bytes().fold(0xcbf29ce484222325, |hash: u64, byte| (hash ^ byte as u64).wrapping_mul(0x100000001b3));
    format!("{hash:016x}")
}

/// The saved version of the code this ran with, and whether something was changed since.
fn code_version() -> String {
    let folder = setup::runner_folder().to_string_lossy();
    says("git", &["-C", &folder, "describe", "--always", "--dirty=+changes"])
}

/// What a command answers, or nothing if it fails.
fn says(command: &str, args: &[&str]) -> String {
    match Command::new(command).args(args).output() {
        Ok(out) if out.status.success() => String::from_utf8_lossy(&out.stdout).trim().to_string(),
        _ => String::new(),
    }
}

/// A new folder named by the time. Two runs in the same second get a number after it.
fn new_folder(scene: &Path, systems: &str) -> Result<PathBuf, String> {
    fs::create_dir_all(scene).map_err(|e| format!("{}: {e}", scene.display()))?;
    let name = format!("{}_{systems}", says("date", &["+%Y-%m-%d_%H-%M-%S"]));
    for n in 1..1000 {
        let folder = scene.join(if n == 1 { name.clone() } else { format!("{name}_{n}") });
        if fs::create_dir(&folder).is_ok() {
            fs::create_dir(folder.join("parts")).map_err(|e| e.to_string())?;
            return Ok(folder);
        }
    }
    Err(format!("could not make a folder in {}", scene.display()))
}

pub fn stem(systems: &Systems) -> String {
    systems.name.clone()
}

fn write(file: &Path, text: impl AsRef<[u8]>) -> Result<(), String> {
    fs::write(file, text).map_err(|e| format!("{}: {e}", file.display()))
}

fn copy(from: &Path, to: &Path) -> Result<(), String> {
    fs::copy(from, to).map(|_| ()).map_err(|e| format!("{}: {e}", from.display()))
}
