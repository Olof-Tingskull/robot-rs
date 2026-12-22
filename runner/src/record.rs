//! Runs a runner to the end, writes down what happens, and saves it all as a run:
//!
//! ```text
//! data/<scene>/<when>_<systems>/
//!   about.json      what ran, when, with which version of the code
//!   run.json        what happened, picture by picture
//!   scene.toml, systems.toml, parts/      copies of the files it was set up from
//!   benchmarks/     what each benchmark said of it, put there afterwards
//! ```

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::Instant;

use serde_json::{Value, json};
use sim_rs::{Shape, Vec3};

use crate::{Runner, Scene, Systems, setup};

const PICTURES_PER_SECOND: f64 = 60.0;

/// The folder all runs are kept in. Not in version control.
pub fn data_folder() -> PathBuf {
    setup::runner_folder().with_file_name("data")
}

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
    let bodies = describe_bodies(&runner, scene)?;
    let joints: Vec<&String> = runner.parts.iter().flat_map(|p| &p.model.joint_names).collect();
    let joints = json!(joints);
    let clock = Instant::now();
    let pictures = run(&mut runner);

    let about = json!({
        "systems": stem(&systems.file),
        "run": systems.run,
        "brain": systems.brain,
        "when": says("date", &["+%Y-%m-%d %H:%M:%S"]),
        "code": code_version(),
        "task": scene.task.as_ref().map(|t| json!({ "take": t.take, "move": t.r#move })),
        "seconds": pictures.last().map(|p| p["t"].clone()),
        "took_s": number(clock.elapsed().as_secs_f64()),
    });
    let folder = new_folder(&data.join(&scene.name), &stem(&systems.file))?;
    write(&folder.join("run.json"), json!({ "bodies": bodies, "joints": joints, "pictures": pictures }).to_string())?;
    copy(&scene.file, &folder.join("scene.toml"))?;
    copy(&systems.file, &folder.join("systems.toml"))?;
    for add in &scene.add {
        let part = add.file();
        copy(&part, &folder.join("parts").join(part.file_name().ok_or("a part has no file name")?))?;
    }
    // Last, so that a run that is listed is whole.
    write(&folder.join("about.json"), about.to_string())?;
    Ok(folder)
}

fn picture(runner: &Runner, step: usize) -> Value {
    let world = &runner.world;
    let mut touches = Vec::new();
    for body in 0..world.bodies.len() {
        // Every touch is seen from both bodies: keep one of the two.
        for c in world.contacts_on(body, runner.dt).filter(|c| c.other < body && c.normal_n > 0.0) {
            touches.push(json!({ "on": body, "by": c.other, "at": vector(c.point), "force": vector(c.force()) }));
        }
    }
    let places: Vec<Value> = world
        .bodies
        .iter()
        .map(|b| {
            let ([x, y, z], q) = (vector(b.pos), b.quat);
            json!([x, y, z, number(q.w), number(q.x), number(q.y), number(q.z)])
        })
        .collect();
    let joints: Vec<f64> = (0..world.joints.len()).map(|j| number(world.joint_state(j).position)).collect();
    let notes: Vec<Value> = runner.systems.iter().filter_map(|s| s.note()).collect();
    json!({ "t": number(step as f64 * runner.dt), "bodies": places, "joints": joints, "touches": touches, "notes": notes })
}

/// Every body's name, shape, size (half its measures) and colour, in the order of their numbers.
fn describe_bodies(runner: &Runner, scene: &Scene) -> Result<Vec<Value>, String> {
    let mut out = vec![Value::Null; runner.world.bodies.len()];
    for add in &scene.add {
        for body in &setup::load_part(&add.file())?.bodies {
            let id = runner.bodies[&body.name];
            let (shape, size) = match runner.world.shape(id) {
                Shape::Point => ("point", Vec3::ZERO),
                Shape::Plane { .. } => ("plane", Vec3::ZERO),
                Shape::Box { half } => ("box", half),
                Shape::Sphere { radius } => ("ball", Vec3::new(radius, radius, radius)),
                Shape::Ellipsoid { radii } => ("ball", radii),
                Shape::Cylinder { radius, half_height } => ("cylinder", Vec3::new(radius, radius, half_height)),
                Shape::Capsule { radius, half_height } => ("capsule", Vec3::new(radius, radius, half_height)),
            };
            out[id] = json!({ "name": body.name, "shape": shape, "size": vector(size), "color": body.color });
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

fn stem(file: &Path) -> String {
    file.file_stem().unwrap_or_default().to_string_lossy().into_owned()
}

fn write(file: &Path, text: String) -> Result<(), String> {
    fs::write(file, text).map_err(|e| format!("{}: {e}", file.display()))
}

fn copy(from: &Path, to: &Path) -> Result<(), String> {
    fs::copy(from, to).map(|_| ()).map_err(|e| format!("{}: {e}", from.display()))
}

/// Every saved run's folder, in all scenes.
pub fn saved_runs(data: &Path) -> Vec<PathBuf> {
    let Ok(entries) = fs::read_dir(data) else { return Vec::new() };
    let mut runs = Vec::new();
    for folder in entries.flatten().map(|entry| entry.path()).filter(|path| path.is_dir()) {
        if folder.join("about.json").exists() {
            runs.push(folder);
        } else {
            runs.extend(saved_runs(&folder));
        }
    }
    runs.sort();
    runs
}
