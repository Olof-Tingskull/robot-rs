//! Everything that reads a saved run. It gets the run's folder and nothing else: no world, no physics, no robot.
//!
//! - `benchmarks`: put a tag on a run
//! - `story`: tells a run in words and numbers, to see why it went as it did

pub mod benchmarks;
pub mod story;

use std::fs;
use std::path::Path;

use serde::Deserialize;
use serde_json::Value;
use sim_rs::{Quat, Vec3};

/// A run as it was saved (by `record`).
pub struct Saved {
    pub task: Option<Task>,
    pub bodies: Vec<Body>,
    pub pictures: Vec<Picture>,
}

#[derive(Deserialize)]
pub struct Task {
    pub take: String,
    pub r#move: [f64; 3],
}

#[derive(Deserialize)]
struct About {
    task: Option<Task>,
}

#[derive(Deserialize)]
struct Run {
    bodies: Vec<Body>,
    pictures: Vec<Picture>,
}

#[derive(Deserialize)]
pub struct Body {
    pub name: String,
    pub shape: String,
    pub size: [f64; 3],
}

#[derive(Deserialize)]
pub struct Picture {
    pub t: f64,
    /// Every body's place, then its turn.
    pub bodies: Vec<[f64; 7]>,
    pub touches: Vec<Touch>,
    pub notes: Vec<Value>,
}

#[derive(Deserialize)]
pub struct Touch {
    pub on: usize,
    pub by: usize,
    pub force: [f64; 3],
}

impl Saved {
    pub fn load(run_folder: &Path) -> Result<Self, String> {
        let about: About = read(&run_folder.join("about.json"))?;
        let run: Run = read(&run_folder.join("run.json"))?;
        Ok(Self { task: about.task, bodies: run.bodies, pictures: run.pictures })
    }

    pub fn body(&self, name: &str) -> Option<usize> {
        self.bodies.iter().position(|b| b.name == name)
    }
}

impl Picture {
    pub fn place(&self, body: usize) -> Vec3 {
        let [x, y, z, ..] = self.bodies[body];
        Vec3::new(x, y, z)
    }

    pub fn turn(&self, body: usize) -> Quat {
        let [.., w, x, y, z] = self.bodies[body];
        Quat { w, x, y, z }.normalized()
    }

    /// What the robot says it is doing.
    pub fn doing(&self) -> &str {
        self.notes.iter().find_map(|note| note["doing"].as_str()).unwrap_or("")
    }

    /// How hard one body presses on another (N).
    pub fn press_n(&self, a: usize, b: usize) -> f64 {
        let between = self.touches.iter().filter(|t| (t.on, t.by) == (a, b) || (t.on, t.by) == (b, a));
        between.map(|t| Vec3::new(t.force[0], t.force[1], t.force[2]).len()).sum()
    }
}

fn read<T: serde::de::DeserializeOwned>(file: &Path) -> Result<T, String> {
    let text = fs::read_to_string(file).map_err(|e| format!("{}: {e}", file.display()))?;
    serde_json::from_str(&text).map_err(|e| format!("{}: {e}", file.display()))
}
