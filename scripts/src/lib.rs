//! The scripts: everything that reads a saved run. They get the run's folder and nothing else: no world, no physics, no robot.
//!
//! - `benchmarks`: put a tag on a run
//! - `draw`: pictures of moments, from any side; `chart`: curves; `image`: what both draw in
//! - `story`: tells a run in words and numbers, to see why it went as it did

pub mod benchmarks;
pub mod chart;
pub mod draw;
pub mod image;
pub mod story;

use std::fs;
use std::io::{Read, Write};
use std::path::{Path, PathBuf};

use math::{Quat, Vec3};
use serde::Deserialize;
use serde_json::Value;

/// The folder all runs are kept in. Not in version control.
pub fn data_folder() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).with_file_name("data")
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

/// A run as it was saved (by the runner's `record`).
pub struct Saved {
    pub task: Option<Task>,
    pub errand: Option<Errand>,
    pub bodies: Vec<Body>,
    pub pictures: Vec<Picture>,
}

#[derive(Deserialize)]
pub struct Task {
    pub take: String,
    /// Where the hand comes from. Not said in the oldest runs.
    #[serde(default)]
    pub from: String,
    pub r#move: [f64; 3],
    /// Doors that are opened on the way, and so may be moved.
    #[serde(default)]
    pub opens: Vec<String>,
}

#[derive(Deserialize)]
struct About {
    task: Option<Task>,
    errand: Option<Errand>,
}

/// Something done about the house: which thing was to stand where, and what was to be shut.
#[derive(Deserialize)]
pub struct Errand {
    pub put: Vec<(String, String)>,
    pub shut: Vec<String>,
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
    pub color: String,
    /// "still", "loose" or "robot". Not said in the oldest runs.
    #[serde(default)]
    pub is: String,
    /// Where it is, if it never moves.
    at: Option<[f64; 7]>,
    /// What it hangs in: each rope's hook in the room, and where on it the rope is fastened.
    #[serde(default)]
    pub ropes: Vec<([f64; 3], [f64; 3])>,
}

#[derive(Deserialize)]
pub struct Picture {
    pub t: f64,
    /// Every body's place, then its turn. Nothing for those that never move, until `Picture::whole`.
    bodies: Vec<Option<[f64; 7]>>,
    pub touches: Vec<Touch>,
    pub notes: Vec<Value>,
}

#[derive(Deserialize)]
pub struct Touch {
    pub on: usize,
    pub by: usize,
    pub at: [f64; 3],
    pub force: [f64; 3],
}

/// What happened in a run, picture by picture, packed (gzip).
pub const RUN: &str = "run.json.gz";

pub fn pack(body: &[u8]) -> Vec<u8> {
    let mut packed = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::default());
    packed.write_all(body).and_then(|()| packed.finish()).expect("writing to memory cannot fail")
}

/// What happened in a run, unpacked.
pub fn unpacked(run_folder: &Path) -> Result<String, String> {
    let (file, mut text) = (run_folder.join(RUN), String::new());
    let packed = fs::File::open(&file).map_err(|e| format!("{}: {e}", file.display()))?;
    flate2::read::GzDecoder::new(packed).read_to_string(&mut text).map_err(|e| format!("{}: {e}", file.display()))?;
    Ok(text)
}

impl Saved {
    pub fn load(run_folder: &Path) -> Result<Self, String> {
        let about: About = read(&run_folder.join("about.json"))?;
        let run: Run = serde_json::from_str(&unpacked(run_folder)?).map_err(|e| format!("{}: {e}", run_folder.display()))?;
        let pictures = run.pictures.into_iter().map(|picture| picture.whole(&run.bodies)).collect();
        Ok(Self { task: about.task, errand: about.errand, bodies: run.bodies, pictures })
    }

    pub fn body(&self, name: &str) -> Option<usize> {
        self.bodies.iter().position(|b| b.name == name)
    }
}

impl Picture {
    /// With the places of those that never move.
    pub fn whole(mut self, bodies: &[Body]) -> Self {
        for (place, body) in self.bodies.iter_mut().zip(bodies) {
            *place = place.or(body.at);
        }
        self
    }

    pub fn place(&self, body: usize) -> Vec3 {
        let [x, y, z, ..] = self.bodies[body].unwrap_or_default();
        Vec3::new(x, y, z)
    }

    pub fn turn(&self, body: usize) -> Quat {
        let [.., w, x, y, z] = self.bodies[body].unwrap_or_default();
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
