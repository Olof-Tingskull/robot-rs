//! What a run is set up from, two files:
//!
//! - a **scene** (`runner/scenes`): parts put together, how long it goes on, and the task for a robot in it
//! - the **systems** (`runner/systems`): what runs in it
//!
//! A **part** (`runner/parts`) is bodies and joints: a floor, a can, a hand.

use std::fs;
use std::path::{Path, PathBuf};

use serde::Deserialize;
use serde::de::DeserializeOwned;
use sim_rs::{ModelSpec, Quat, Vec3};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scene {
    pub seconds: f64,
    /// Which way things fall, and how fast (m/s²).
    pub gravity: [f64; 3],
    pub task: Option<Task>,
    pub add: Vec<Add>,
    /// Its path among the scenes, for example "grip/side/can".
    #[serde(skip)]
    pub name: String,
    #[serde(skip)]
    pub file: PathBuf,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Task {
    /// The thing to take, by its name in its part.
    pub take: String,
    /// Where the hand comes from: "side" or "above".
    pub from: String,
    /// How far to move it before putting it down (m).
    pub r#move: [f64; 3],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Add {
    /// The part's file, seen from the top of the repository.
    pub part: String,
    /// Where to put it (m).
    #[serde(default)]
    pub at: [f64; 3],
    /// How it is turned: an axis, then degrees about it.
    #[serde(default)]
    pub axis_angle_deg: [f64; 4],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Systems {
    /// The systems' names, in the order they get their turn. None: a still scene to look at.
    pub run: Vec<String>,
    pub brain: Option<String>,
    /// The length of a step (s).
    pub dt: f64,
    /// How many rounds the physics works out the forces in each step. More is more exact and slower.
    pub iterations: usize,
    #[serde(skip)]
    pub file: PathBuf,
}

impl Scene {
    pub fn load(name: &str) -> Result<Self, String> {
        let file = scenes_folder().join(name).with_extension("toml");
        Ok(Self { name: name.into(), file: file.clone(), ..read(&file)? })
    }

    /// The names of all scenes in a folder and the folders in it. A scene's own name gives only that one.
    pub fn names_in(name: &str) -> Vec<String> {
        let folder = scenes_folder().join(name);
        let Ok(entries) = fs::read_dir(&folder) else { return vec![name.into()] };
        let mut names: Vec<String> = entries
            .flatten()
            .filter(|entry| entry.path().is_dir() || entry.path().extension().is_some_and(|e| e == "toml"))
            .flat_map(|entry| {
                let path = Path::new(name).join(entry.file_name());
                if entry.path().is_dir() {
                    Self::names_in(&path.to_string_lossy())
                } else {
                    vec![path.with_extension("").to_string_lossy().into_owned()]
                }
            })
            .collect();
        names.sort();
        names
    }
}

impl Systems {
    pub fn load(name: &str) -> Result<Self, String> {
        let file = runner_folder().join("systems").join(name).with_extension("toml");
        Ok(Self { file: file.clone(), ..read(&file)? })
    }
}

impl Add {
    pub fn file(&self) -> PathBuf {
        runner_folder().with_file_name(&self.part)
    }

    pub fn place(&self) -> Vec3 {
        Vec3::new(self.at[0], self.at[1], self.at[2])
    }

    pub fn turn(&self) -> Quat {
        let [x, y, z, degrees] = self.axis_angle_deg;
        Quat::from_axis_angle(Vec3::new(x, y, z).normalized_or(Vec3::Z), degrees.to_radians())
    }
}

pub fn load_part(file: &Path) -> Result<ModelSpec, String> {
    ModelSpec::load_from_toml(file)
}

fn scenes_folder() -> PathBuf {
    runner_folder().join("scenes")
}

pub fn runner_folder() -> &'static Path {
    Path::new(env!("CARGO_MANIFEST_DIR"))
}

fn read<T: DeserializeOwned>(file: &Path) -> Result<T, String> {
    let text = fs::read_to_string(file).map_err(|e| format!("{}: {e}", file.display()))?;
    toml::from_str(&text).map_err(|e| format!("{}: {e}", file.display()))
}
