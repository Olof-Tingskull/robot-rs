//! What a run is set up from, two files:
//!
//! - a **scene** (`runner/scenes`): parts put together, how long it goes on, and the task for a robot in it
//! - the **systems** (`runner/systems`): what runs in it
//!
//! A **part** (`runner/parts`) is bodies and joints: a floor, a can, a hand.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};
use sim_rs::{ModelSpec, Quat, Vec3};

#[derive(Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scene {
    pub seconds: f64,
    /// Which way things fall, and how fast (m/s²).
    pub gravity: [f64; 3],
    /// Where in the kitchen it is: a name in `runner/parts/kitchen/stands.toml`. The kitchen stands round every scene.
    pub on: String,
    /// The chairs and the table can be moved and knocked over.
    #[serde(default)]
    pub loose: bool,
    /// What there is to do in it: a thing for the hand to take, or an errand for the arm.
    pub task: Option<Task>,
    pub errand: Option<Errand>,
    pub robot: Option<Robot>,
    pub add: Vec<Add>,
    /// Its path among the scenes, for example "hand/from_side/round/can". With "#3" after it everything loose stands a little elsewhere, in
    /// the third way of many: whoever can do an errand can do it then too.
    #[serde(skip)]
    pub name: String,
    #[serde(skip)]
    pub shuffle: Option<u64>,
    #[serde(skip)]
    pub file: PathBuf,
}

/// A whole folder of scenes once more, with another robot: `runner/scenes/hand_and_arm.toml`.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Again {
    like: String,
    /// The folders in it that are meant.
    only: Vec<String>,
    robot: String,
    /// Where in the kitchen the things of a folder are taken, and where they are to be put: two names in `stands.toml`.
    #[serde(default)]
    trips: BTreeMap<String, [String; 2]>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Stand {
    at: [f64; 3],
    #[serde(default)]
    turn_deg: f64,
}

/// A place in the kitchen where a scene can be.
fn stand(name: &str) -> Result<Stand, String> {
    let mut stands: BTreeMap<String, Stand> = read(&part_file("runner/parts/kitchen/stands.toml"))?;
    stands.remove(name).ok_or(format!("there is no place in the kitchen called '{name}'"))
}

#[derive(Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Task {
    /// The thing to take, by its name in its part.
    pub take: String,
    /// Where the hand comes from: "side", "above", or "edge": the thing is first drawn along the table to its edge.
    pub from: String,
    /// How far to move it before putting it down (m).
    pub r#move: [f64; 3],
    /// Doors that are opened on the way, and so may be moved.
    #[serde(default)]
    pub opens: Vec<String>,
}

/// Something to do about the house, and what is true when it is done.
#[derive(Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Errand {
    /// As one would ask for it.
    pub words: String,
    /// What is to stand where: `[["mug_1", "over_sink/1"]]`: a thing, and a place or another thing's name.
    #[serde(default)]
    pub put: Vec<(String, String)>,
    /// Doors and drawers that are to be shut.
    #[serde(default)]
    pub shut: Vec<String>,
}

#[derive(Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Add {
    /// The part's file, seen from the top of the repository.
    pub part: String,
    #[serde(default)]
    pub at: [f64; 3],
    #[serde(default)]
    pub axis_angle_deg: [f64; 4],
}

/// Which robot this scene is for, and where it stands.
#[derive(Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Robot {
    /// Its systems, when somebody steers it: "live" is the hand, "arm" the arm that hangs in ropes. What it is made of is said
    /// there (`hardware`).
    #[serde(default = "hand")]
    pub systems: String,
    #[serde(default)]
    pub at: [f64; 3],
    #[serde(default)]
    pub axis_angle_deg: [f64; 4],
}

fn every_picture() -> f64 {
    crate::record::PICTURES_PER_SECOND
}

fn hand() -> String {
    "live".into()
}

#[derive(Clone, Copy)]
pub struct Place {
    /// Where to put it (m).
    pub at: [f64; 3],
    /// How it is turned: an axis, then degrees about it.
    pub axis_angle_deg: [f64; 4],
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Systems {
    /// The systems' names, in the order they get their turn. None: a still scene to look at.
    pub run: Vec<String>,
    pub brain: Option<String>,
    /// The part the robot is made of, seen from the top of the repository.
    pub hardware: Option<String>,
    /// The length of a step (s).
    pub dt: f64,
    /// How many rounds the physics works out the forces in each step. More is more exact and slower.
    pub iterations: usize,
    /// Moments remembered a second, when somebody steers.
    #[serde(default = "every_picture")]
    pub remember: f64,
    #[serde(skip)]
    pub file: PathBuf,
    /// Its file's name, and after it which motors it has and what is wrong with them: `arm_hand+lean+late`.
    #[serde(skip)]
    pub name: String,
}

impl Robot {
    pub fn hand(at: [f64; 3], axis_angle_deg: [f64; 4]) -> Self {
        Self { systems: hand(), at, axis_angle_deg }
    }

    pub fn place(&self) -> Place {
        Place { at: self.at, axis_angle_deg: self.axis_angle_deg }
    }
}

impl Scene {
    /// Where the kitchen is put.
    pub fn kitchen(&self) -> Result<Place, String> {
        let stand = stand(&self.on)?;
        Ok(Place { at: stand.at, axis_angle_deg: [0.0, 0.0, 1.0, stand.turn_deg] })
    }

    /// Where the robot stands: the arm hangs where it hangs in the kitchen.
    pub fn robot_place(&self, systems: &Systems) -> Result<Place, String> {
        let robot = self.robot.as_ref().ok_or("this scene does not say where a robot stands: [robot]")?;
        if systems.has_arm()? { self.kitchen() } else { Ok(robot.place()) }
    }

    /// The systems that run when somebody steers. A scene without a robot of its own is the hand's.
    pub fn steered_by(&self) -> String {
        self.robot.as_ref().map_or_else(hand, |robot| robot.systems.clone())
    }

    /// `arm/mug`; with everything loose a little elsewhere, the third way: `arm/mug#3`; with another robot in it than its own:
    /// `arm/mug@arm_three`; or both: `arm/mug@arm_three#3`.
    pub fn load(name: &str) -> Result<Self, String> {
        let (whole, shuffle) = name.split_once('#').map_or((name, None), |(whole, shuffle)| (whole, Some(shuffle)));
        let (file, systems) = whole.split_once('@').map_or((whole, None), |(file, systems)| (file, Some(systems)));
        let name = shuffle.map_or(file.to_string(), |shuffle| format!("{file}#{shuffle}"));
        let shuffle = shuffle.map(|n| n.parse().map_err(|_| format!("'{n}' is not a number"))).transpose()?;
        let again = file.split_once('/').filter(|_| !own(file)).and_then(|(folder, rest)| Some((again(folder)?, rest)));
        let systems = systems.or(again.as_ref().map(|(again, _)| again.robot.as_str()));
        let trip = again.as_ref().and_then(|(again, rest)| again.trips.iter().find(|(folder, _)| rest.starts_with(folder.as_str()))).map(|(_, trip)| trip.clone());
        let file = again.as_ref().map_or(file.into(), |(again, rest)| format!("{}/{rest}", again.like));
        let file = scenes_folder().join(file).with_extension("toml");
        let mut scene = Self { name, file: file.clone(), shuffle, ..read(&file)? };
        if let (Some(robot), Some(systems)) = (&mut scene.robot, systems) {
            robot.systems = systems.into();
        }
        if let (Some([from, to]), Some(task)) = (trip, &mut scene.task) {
            let (is, will_be) = (stand(&from)?, stand(&to)?);
            if is.turn_deg != will_be.turn_deg {
                return Err(format!("'{from}' and '{to}' are not turned alike"));
            }
            task.r#move = [0, 1, 2].map(|i| is.at[i] - will_be.at[i]);
            scene.on = from;
        }
        Ok(scene)
    }

    /// The names of all scenes in a folder and the folders in it. A scene's own name gives only that one.
    pub fn names_in(name: &str) -> Vec<String> {
        let (top, rest) = name.split_once('/').map_or((name, ""), |(top, rest)| (top, rest));
        if let Some(Again { like, only, .. }) = again(top) {
            let folders = if rest.is_empty() { only } else { vec![rest.to_string()] };
            let names = folders.iter().flat_map(|folder| Self::names_in(&format!("{like}/{folder}")));
            let mut names: Vec<String> = if !rest.is_empty() && own(name) { vec![name.into()] } else { names.map(|name| name.replacen(&like, top, 1)).collect() };
            if rest.is_empty() {
                // And those of its own, in a folder of the same name.
                let files = fs::read_dir(scenes_folder().join(top)).into_iter().flatten().flatten();
                names.extend(files.map(|file| Path::new(top).join(file.file_name()).with_extension("").to_string_lossy().into_owned()));
                names.sort();
            }
            return names;
        }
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
                    let name = path.with_extension("").to_string_lossy().into_owned();
                    if again(&name).is_some() { Self::names_in(&name) } else { vec![name] }
                }
            })
            .collect();
        names.sort();
        names.dedup();
        names
    }
}

impl Systems {
    pub fn load(name: &str) -> Result<Self, String> {
        let file = runner_folder().join("systems").join(name.split('+').next().unwrap_or(name)).with_extension("toml");
        Ok(Self { file: file.clone(), name: name.into(), ..read(&file)? })
    }

    /// Whether the robot hangs in ropes: its file says so.
    pub fn has_arm(&self) -> Result<bool, String> {
        let Some(hardware) = &self.hardware else { return Ok(false) };
        let robot: toml::Table = robot_text(&part_file(hardware))?.parse().map_err(|e| format!("{hardware}: {e}"))?;
        Ok(robot.contains_key("arm"))
    }

    /// What the robot is made of, with the motors its name says.
    pub fn robot_text(&self) -> Result<String, String> {
        let file = part_file(self.hardware.as_ref().ok_or("it has to be said what the robot is made of: hardware")?);
        crate::systems::hardware::motors::put_in(robot_text(&file)?, &self.name)
    }
}

fn again(name: &str) -> Option<Again> {
    if name.is_empty() { return None }
    read(&scenes_folder().join(name).with_extension("toml")).ok()
}

/// Whether a scene has a file of its own.
fn own(name: &str) -> bool {
    scenes_folder().join(name).with_extension("toml").is_file()
}

/// A part's file, from its name in a scene.
pub fn part_file(part: &str) -> PathBuf {
    runner_folder().with_file_name(part)
}

impl Add {
    pub fn place(&self) -> Place {
        Place { at: self.at, axis_angle_deg: self.axis_angle_deg }
    }
}

impl Place {
    pub fn at(&self) -> Vec3 {
        Vec3::new(self.at[0], self.at[1], self.at[2])
    }

    pub fn turn(&self) -> Quat {
        let [x, y, z, degrees] = self.axis_angle_deg;
        Quat::from_axis_angle(Vec3::new(x, y, z).normalized_or(Vec3::Z), degrees.to_radians())
    }
}

pub fn load_part(file: &Path, loose: bool) -> Result<ModelSpec, String> {
    part_from(&robot_text(file)?, file, loose)
}

pub fn part_from(text: &str, file: &Path, loose: bool) -> Result<ModelSpec, String> {
    let built = crate::furniture::build(text, loose).and_then(|part| ModelSpec::from_toml_str(&part));
    built.map_err(|e| format!("{}: {e}", file.display()))
}

pub fn scenes_folder() -> PathBuf {
    runner_folder().join("scenes")
}

pub fn runner_folder() -> &'static Path {
    Path::new(env!("CARGO_MANIFEST_DIR"))
}

/// A robot's file. One that is `like` another is that one with something else about it: a part
/// by the same name gets what is said here, and own ropes are instead of the other's, with their hooks.
/// `fingers` is the file of a hand that sits on its arm.
pub fn robot_text(file: &Path) -> Result<String, String> {
    let own = text(file)?;
    let wrong = |e: toml::de::Error| format!("{}: {e}", file.display());
    if !own.lines().any(|line| line.starts_with("like = ")) {
        return Ok(own);
    }
    let mut own: toml::Table = own.parse().map_err(wrong)?;
    let like = own.remove("like").and_then(|like| Some(part_file(like.as_str()?))).ok_or("like: say which file")?;
    let fingers = own.remove("fingers").and_then(|fingers| Some(part_file(fingers.as_str()?)));
    let fingers_at = own.remove("fingers_at");
    let mut all: toml::Table = robot_text(&like)?.parse().map_err(wrong)?;
    if own.contains_key("cable") {
        all.remove("cable");
        if let Some(bodies) = all.get_mut("body").and_then(toml::Value::as_array_mut) {
            bodies.retain(|body| body.get("kind").and_then(toml::Value::as_str) != Some("anchor"));
        }
    }
    for (key, value) in own {
        match (all.get_mut(&key), value) {
            (Some(toml::Value::Array(all)), toml::Value::Array(own)) => {
                for part in own {
                    let same = all.iter_mut().find(|other| other.get("name") == part.get("name"));
                    match (same.and_then(toml::Value::as_table_mut), part) {
                        (Some(same), toml::Value::Table(part)) => same.extend(part),
                        (_, part) => all.push(part),
                    }
                }
            }
            (Some(toml::Value::Table(all)), toml::Value::Table(own)) => all.extend(own),
            (_, value) => drop(all.insert(key, value)),
        }
    }
    if let Some(fingers) = fingers {
        let at = fingers_at.and_then(|at| at.try_into().ok()).ok_or("fingers_at: say where the hand sits")?;
        put_on(&mut all, text(&fingers)?.parse().map_err(wrong)?, at);
    }
    toml::to_string(&all).map_err(|e| e.to_string())
}

/// Puts a hand on an arm: its palm becomes a part of the arm's last piece, `hand`, and its joints come after the arm's.
fn put_on(arm: &mut toml::Table, mut hand: toml::Table, at: [f64; 3]) {
    let each = |hand: &mut toml::Table, kind: &str, change: &dyn Fn(&mut toml::Table)| {
        hand.get_mut(kind).and_then(toml::Value::as_array_mut).into_iter().flatten().filter_map(toml::Value::as_table_mut).for_each(change);
    };
    let shift = |part: &mut toml::Table, key: &str| {
        for (x, by) in part.get_mut(key).and_then(toml::Value::as_array_mut).into_iter().flatten().zip(at) {
            *x = (x.as_float().unwrap_or_default() + by).into();
        }
    };
    each(&mut hand, "body", &|body| {
        shift(body, "pos");
        if body["name"].as_str() == Some("palm") {
            body.insert("part_of".into(), "hand".into());
        }
    });
    each(&mut hand, "joint", &|joint| {
        shift(joint, "anchor");
        if joint["parent"].as_str() == Some("palm") {
            joint.insert("parent".into(), "hand".into());
        }
    });
    hand.remove("model");
    for (key, value) in hand {
        match (arm.get_mut(&key), value) {
            (Some(toml::Value::Array(all)), toml::Value::Array(more)) => all.extend(more),
            (Some(toml::Value::Table(all)), toml::Value::Table(more)) => all.extend(more),
            (_, value) => drop(arm.insert(key, value)),
        }
    }
}

pub fn stem(file: &str) -> String {
    Path::new(file).file_stem().unwrap_or_default().to_string_lossy().into_owned()
}

pub fn text(file: &Path) -> Result<String, String> {
    fs::read_to_string(file).map_err(|e| format!("{}: {e}", file.display()))
}

fn read<T: DeserializeOwned>(file: &Path) -> Result<T, String> {
    toml::from_str(&text(file)?).map_err(|e| format!("{}: {e}", file.display()))
}
