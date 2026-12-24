//! Scenes made on the page: which things there are, where they stand, and which of them the hand is to take. What is asked for
//! becomes a scene like any other (`runner/scenes/mine`).

use std::fs;

use runner::live::Live;
use runner::setup::{Add, Robot, Scene, Task, scenes_folder, stem};
use serde::Deserialize;
use serde_json::{Value, json};

/// Where the worktop's near edge is, along x (m).
const EDGE: f64 = 0.15;
/// A thing that moves further than this by itself does not stand still (m).
const STILL: f64 = 0.01;

/// What the page asks for. Places in metres, seen from the middle; `turn` in degrees.
#[derive(Deserialize)]
pub struct Wish {
    /// "table" or "worktop": only the worktop has an edge to draw a thing over.
    on: String,
    things: Vec<Thing>,
    take: String,
    from: String,
    /// How far it is to be moved. If it is not said: a little to the side.
    r#move: Option<[f64; 2]>,
}

#[derive(Deserialize)]
struct Thing {
    name: String,
    at: [f64; 2],
    turn: f64,
}

/// The names of all things there are.
pub fn things() -> Vec<String> {
    let folder = scenes_folder().with_file_name("parts").join("things");
    let mut names: Vec<String> = fs::read_dir(folder).into_iter().flatten().flatten().map(|file| stem(&file.path().to_string_lossy())).collect();
    names.sort();
    names
}

/// How it would look, for the page, and how far the thing is to be moved.
pub fn look(wish: &Wish) -> Result<Value, String> {
    let scene = scene(wish)?;
    let task = scene.task.clone();
    let (bodies, picture) = Live::of(scene)?.picture(None)?;
    Ok(json!({ "bodies": bodies, "pictures": [picture], "task": task }))
}

/// Saves it under a name, if everything stands still in it. Gives the scene's whole name.
pub fn save(wish: &Wish, name: &str) -> Result<String, String> {
    let plain = |c: char| match c.to_ascii_lowercase() {
        'å' | 'ä' | 'Å' | 'Ä' => 'a',
        'ö' | 'Ö' => 'o',
        c if c.is_ascii_alphanumeric() => c,
        _ => '_',
    };
    let name: String = name.trim().chars().map(plain).collect();
    if !name.contains(|c: char| c.is_ascii_alphanumeric()) {
        return Err("Give it a name first.".into());
    }
    let whole = format!("mine/{name}");
    let file = scenes_folder().join(&whole).with_extension("toml");
    if file.exists() {
        return Err(format!("There is already a scene called {}.", name.replace('_', " ")));
    }
    let scene = scene(wish)?;
    stands_still(&scene, wish)?;
    let text = toml::to_string(&scene).map_err(|e| e.to_string())?;
    fs::create_dir_all(scenes_folder().join("mine"))
        .and_then(|()| fs::write(&file, format!("# Made on the page.\n\n{text}")))
        .map_err(|e| format!("{}: {e}", file.display()))?;
    Ok(whole)
}

fn scene(wish: &Wish) -> Result<Scene, String> {
    let known = things();
    for (at, thing) in wish.things.iter().enumerate() {
        if !known.contains(&thing.name) {
            return Err(format!("There is no thing called {}.", thing.name));
        }
        if wish.things[..at].iter().any(|other| other.name == thing.name) {
            return Err(format!("There can only be one {}.", thing.name.replace('_', " ")));
        }
    }
    if !wish.things.iter().any(|thing| thing.name == wish.take) {
        return Err("Add a thing for the hand to take.".into());
    }
    if !["above", "side", "edge"].contains(&wish.from.as_str()) || wish.from == "edge" && wish.on != "worktop" {
        return Err("Only the worktop has an edge.".into());
    }
    let part = |part: &str, at: [f64; 3], turn: f64| Add { part: format!("runner/parts/{part}.toml"), at, axis_angle_deg: [0.0, 0.0, 1.0, turn] };
    let add = wish.things.iter().map(|thing| part(&format!("things/{}", thing.name), [thing.at[0], thing.at[1], 0.0], thing.turn)).collect();
    let mut scene = Scene {
        seconds: 8.0,
        gravity: [0.0, 0.0, -9.81],
        on: wish.on.clone(),
        loose: false,
        errand: None,
        task: Some(Task { take: wish.take.clone(), from: wish.from.clone(), r#move: [0.0; 3], opens: Vec::new() }),
        robot: Some(Robot::hand([0.0, 0.0, 1.0], [0.0; 4])), // out of the way, until it is known how big the thing is
        add,
        name: "mine".into(),
        shuffle: None,
        file: Default::default(),
    };

    let seen = Live::of(scene.clone())?.look(&wish.take, None)?;
    let corners: Vec<[f64; 3]> = serde_json::from_value(seen["body"]["corners"].clone()).map_err(|e| e.to_string())?;
    let least = |k: usize| corners.iter().map(|c| c[k]).fold(f64::INFINITY, f64::min);
    let most = |k: usize| corners.iter().map(|c| c[k]).fold(f64::NEG_INFINITY, f64::max);
    let middle = |k: usize| (least(k) + most(k)) / 2.0;

    // As the hand stands in the other scenes: a little beside the thing, clear of it. All GUESS.
    let (at, axis_angle_deg) = match wish.from.as_str() {
        "side" => ([least(0) - 0.13, most(1) + 0.032, middle(2).max(0.044)], [1.0, 0.0, 0.0, -90.0]),
        "edge" => ([EDGE, middle(1), most(2).max(0.075) + 0.13], [0.0, 1.0, 0.0, 90.0]),
        _ => ([(most(0) + 0.033).min(middle(0) + 0.11), middle(1), most(2).max(0.075) + 0.13], [0.0, 1.0, 0.0, 90.0]),
    };
    scene.robot = Some(Robot::hand(at, axis_angle_deg));

    // From the edge it is put down so that it sticks out again: at most 5 cm, and never so far that it tips.
    let out = (0.3 * (most(0) - least(0))).min(0.05);
    let [x, y] = wish.r#move.unwrap_or([if wish.from == "edge" { EDGE + out - most(0) } else { 0.0 }, 0.12]);
    let short = |v: f64| (v * 1000.0).round() / 1000.0;
    if let Some(task) = &mut scene.task {
        task.r#move = [short(x), short(y), 0.0];
    }
    Ok(scene)
}

/// Lets half a second go: things that stand in each other, or beside it, move.
fn stands_still(scene: &Scene, wish: &Wish) -> Result<(), String> {
    let mut live = Live::of(scene.clone())?;
    let places = |live: &Live| -> Result<Vec<[f64; 3]>, String> {
        let place = |thing: &Thing| serde_json::from_value(live.look(&thing.name, None)?["body"]["at"].clone()).map_err(|e| e.to_string());
        wish.things.iter().map(place).collect()
    };
    let before = places(&live)?;
    live.run(0.5);
    for ((thing, a), b) in wish.things.iter().zip(before).zip(places(&live)?) {
        if a.iter().zip(b).any(|(a, b)| (a - b).abs() > STILL) {
            return Err(format!("The {} does not stand still there: is it in something else, or over the edge?", thing.name.replace('_', " ")));
        }
    }
    Ok(())
}
