//! How each thing is taken: a list of calls. `recipes.toml` has the two ordinary ways and each thing's own numbers;
//! `recipes/<scene>.json` is a list of its own for a scene, found by whoever steered (the harness), and goes before.

use std::fs;
use std::path::PathBuf;
use std::sync::atomic::AtomicBool;
use std::sync::{Arc, Mutex};

use runner::live::Live;
use runner::setup::Task;
use serde_json::{Map, Value, json};

use crate::{Library, World, library, lock, run};

/// The functions in the order they are called, each with the numbers it is given: `[["open_to", {"room": 0.01}], ...]`.
pub type Recipe = Vec<(String, Map<String, Value>)>;

/// The recipe for a scene. `changes`: numbers put over the recipe's own, for this time: ("squeeze.newtons", 4.0).
pub fn of(scene: &str, task: Option<&Task>, changes: &[(String, Value)]) -> Result<Recipe, String> {
    let (mut recipe, own): (Recipe, Map<String, Value>) = match fs::read_to_string(own_file(scene)) {
        Ok(text) => (serde_json::from_str(&text).map_err(|e| format!("the recipe for {scene}: {e}"))?, Map::new()),
        Err(_) => {
            let Task { take: thing, from, .. } = task.ok_or("nobody has written how this is done yet: it has no recipe")?;
            let file = library::folder().join("recipes.toml");
            let text = fs::read_to_string(&file).map_err(|e| format!("{}: {e}", file.display()))?;
            let book: Value = toml::from_str(&text).map_err(|e| format!("recipes.toml: {e}"))?;
            let way = book["ways"][from.as_str()].as_array().ok_or(format!("there is no ordinary way yet to take a thing from the {from}"))?;
            let calls = way.iter().filter_map(|name| Some((name.as_str()?.to_string(), Map::new()))).collect();
            (calls, book["things"][thing.as_str()].as_object().cloned().unwrap_or_default())
        }
    };
    for (key, value) in own.into_iter().chain(changes.iter().cloned()) {
        let (function, number) = key.split_once('.').ok_or(format!("'{key}' is not function.number"))?;
        let step = recipe.iter_mut().find(|(name, _)| name == function);
        step.ok_or(format!("'{function}' is not called for {scene}"))?.1.insert(number.into(), value);
    }
    Ok(recipe)
}

fn own_file(scene: &str) -> PathBuf {
    let scene = scene.split('#').next().unwrap_or(scene);
    library::folder().join("recipes").join(scene).with_extension("json")
}

/// Saves a recipe of its own for a scene.
pub fn keep(scene: &str, recipe: &Recipe) -> Result<(), String> {
    let calls: Vec<String> = recipe.iter().map(|call| format!("  {}", json!(call))).collect();
    let file = own_file(scene);
    fs::create_dir_all(file.parent().unwrap_or(&file))
        .and_then(|()| fs::write(&file, format!("[\n{}\n]\n", calls.join(",\n"))))
        .map_err(|e| e.to_string())
}

/// Opens a scene and does what there is to do in it by its recipe. What happened is in the world it gives back, and why it gave up, if it did.
pub fn take(scene: &str, library: &Library, changes: &[(String, Value)]) -> Result<(World, Option<String>), String> {
    let live = Live::open(scene)?;
    let recipe = of(&live.scene().name, live.scene().task.as_ref(), changes)?;
    let world = Arc::new(Mutex::new(live));
    let gave_up = follow(&world, library, &recipe, &AtomicBool::new(false)).err();
    Ok((world, gave_up))
}

/// Does a recipe in a world that was just opened.
pub fn follow(world: &World, library: &Library, recipe: &Recipe, stop: &AtomicBool) -> Result<(), String> {
    // What takes one thing is given its grip as measured numbers. An errand has no such thing, and what is done to a door on the way
    // (the functions in `arm`) is not told of it.
    let takes = lock(world).scene().task.is_some();
    let mut script = String::from(if takes { "import { measure } from './library/hand/grip.ts';\n" } else { "" });
    for (at, (name, _)) in recipe.iter().enumerate() {
        let file = library.file_of(name).ok_or(format!("there is no function '{name}'"))?;
        script += &format!("import {{ {name} as step{at} }} from './library/{file}';\n");
    }
    script += if takes { "const grip = measure();\n" } else { "" };
    for (at, (name, numbers)) in recipe.iter().enumerate() {
        let told = takes && !library.file_of(name).is_some_and(|file| file.starts_with("arm/"));
        script += &format!("step{at}({}{});\n", if told { "grip, " } else { "" }, json!(numbers));
    }
    let (_, result) = run(world, library, &script, &mut json!({}), stop);
    result
}

/// Saves the world as a run, with the version of what runs the functions.
pub fn save(world: &World, data: &std::path::Path) -> Result<PathBuf, String> {
    lock(world).save(Some(crate::library::runner_version()), data)
}
