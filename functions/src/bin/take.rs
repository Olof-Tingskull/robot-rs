//! Takes things by their recipes, saves the runs, and says what the benchmarks think of them.
//!
//! cargo run --release --bin take -- hand/from_above/boxes/phone
//! cargo run --release --bin take -- hand                                          every scene in a folder
//! cargo run --release --bin take -- hand/from_above/boxes/phone squeeze.newtons=4      with a number changed, for this time
//! cargo run --release --bin take -- arm shuffles=5      five times each, everything loose standing a little elsewhere each time. Not saved
//! cargo run --release --bin take -- arm/mug@arm_three                         with another robot than the scene's own
//! cargo run --release --bin take -- arm/mug@arm_real+lean+late unsaved        with other motors, and what is wrong with them: robot/config/builds.toml, runner/faults.toml

use functions::{Library, recipes};
use serde_json::Value;
use runner::{Scene, at_once};
use scripts::{benchmarks, data_folder};

fn main() -> Result<(), String> {
    let mut words = std::env::args().skip(1);
    let which = words.next().ok_or("say which scene, or folder of scenes: hand/from_side")?;
    let (folder, robot) = which.split_once('@').map_or((which.as_str(), String::new()), |(folder, robot)| (folder, format!("@{robot}")));
    let scenes: Vec<String> = Scene::names_in(folder).iter().map(|scene| format!("{scene}{robot}")).collect();
    let (shuffles, words): (Vec<String>, Vec<String>) = words.partition(|word| word.starts_with("shuffles="));
    let (unsaved, words): (Vec<String>, Vec<String>) = words.into_iter().partition(|word| word == "unsaved");
    let shuffles = shuffles.first().map(|word| word["shuffles=".len()..].parse::<u64>().map_err(|e| e.to_string())).transpose()?;
    let scenes = shuffles.map_or(scenes.clone(), |many| scenes.iter().flat_map(|scene| (1..=many).map(move |n| format!("{scene}#{n}"))).collect());
    let passing = shuffles.is_some() || !unsaved.is_empty();
    let place = if passing { std::env::temp_dir().join(format!("take-{}", std::process::id())).join("data") } else { data_folder() };
    let changes = words.into_iter().map(|word| {
        let (name, number) = word.split_once('=').ok_or(format!("'{word}' is not function.number=value"))?;
        Ok((name.to_string(), number.parse().map_err(|_| format!("'{number}' is not a number"))?))
    });
    let changes = changes.collect::<Result<Vec<_>, String>>()?;
    let library = Library::load()?;
    at_once(&scenes, |scene| match take(scene, &library, &changes, &place) {
        Ok(said) => println!("{scene}: {said}"),
        Err(why) => println!("{scene}: could not: {why}"),
    });
    if passing {
        let _ = std::fs::remove_dir_all(&place);
    }
    Ok(())
}

fn take(scene: &str, library: &Library, changes: &[(String, Value)], data: &std::path::Path) -> Result<String, String> {
    let (world, gave_up) = recipes::take(scene, library, changes)?;
    let folder = recipes::save(&world, data)?;
    let verdicts = benchmarks::judge(&folder)?;
    let file = folder.join("about.json");
    let about = std::fs::read_to_string(&file).map_err(|e| e.to_string())?;
    let mut about: Value = serde_json::from_str(&about).map_err(|e| e.to_string())?;
    if let Some(why) = gave_up {
        // Kept too, so that it can be looked at.
        about["gave_up"] = why.lines().next().unwrap_or_default().into();
        std::fs::write(&file, about.to_string()).map_err(|e| e.to_string())?;
        return Err(why);
    }
    // How hard each motor of the arm worked, in percent of what it bears for ever, and at most.
    let percent = |share: &Value| (100.0 * share.as_f64().unwrap_or_default()).round();
    let motors = about["motors"]["each"].as_array().map(|each| {
        each.iter().map(|motor| format!("{} {}/{}", motor["motor"].as_str().unwrap_or_default(), percent(&motor["warms"]), percent(&motor["most"]))).collect::<Vec<_>>().join(", ")
    });
    let said = verdicts.iter().map(|v| format!("{} {}", v.tag, v.why.join(", "))).collect::<Vec<_>>().join("; ");
    Ok(motors.map_or(said.clone(), |motors| format!("{said} [{motors}]")))
}
