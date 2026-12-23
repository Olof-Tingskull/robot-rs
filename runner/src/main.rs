//! cargo run --release --bin runner -- hand/from_side/cylinders/can robot_instinct
//!
//! A folder of scenes runs every scene in it: `runner -- hand robot_instinct`.

use runner::{Scene, Systems, at_once, record};
use scripts::{benchmarks, data_folder};

fn main() -> Result<(), String> {
    let mut words = std::env::args().skip(1);
    let (Some(scenes), Some(systems)) = (words.next(), words.next()) else {
        return Err("say which scene or folder of scenes, and which systems: hand/from_side robot_instinct".into());
    };
    let (names, systems) = (Scene::names_in(&scenes), Systems::load(&systems)?);
    at_once(&names, |name| match run(name, &systems) {
        Ok(tags) => println!("{name}: {tags}"),
        Err(why) => println!("{name}: could not run: {why}"),
    });
    Ok(())
}

/// Runs a scene and saves it; then the benchmarks read what was saved.
fn run(name: &str, systems: &Systems) -> Result<String, String> {
    let folder = record::run_and_save(&Scene::load(name)?, systems, &data_folder())?;
    let verdicts = benchmarks::judge(&folder)?;
    Ok(verdicts.iter().map(|v| format!("{} {}", v.tag, v.why.join(", "))).collect::<Vec<_>>().join("; "))
}
