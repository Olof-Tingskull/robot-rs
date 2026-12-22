//! cargo run --release --bin runner -- grip/from_side/cylinders/can robot_instinct
//!
//! A folder of scenes runs every scene in it: `runner -- grip robot_instinct`.

use std::sync::atomic::{AtomicUsize, Ordering};

use runner::reading::benchmarks;
use runner::{Scene, Systems, record};

/// So many runs at once. The owner's computer runs hot.
const AT_ONCE: usize = 6;

fn main() -> Result<(), String> {
    let mut words = std::env::args().skip(1);
    let (Some(scenes), Some(systems)) = (words.next(), words.next()) else {
        return Err("say which scene or folder of scenes, and which systems: grip/from_side robot_instinct".into());
    };
    let (names, systems) = (Scene::names_in(&scenes), Systems::load(&systems)?);
    let next = AtomicUsize::new(0);
    std::thread::scope(|threads| {
        for _ in 0..AT_ONCE.min(names.len()) {
            threads.spawn(|| {
                while let Some(name) = names.get(next.fetch_add(1, Ordering::Relaxed)) {
                    match run(name, &systems) {
                        Ok(tags) => println!("{name}: {tags}"),
                        Err(why) => println!("{name}: could not run: {why}"),
                    }
                }
            });
        }
    });
    Ok(())
}

/// Runs a scene and saves it; then the benchmarks read what was saved.
fn run(name: &str, systems: &Systems) -> Result<String, String> {
    let folder = record::run_and_save(&Scene::load(name)?, systems, &record::data_folder())?;
    let verdicts = benchmarks::judge(&folder)?;
    Ok(verdicts.iter().map(|v| format!("{} {}", v.tag, v.why.join(", "))).collect::<Vec<_>>().join("; "))
}
