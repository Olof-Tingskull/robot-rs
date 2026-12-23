//! Runs a script in a scene that was just opened, prints what it says, and puts its pictures in a folder.
//!
//! cargo run --release --bin script -- kitchen my.ts /tmp/pictures
//! cargo run --release --bin script -- kitchen my.ts /tmp/pictures 60      stopped after so many seconds, and still says what it has

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use std::{fs, path::Path};

use functions::{Library, World, lock, run};
use runner::live::Live;
use serde_json::json;

fn main() -> Result<(), String> {
    let words: Vec<String> = std::env::args().skip(1).collect();
    let [scene, script, folder, most @ ..] = &words[..] else { return Err("say which scene, which script, and a folder for the pictures".into()) };
    let text = fs::read_to_string(script).map_err(|e| format!("{script}: {e}"))?;
    let world: World = Arc::new(Mutex::new(Live::open(scene)?));
    let clock = Instant::now();
    let stop = Arc::new(AtomicBool::new(false));
    if let Some(most) = most.first() {
        let (stop, most) = (stop.clone(), Duration::from_secs(most.parse().map_err(|_| format!("'{most}' is not a number of seconds"))?));
        std::thread::spawn(move || {
            std::thread::sleep(most);
            stop.store(true, Ordering::Relaxed);
        });
    }
    let (shown, went) = run(&world, &Library::load()?, &text, &mut json!({}), &stop);
    print!("{}", shown.text);
    fs::create_dir_all(folder).map_err(|e| e.to_string())?;
    for (n, picture) in shown.pictures.iter().enumerate() {
        fs::write(Path::new(folder).join(format!("{n}.png")), picture).map_err(|e| e.to_string())?;
    }
    eprintln!("{:.1} s in the world took {:.1} s", lock(&world).time(), clock.elapsed().as_secs_f64());
    went
}
