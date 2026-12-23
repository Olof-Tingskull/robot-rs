//! Reads saved runs again, without running anything.
//!
//! cargo run --release --bin scripts -- judge              every run gets its tags anew (after a limit was changed)
//! cargo run --release --bin scripts -- tell <run folder>  one run told in words and numbers

use std::path::Path;

use scripts::{Saved, benchmarks, data_folder, saved_runs, story};

fn main() -> Result<(), String> {
    let words: Vec<String> = std::env::args().skip(1).collect();
    match words.iter().map(String::as_str).collect::<Vec<_>>()[..] {
        ["judge"] => {
            for run in saved_runs(&data_folder()) {
                let tags: Vec<String> = benchmarks::judge(&run)?.into_iter().map(|v| v.tag).collect();
                println!("{}: {}", run.display(), tags.join(", "));
            }
        }
        ["tell", run] => print!("{}", story::tell(&Saved::load(Path::new(run))?, 4.0)),
        _ => return Err("say: judge, or: tell <run folder>".into()),
    }
    Ok(())
}
