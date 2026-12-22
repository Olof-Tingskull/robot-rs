//! Reads saved runs again, without running anything.
//!
//! cargo run --release --bin read -- judge              every run gets its tags anew (after a limit was changed)
//! cargo run --release --bin read -- tell <run folder>  one run told in words and numbers

use std::path::Path;

use runner::reading::{Saved, benchmarks, story};
use runner::record;

fn main() -> Result<(), String> {
    let words: Vec<String> = std::env::args().skip(1).collect();
    match words.iter().map(String::as_str).collect::<Vec<_>>()[..] {
        ["judge"] => {
            for run in record::saved_runs(&record::data_folder()) {
                let tags: Vec<String> = benchmarks::judge(&run)?.into_iter().map(|v| v.tag).collect();
                println!("{}: {}", run.display(), tags.join(", "));
            }
        }
        ["tell", run] => print!("{}", story::tell(&Saved::load(Path::new(run))?, 4.0)),
        _ => return Err("say: judge, or: tell <run folder>".into()),
    }
    Ok(())
}
