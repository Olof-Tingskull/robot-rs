//! Does a steered run again from its orders alone, each at its time, and says whether the same thing happened.
//!
//! cargo run --release --bin again -- data/hand/from_above/boxes/phone/<run>

use std::fs;
use std::path::Path;

use runner::live::Live;
use scripts::data_folder;

fn main() -> Result<(), String> {
    let run = std::env::args().nth(1).ok_or("say which run: its folder")?;
    let run = fs::canonicalize(&run).map_err(|e| format!("{run}: {e}"))?;
    let new = Live::again(&run)?.save(None, &data_folder())?;
    let read = |folder: &Path| fs::read(folder.join("run.json")).map_err(|e| e.to_string());
    println!("{}: {}", new.display(), if read(&new)? == read(&run)? { "exactly the same" } else { "NOT the same" });
    Ok(())
}
