//! Does a steered run again from its orders alone, each at its time, and says whether the same thing happened.
//!
//! cargo run --release --bin again -- data/hand/from_above/boxes/phone/<run>

use std::fs;

use runner::live::Live;
use scripts::{data_folder, unpacked};

fn main() -> Result<(), String> {
    let run = std::env::args().nth(1).ok_or("say which run: its folder")?;
    let run = fs::canonicalize(&run).map_err(|e| format!("{run}: {e}"))?;
    let new = Live::again(&run)?.save(None, &data_folder())?;
    println!("{}: {}", new.display(), if unpacked(&new)? == unpacked(&run)? { "exactly the same" } else { "NOT the same" });
    Ok(())
}
