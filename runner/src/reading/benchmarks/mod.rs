//! The benchmarks: each reads a saved run, and nothing else, and puts a tag on it. One file each, with its limits in
//! `runner/benchmarks`. What they said is saved in the run's folder, under `benchmarks`.

mod grip;

use std::fs;
use std::path::Path;

use serde::Serialize;
use serde_json::Value;

use super::Saved;

#[derive(Serialize)]
pub struct Verdict {
    pub tag: String,
    /// What kept it from a better tag, in plain words.
    pub why: Vec<String>,
    /// What was measured.
    pub measured: Value,
}

/// Puts every benchmark's verdict on a run. One that does not fit the run says nothing.
pub fn judge(run_folder: &Path) -> Result<Vec<Verdict>, String> {
    let saved = Saved::load(run_folder)?;
    let mut verdicts = Vec::new();
    if let Some(verdict) = grip::judge(&saved)? {
        save(run_folder, "grip", &verdict)?;
        verdicts.push(verdict);
    }
    Ok(verdicts)
}

fn save(run_folder: &Path, name: &str, verdict: &Verdict) -> Result<(), String> {
    let folder = run_folder.join("benchmarks");
    let text = serde_json::to_string(verdict).map_err(|e| e.to_string())?;
    fs::create_dir_all(&folder)
        .and_then(|()| fs::write(folder.join(name).with_extension("json"), text))
        .map_err(|e| format!("{}: {e}", folder.display()))
}
