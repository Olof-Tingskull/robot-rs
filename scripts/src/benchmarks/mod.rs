//! The benchmarks: each reads a saved run, and nothing else, and puts a tag on it. One file each, with its limits
//! beside it. What they said is saved in the run's folder, under `benchmarks`.

mod errand;
mod grip;

use std::fs;
use std::path::Path;

use serde::Serialize;
use serde_json::Value;

use crate::Saved;

/// A benchmark as a task for whoever steers: what is to be done, and how well it can be done, the best first.
pub struct Benchmark {
    pub name: &'static str,
    pub goal: &'static str,
    pub levels: &'static [Level],
}

/// A tag, and what it means to settle for it, in plain words. Without words: nothing to settle for.
pub struct Level {
    pub tag: &'static str,
    pub settle: Option<&'static str>,
}

pub const ALL: &[Benchmark] = &[grip::BENCHMARK, errand::BENCHMARK];

impl Benchmark {
    pub fn named(name: &str) -> Option<&'static Self> {
        ALL.iter().find(|benchmark| benchmark.name == name)
    }

    /// The one that fits a scene: an errand's own, or else the grip's.
    pub fn of(is_errand: bool) -> &'static Self {
        if is_errand { &errand::BENCHMARK } else { &grip::BENCHMARK }
    }

    /// 0 is the best. What is not a tag of its own is worst.
    pub fn rank(&self, tag: &str) -> usize {
        self.levels.iter().position(|level| level.tag == tag).unwrap_or(self.levels.len())
    }
}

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
    for (benchmark, verdict) in ALL.iter().zip([grip::judge(&saved)?, errand::judge(&saved)?]) {
        let Some(verdict) = verdict else { continue };
        save(run_folder, benchmark.name, &verdict)?;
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
