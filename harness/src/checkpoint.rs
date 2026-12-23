//! A conversation on disk, written after everything that is said or done, so that it goes on where it was when this program is
//! started again:
//!
//! ```text
//! data/talks/<when>_<scene>/
//!   talk.json         all that was said and done, what the model keeps in `memory`, and every order the world has been given
//!   picture_<n>.txt   the pictures the model took
//!   film_<n>.json     the worlds before this one, for the page
//! ```
//!
//! The world itself is not saved: it is done again from its orders, and comes out exactly the same. A script that was going on
//! when the program stopped was not finished, and does not count.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

use crate::driver::Choice;

#[derive(Serialize, Deserialize)]
pub struct Talk {
    /// False when the person has left it: it can be taken up again.
    pub open: bool,
    /// The name the model's program knows the conversation by, and the number of that program.
    pub name: String,
    pub choice: Choice,
    pub process: u32,
    pub scene: String,
    pub said: Vec<Value>,
    pub busy: bool,
    pub goal: Option<Goal>,
    pub memory: Value,
    pub fixed: Vec<String>,
    /// How many worlds there were before this one.
    pub before: usize,
    /// As `Live::so_far` gives it.
    pub world: Value,
}

#[derive(Serialize, Deserialize)]
pub struct Goal {
    pub benchmark: String,
    pub settle: String,
    pub reached: bool,
    pub last: Option<String>,
}

/// A folder for a new conversation, that is not there yet.
pub fn new_folder(talks: &Path, scene: &str) -> PathBuf {
    let when = Command::new("date").arg("+%Y-%m-%d_%H-%M-%S").output().map(|out| String::from_utf8_lossy(&out.stdout).trim().to_string());
    talks.join(format!("{}_{}", when.unwrap_or_default(), scene.rsplit('/').next().unwrap_or_default()))
}

/// The newest conversation that was not left.
pub fn newest(talks: &Path) -> Option<PathBuf> {
    let mut folders: Vec<PathBuf> = fs::read_dir(talks).ok()?.flatten().map(|entry| entry.path()).filter(|path| path.join("talk.json").exists()).collect();
    folders.sort();
    let is_open = |folder: &PathBuf| {
        let text = fs::read_to_string(folder.join("talk.json")).unwrap_or_default();
        serde_json::from_str::<Value>(&text).is_ok_and(|talk| talk["open"] == true)
    };
    folders.into_iter().rev().find(is_open)
}

/// Every conversation there is, the newest first: what a list of them shows.
pub fn all(talks: &Path) -> Vec<Value> {
    let folders = fs::read_dir(talks).into_iter().flatten().flatten().map(|entry| entry.path());
    let mut all: Vec<Value> = folders.filter_map(|folder| {
        let talk: Talk = serde_json::from_str(&fs::read_to_string(folder.join("talk.json")).ok()?).ok()?;
        let first = talk.said.iter().find(|what| what["who"] == "you" || what["who"] == "test")?;
        let tags = talk.said.iter().filter_map(|what| what["tag"].as_str());
        Some(json!({
            "talk": folder.file_name()?.to_string_lossy(), "open": talk.open, "scene": talk.scene, "choice": talk.choice, "about": first, "tag": tags.last(),
        }))
    }).collect();
    all.sort_by_key(|talk| std::cmp::Reverse(talk["talk"].as_str().map(String::from)));
    all
}

/// Writes it. Pictures and films do not change, and are written once.
pub fn write(folder: &Path, mut talk: Talk, films: &[Vec<Value>]) -> Result<(), String> {
    let wrong = |e: std::io::Error| format!("{}: {e}", folder.display());
    fs::create_dir_all(folder).map_err(wrong)?;
    for (n, film) in films.iter().enumerate() {
        let file = folder.join(format!("film_{n}.json"));
        if !file.exists() {
            whole(&file, &serde_json::to_string(film).map_err(|e| e.to_string())?).map_err(wrong)?;
        }
    }
    for (n, what) in talk.said.iter_mut().enumerate() {
        if let Some(Value::String(png)) = what.as_object_mut().and_then(|what| what.remove("png")) {
            let file = folder.join(format!("picture_{n}.txt"));
            if !file.exists() {
                whole(&file, &png).map_err(wrong)?;
            }
        }
    }
    whole(&folder.join("talk.json"), &serde_json::to_string(&talk).map_err(|e| e.to_string())?).map_err(wrong)
}

/// Reads it back: the conversation, and the films of the worlds before.
pub fn read(folder: &Path) -> Result<(Talk, Vec<Vec<Value>>), String> {
    let text = |name: String| fs::read_to_string(folder.join(&name)).map_err(|e| format!("{}: {e}", folder.join(name).display()));
    let mut talk: Talk = serde_json::from_str(&text("talk.json".into())?).map_err(|e| e.to_string())?;
    for (n, what) in talk.said.iter_mut().enumerate().filter(|(_, what)| what["who"] == "picture") {
        what["png"] = text(format!("picture_{n}.txt"))?.into();
    }
    let films = (0..talk.before).map(|n| serde_json::from_str(&text(format!("film_{n}.json"))?).map_err(|e| e.to_string()));
    let films = films.collect::<Result<_, String>>()?;
    Ok((talk, films))
}

/// Written beside and then put in place, so that there is always a whole one.
fn whole(file: &Path, text: &str) -> std::io::Result<()> {
    let beside = file.with_extension("new");
    fs::write(&beside, text)?;
    fs::rename(beside, file)
}

#[test]
fn what_is_written_is_read_back() {
    let talks = std::env::temp_dir().join(format!("talks-test-{}", std::process::id()));
    let folder = new_folder(&talks, "hand/from_above/boxes/phone");
    let talk = |open| Talk {
        open, name: "a".into(), choice: Choice::default(), process: 1, scene: "hand/from_above/boxes/phone".into(), busy: true, goal: None, before: 1,
        said: vec![serde_json::json!({ "who": "you", "text": "hej" }), serde_json::json!({ "who": "picture", "png": "AAAA" })],
        memory: serde_json::json!({ "grip": 0.1 + 0.2 }), fixed: vec!["above.ts".into()], world: Value::Null,
    };
    write(&folder, talk(true), &[vec![serde_json::json!({ "t": 0.5 })]]).unwrap();
    assert_eq!(newest(&talks), Some(folder.clone()));
    let (read, films) = read(&folder).unwrap();
    assert_eq!((read.said, read.memory), (talk(true).said, talk(true).memory));
    assert_eq!(films[0][0]["t"], 0.5);
    write(&folder, talk(false), &[]).unwrap();
    assert_eq!(newest(&talks), None, "it was left");
    assert_eq!(all(&talks)[0]["about"]["text"], "hej");
    fs::remove_dir_all(talks).unwrap();
}
