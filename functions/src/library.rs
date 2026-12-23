//! The functions as files in folders: `library/<folder>/*.ts`. Every folder says in `about.md` what belongs in it, and every file
//! in its first line what it is for. Read when asked, so that one that was just written counts.

use std::collections::BTreeMap;
use std::fs;
use std::path::Path;
use std::process::Command;
use std::sync::Arc;

use rquickjs::loader::{ImportAttributes, Loader, Resolver};
use rquickjs::module::Declared;
use rquickjs::{Ctx, Error, Module};
use runner::systems::Version;
use serde_json::json;

use crate::typescript::{self, Script, Takes};

pub fn folder() -> &'static Path {
    Path::new(env!("CARGO_MANIFEST_DIR"))
}

/// Every file of the library by its place, "take/above.ts".
#[derive(Clone)]
pub struct Library(Arc<BTreeMap<String, (String, Script)>>);

/// What a folder is for is written in this file in it.
pub const ABOUT: &str = "about.md";

impl Library {
    pub fn load() -> Result<Self, String> {
        let mut files = BTreeMap::new();
        for (name, source) in texts("library", "ts")? {
            let script = typescript::read(&name, &source)?;
            files.insert(name, (source, script));
        }
        Ok(Self(Arc::new(files)))
    }

    /// The file a function is in.
    pub fn file_of(&self, function: &str) -> Option<&str> {
        let has = |script: &Script| script.functions.iter().any(|f| f.name == function);
        self.0.iter().find(|(_, (_, script))| has(script)).map(|(name, _)| name.as_str())
    }

    pub fn files(&self) -> impl Iterator<Item = &str> {
        self.0.keys().map(String::as_str)
    }

    /// Wrong if two functions have the same name: a recipe calls them by it.
    pub fn one_of_each(&self) -> Result<(), String> {
        let mut seen = std::collections::BTreeSet::new();
        let mut names = self.0.values().flat_map(|(_, script)| &script.functions).map(|function| &function.name);
        names.find(|name| !seen.insert(*name)).map_or(Ok(()), |twice| Err(format!("there is already a function '{twice}'")))
    }

    /// What there is, at a glance: every folder and file with what it is for, and the names of its functions.
    pub fn tree(&self) -> String {
        let (mut told, mut folder) = (String::new(), "");
        for (name, (source, script)) in self.0.iter() {
            let within = name.rsplit_once('/').map_or("", |(within, _)| within);
            if within != folder {
                folder = within;
                told += &format!("\n{folder}/  {}\n", about(folder).unwrap_or_default());
            }
            let functions: Vec<_> = script.functions.iter().map(|function| function.name.as_str()).collect();
            told += &format!("  {name}  {}\n    {}\n", purpose(source).unwrap_or_default(), functions.join(", "));
        }
        told
    }

    /// All of it, to be looked through: every folder and file with what it is for, its functions, and as it is written.
    pub fn told(&self) -> serde_json::Value {
        let file = |(name, (source, script)): (&String, &(String, Script))| {
            let (folder, functions) = (name.rsplit_once('/').map_or("", |(folder, _)| folder), script.functions.iter().map(|f| &f.name));
            json!({ "place": name, "about": purpose(source), "folder": about(folder), "functions": functions.collect::<Vec<_>>(), "source": source })
        };
        self.0.iter().map(file).collect()
    }

    /// A file as it is written, or for a folder how each function in it is called.
    pub fn read(&self, place: &str) -> Result<String, String> {
        let place = place.trim_start_matches("./").trim_start_matches("library/").trim_end_matches('/');
        if let Some((source, _)) = self.0.get(place) {
            return Ok(source.clone());
        }
        let told = self.tell(place);
        if told.is_empty() { Err(format!("there is no '{place}'. There is:\n{}", self.tree())) } else { Ok(told) }
    }

    /// Every function in a folder: how it is called, and the words above it.
    fn tell(&self, folder: &str) -> String {
        let mut told = String::new();
        let within = format!("{folder}/");
        for (name, (source, script)) in self.0.iter().filter(|(name, _)| name.starts_with(&within)) {
            told += &format!("\n// library/{name}: {}\n", purpose(source).unwrap_or_default());
            for function in &script.functions {
                told += &format!("{}\n{}\n", function.words, function.head);
            }
        }
        told
    }
}

/// What runs the functions, as it was built. The functions are its content: another function is no other version.
pub fn runner_version() -> Version {
    const RUNS: &[(&str, &str)] =
        runner::built_from!["functions/src/lib.rs", "functions/src/library.rs", "functions/src/typescript.rs", "functions/src/prelude.js"];
    Version::of("function runner", RUNS)
}

/// What a file is for: the comment it begins with.
pub fn purpose(source: &str) -> Option<String> {
    let lines: Vec<_> = source.lines().map_while(|line| line.strip_prefix("//")).map(str::trim).collect();
    let words = lines.join(" ");
    (!words.is_empty()).then(|| words.split_once(". Every number is").map_or(words.clone(), |(first, _)| format!("{first}.")))
}

/// What a folder is for.
pub fn about(within: &str) -> Option<String> {
    let words = fs::read_to_string(folder().join("library").join(within).join(ABOUT)).ok()?;
    Some(words.trim().to_string())
}

/// The files of one kind in a folder and the folders in it, by their places seen from there.
fn texts(within: &str, kind: &str) -> Result<BTreeMap<String, String>, String> {
    let from = folder().join(within);
    let (mut files, mut folders) = (BTreeMap::new(), vec![from.clone()]);
    while let Some(folder) = folders.pop() {
        let Ok(entries) = fs::read_dir(&folder) else { continue };
        for path in entries.flatten().map(|entry| entry.path()) {
            if path.is_dir() {
                folders.push(path);
            } else if path.extension().is_some_and(|e| e == kind) {
                let source = fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
                files.insert(path.strip_prefix(&from).unwrap_or(&path).to_string_lossy().into_owned(), source);
            }
        }
    }
    Ok(files)
}

/// What is wrong with the types in a text that would lie at this place, seen from this folder. Nothing is said if `deno` is not
/// installed: it then shows when it is run.
pub fn check(at: &str, source: &str) -> Result<(), String> {
    let file = folder().join(at);
    if fs::read_to_string(&file).ok().as_deref() != Some(source) {
        fs::write(&file, source).map_err(|e| format!("{}: {e}", file.display()))?;
    }
    let said = Command::new("deno").args(["check", "--quiet", "--no-lock", at]).current_dir(folder()).env("NO_COLOR", "1").output();
    match said {
        Ok(said) if !said.status.success() => {
            let here = format!("file://{}/", folder().display());
            Err(String::from_utf8_lossy(&said.stderr).replace(&here, ""))
        }
        _ => Ok(()),
    }
}

// ---- What an `import` in a script finds ----

impl Resolver for Library {
    fn resolve<'js>(&mut self, _: &Ctx<'js>, base: &str, name: &str, _: Option<ImportAttributes<'js>>) -> rquickjs::Result<String> {
        // Seen from the file that asks: a script lies beside the library, and says './library/take/above.ts'.
        let mut place: Vec<&str> = base.split('/').collect();
        place.pop();
        for part in name.split('/') {
            match part {
                "." => {}
                ".." => drop(place.pop()),
                _ => place.push(part),
            }
        }
        let place = place.join("/");
        let is_there = place.strip_prefix("library/").is_some_and(|file| self.0.contains_key(file));
        if is_there { Ok(place) } else { Err(Error::new_resolving(base, name)) }
    }
}

impl Loader for Library {
    fn load<'js>(&mut self, js: &Ctx<'js>, name: &str, _: Option<ImportAttributes<'js>>) -> rquickjs::Result<Module<'js, Declared>> {
        let (_, script) = self.0.get(name.trim_start_matches("library/")).ok_or_else(|| Error::new_loading(name))?;
        // Every exported function is put in a wrapping that writes down its calls.
        let mut code = script.code.clone();
        for function in &script.functions {
            let takes = function.takes.iter().map(|takes| match takes {
                Takes::One(name) => json!({ "name": name }),
                Takes::Named(named) => json!({ "named": named }),
            });
            code += &format!("\n{0} = __called(\"{0}\", {1}, {0});", function.name, json!(takes.collect::<Vec<_>>()));
        }
        Module::declare(js.clone(), name, code)
    }
}
