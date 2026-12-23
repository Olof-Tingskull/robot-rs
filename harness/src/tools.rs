//! What the model can do: run a script, write a function, read one, start the world anew, and hand in the finished
//! list. The tools are given to its program the way such programs want them (MCP: JSON-RPC over HTTP).

use std::fs;
use std::sync::atomic::Ordering;

use functions::recipes::{self, Recipe};
use functions::{Library, Shown, library, lock};
use scripts::benchmarks::{self, Benchmark};
use scripts::data_folder;
use serde::Deserialize;
use serde_json::{Map, Value, json};

use crate::session::Harness;

#[derive(Deserialize)]
#[serde(tag = "name", content = "arguments", rename_all = "snake_case")]
enum Tool {
    RunScript { what: String, code: String },
    WriteFunction { what: String, file: String, code: String, folder_is: Option<String> },
    Read { places: Vec<String> },
    ResetWorld {},
    Finish { steps: Vec<Step> },
}

#[derive(Deserialize)]
struct Step {
    call: String,
    #[serde(default)]
    with: Map<String, Value>,
}

/// What the tools together are called.
pub const NAME: &str = "robot";

pub fn names() -> Vec<String> {
    list().as_array().into_iter().flatten().filter_map(|tool| Some(tool["name"].as_str()?.to_string())).collect()
}

fn list() -> Value {
    let tool = |name: &str, words: &str, takes: Value, needs: &[&str]| {
        json!({ "name": name, "description": words, "inputSchema": { "type": "object", "properties": takes, "required": needs } })
    };
    let text = |words: &str| json!({ "type": "string", "description": words });
    let what = "A few plain words for the person who watches, in the language of their latest message (English if they have written none): what this is to do.";
    json!([
        tool("run_script", "Runs a TypeScript script in the living world, which goes on from where it was. Gives what it printed, and the pictures and charts it showed.",
            json!({ "what": text(what), "code": text("The script, with its imports.") }), &["what", "code"]),
        tool("write_function", "Writes a file in the library, with one or more exported functions. Its types are checked first.",
            json!({ "what": text(what), "file": text("Its place, for example 'take/roll.ts': in the folder where the next one would look for it."),
                "code": text("The whole file. Its first line is a comment: in one short sentence what it is for."),
                "folder_is": text("Only for a new folder: in one short sentence what belongs in it.") }), &["what", "file", "code"]),
        tool("read", "Reads in the library. A folder: how each function in it is called and what it does. A file: all of it.",
            json!({ "places": { "type": "array", "items": { "type": "string" }, "description": "For example ['hand', 'take', 'edge/edge.ts']." } }), &["places"]),
        tool("reset_world", "Starts the world anew, as it was at first. `memory` is emptied.", json!({}), &[]),
        tool("finish", "The finished list of functions. It is done from the start in a new world and judged; if it goes clean it is kept as the way to do this.",
            json!({ "steps": { "type": "array", "items": { "type": "object", "properties": {
                "call": text("The function's name."), "with": { "type": "object", "description": "Its numbers by name, if other than its own." } }, "required": ["call"] } } }), &["steps"]),
    ])
}

/// Answers one line of JSON-RPC. Nothing, if it wants no answer.
pub fn answer(harness: &Harness, asked: &Value) -> Option<Value> {
    let id = asked.get("id")?;
    let result = match asked["method"].as_str().unwrap_or_default() {
        "initialize" => json!({
            "protocolVersion": asked["params"]["protocolVersion"], "capabilities": { "tools": {} },
            "serverInfo": { "name": NAME, "version": "1" },
        }),
        "ping" => json!({}),
        "tools/list" => json!({ "tools": list() }),
        "tools/call" => {
            let done = Tool::deserialize(&asked["params"]).map_err(|e| e.to_string()).and_then(|tool| tool.carry_out(harness));
            if let Some(session) = harness.session().as_mut() {
                session.settle();
            }
            let (content, wrong) = done.unwrap_or_else(|wrong| (vec![json!({ "type": "text", "text": wrong })], true));
            json!({ "content": content, "isError": wrong })
        }
        other => {
            let wrong = json!({ "code": -32601, "message": format!("there is no '{other}'") });
            return Some(json!({ "jsonrpc": "2.0", "id": id, "error": wrong }));
        }
    };
    Some(json!({ "jsonrpc": "2.0", "id": id, "result": result }))
}

const CLOSED: &str = "the conversation is closed";

impl Tool {
    /// Gives what it is to be told, and whether it went wrong.
    fn carry_out(self, harness: &Harness) -> Result<(Vec<Value>, bool), String> {
        let _one_at_a_time = harness.working.lock().unwrap_or_else(|e| e.into_inner());
        let text = |text: String| Ok((vec![json!({ "type": "text", "text": text })], false));
        match self {
            Tool::RunScript { what, code } => {
                let (world, mut memory, stop, at) = {
                    let mut session = harness.session();
                    let session = session.as_mut().ok_or(CLOSED)?;
                    let at = session.say("script", json!({ "what": what, "code": code }));
                    (session.world.clone(), session.memory.clone(), session.stop.clone(), at)
                };
                let (shown, result) = match library::check("script.ts", &code) {
                    Ok(()) => functions::run(&world, &Library::load()?, &code, &mut memory, &stop),
                    Err(wrong) => (Shown::default(), Err(wrong)),
                };
                let _ = fs::remove_file(library::folder().join("script.ts"));
                let mut said = shown.text;
                if let Err(wrong) = &result {
                    said += &format!("It went wrong: {wrong}\n");
                }
                said += &format!("The time is now {:.2} s.", lock(&world).time());
                let mut session = harness.session();
                let session = session.as_mut().ok_or(CLOSED)?;
                session.memory = memory;
                session.said[at]["result"] = json!(said);
                session.said[at]["failed"] = json!(result.is_err());
                let mut content = vec![json!({ "type": "text", "text": said })];
                for png in shown.pictures.iter().map(|png| base64(png)) {
                    session.say("picture", json!({ "png": png }));
                    content.push(json!({ "type": "image", "data": png, "mimeType": "image/png" }));
                }
                Ok((content, result.is_err()))
            }
            Tool::WriteFunction { what, file, code, folder_is } => {
                let (fixed, at) = {
                    let mut session = harness.session();
                    let session = session.as_mut().ok_or(CLOSED)?;
                    (session.fixed.clone(), session.say("function", json!({ "what": what, "file": file, "code": code })))
                };
                let result = write_function(&fixed, &file, &code, folder_is.as_deref());
                if let Some(session) = harness.session().as_mut() {
                    session.said[at]["result"] = json!(result.as_ref().unwrap_or_else(|wrong| wrong));
                    session.said[at]["failed"] = json!(result.is_err());
                }
                text(result?)
            }
            Tool::Read { places } => {
                let library = Library::load()?;
                text(places.iter().map(|place| library.read(place)).collect::<Result<Vec<_>, _>>()?.join("\n"))
            }
            Tool::ResetWorld {} => {
                let mut session = harness.session();
                let session = session.as_mut().ok_or(CLOSED)?;
                session.new_world()?;
                session.say("reset", json!({}));
                text("The world is as it was at first.".into())
            }
            Tool::Finish { steps } => text(finish(harness, steps.into_iter().map(|step| (step.call, step.with)).collect())?),
        }
    }
}

fn write_function(fixed: &std::collections::BTreeSet<String>, file: &str, code: &str, folder_is: Option<&str>) -> Result<String, String> {
    let file = file.trim_start_matches("./").trim_start_matches("library/");
    let small = |name: &str| !name.is_empty() && name.chars().all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_');
    let (folder, name) = file.rsplit_once('/').unwrap_or_default();
    if !folder.split('/').all(small) || !name.strip_suffix(".ts").is_some_and(small) {
        return Err("a file lies in a folder and is called something like 'take/roll.ts': small letters, digits and _".into());
    }
    if fixed.contains(file) {
        return Err(format!("{file} was there before, and other things are taken with it: write a new file"));
    }
    if library::purpose(code).is_none() {
        return Err("the first line must say what the file is for: '// Rolling a round thing along the table.'".into());
    }
    let within = library::folder().join("library").join(folder);
    let is_new = library::about(folder).is_none();
    if is_new {
        let about = folder_is.ok_or(format!("there is no folder '{folder}'. Use one there is, or say with folder_is what belongs in it"))?;
        fs::create_dir_all(&within).and_then(|()| fs::write(within.join(library::ABOUT), about)).map_err(|e| e.to_string())?;
    }
    let path = library::folder().join("library").join(file);
    let before = fs::read_to_string(&path).ok();
    let written = library::check(&format!("library/{file}"), code).and_then(|()| {
        let library = Library::load()?;
        library.one_of_each()?;
        Ok(format!("Written. Import it from './library/{file}'."))
    });
    if written.is_err() {
        // As it was: a file that is wrong would stop every other script.
        let _ = before.map_or_else(|| fs::remove_file(&path), |text| fs::write(&path, text));
        if is_new {
            let _ = fs::remove_file(within.join(library::ABOUT)).and_then(|()| fs::remove_dir(&within));
        }
    }
    written
}

/// Does the list from the start in a new world, judges it, and keeps it if it is clean.
fn finish(harness: &Harness, recipe: Recipe) -> Result<String, String> {
    let (scene, world, stop, at) = {
        let mut session = harness.session();
        let session = session.as_mut().ok_or(CLOSED)?;
        session.new_world()?;
        let at = session.say("finish", json!({ "steps": recipe }));
        (session.scene.clone(), session.world.clone(), session.stop.clone(), at)
    };
    let library = Library::load()?;
    let judged = recipes::follow(&world, &library, &recipe, &stop).and_then(|()| {
        let folder = recipes::save(&world, &data_folder())?;
        Ok(benchmarks::judge(&folder)?.pop().ok_or("the test found nothing to judge: no function said what it was doing")?)
    });
    let (tag, why) = match judged {
        Ok(verdict) => (verdict.tag, verdict.why.join(", ")),
        Err(_) if stop.load(Ordering::Relaxed) => ("stopped".into(), String::new()),
        Err(wrong) => ("went wrong".into(), wrong),
    };
    let mut good_enough = tag == "clean";
    if let Some(session) = harness.session().as_mut() {
        session.said[at]["tag"] = json!(tag);
        session.said[at]["result"] = json!(why);
        if let Some(goal) = &mut session.goal {
            good_enough = goal.benchmark.rank(&tag) <= goal.benchmark.rank(goal.settle);
            goal.reached |= good_enough;
            goal.last = Some(format!("{tag}. {why}"));
            goal.told = 0;
        }
        session.said[at]["enough"] = json!(good_enough);
    }
    // Only what is better than what there is: a list of its own is not to stand in for the ordinary way without need.
    let test = Benchmark::of(lock(&world).scene().errand.is_some());
    let keep = good_enough && test.rank(&tag) < test.rank(&now(&scene, &library));
    if keep {
        recipes::keep(&scene, &recipe)?;
    }
    let kept = if keep { "The list is kept as the way to do it in this scene." } else { "It is not kept, since the way there is already does as well." };
    Ok(match good_enough {
        true if tag == "clean" => format!("Clean. {kept} One try, with everything seen exactly."),
        true => format!("Good enough: {tag}. {why}. {kept} You are done: say in a few words what the robot does, and what is left to make it clean."),
        false => format!("Not kept. The test says: {tag}. {why}"),
    })
}

/// What the test says of the list that is kept for a scene now, or of the ordinary way if none is.
fn now(scene: &str, library: &Library) -> String {
    let folder = std::env::temp_dir().join(format!("page-{}", std::process::id())).join("data");
    let judged = recipes::take(scene, library, &[])
        .and_then(|(world, gave_up)| gave_up.map_or_else(|| recipes::save(&world, &folder), Err))
        .and_then(|run| Ok(benchmarks::judge(&run)?.pop().map(|verdict| verdict.tag)));
    let _ = fs::remove_dir_all(folder);
    judged.ok().flatten().unwrap_or_default()
}

fn base64(bytes: &[u8]) -> String {
    const LETTERS: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(bytes.len() * 4 / 3 + 4);
    for three in bytes.chunks(3) {
        let n = three.iter().fold(0u32, |n, b| n << 8 | *b as u32) << (8 * (3 - three.len()));
        for i in 0..4 {
            out.push(if i <= three.len() { LETTERS[(n >> (18 - 6 * i) & 63) as usize] as char } else { '=' });
        }
    }
    out
}

#[test]
fn base64_is_as_others_write_it() {
    assert_eq!([base64(b"Man"), base64(b"Ma"), base64(b"M")], ["TWFu", "TWE=", "TQ=="]);
}

#[test]
fn what_was_there_before_is_not_changed() {
    let fixed = ["take/above.ts".to_string()].into();
    assert!(write_function(&fixed, "take/above.ts", "// x", None).unwrap_err().contains("was there before"));
    assert!(write_function(&fixed, "../robot.ts", "// x", None).unwrap_err().contains("lies in a folder"));
    assert!(write_function(&fixed, "take/new.ts", "export const a = 1;", None).unwrap_err().contains("what the file is for"));
    assert!(write_function(&fixed, "elsewhere/new.ts", "// x", None).unwrap_err().contains("folder_is"));
    // What is wrong leaves nothing behind.
    assert!(write_function(&fixed, "elsewhere/new.ts", "// x\nexport const a: string = 1;", Some("Nothing.")).is_err());
    assert!(!library::folder().join("library/elsewhere").exists());
}
