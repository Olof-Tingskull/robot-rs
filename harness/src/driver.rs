//! The model that steers: Claude through Claude Code (`claude`), or Gemini through Google's Antigravity (`agy`), each a program of
//! its own on the subscription the owner is signed in to. Both are spoken to line by line, and both have the robot's tools
//! (`tools.rs`) and nothing else: no files, no terminal.
//!
//! Claude Code can be started without its own tools. Antigravity cannot: every tool of its own that asks is refused, and since it
//! reads files without asking, it is started in a cage (macOS `sandbox-exec`) where the owner's files cannot be read.

use std::io::{BufRead, BufReader, Read, Write};
use std::os::unix::process::CommandExt;
use std::path::PathBuf;
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;

use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

use crate::tools;

#[derive(Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Who {
    Claude,
    Gemini,
}

#[derive(Clone, PartialEq, Serialize, Deserialize)]
pub struct Choice {
    pub who: Who,
    pub model: String,
    pub effort: String,
}

#[derive(Deserialize)]
struct File {
    claude: Claude,
    first: Choice,
}

#[derive(Deserialize)]
struct Claude {
    models: Vec<[String; 2]>,
    efforts: Vec<String>,
}

fn file() -> File {
    toml::from_str(include_str!("../models.toml")).expect("models.toml is wrong")
}

impl Default for Choice {
    fn default() -> Self {
        file().first
    }
}

/// What there is to choose among.
pub fn models() -> Value {
    let File { claude, first } = file();
    let claude: Vec<Value> = claude.models.iter().map(|[id, name]| json!({ "id": id, "name": name, "efforts": claude.efforts })).collect();
    let gemini = gemini_models();
    json!({ "first": first, "all": [
        { "who": "claude", "name": "Claude", "models": claude },
        { "who": "gemini", "name": "Gemini", "models": gemini.as_ref().ok(), "wrong": gemini.as_ref().err() },
    ] })
}

/// `agy models` gives a line for each model and effort: "gemini-4-neon-high	Gemini Neon (High)".
fn gemini_models() -> Result<Vec<Value>, String> {
    let out = clean(&program("agy")?)?.arg("models").output().map_err(|e| e.to_string())?;
    let mut models: Vec<(String, String, Vec<String>)> = Vec::new();
    for line in String::from_utf8_lossy(&out.stdout).lines() {
        let Some((id, name)) = line.split_once('\t').filter(|(id, _)| id.starts_with("gemini")) else { continue };
        let (Some((id, effort)), Some((name, _))) = (id.rsplit_once('-'), name.split_once(" (")) else { continue };
        if !["low", "medium", "high", "xhigh"].contains(&effort) {
            continue;
        }
        match models.iter_mut().find(|(known, ..)| known == id) {
            Some((.., efforts)) => efforts.push(effort.into()),
            None => models.push((id.into(), name.trim_start_matches("Gemini ").into(), vec![effort.into()])),
        }
    }
    if models.is_empty() {
        return Err("Antigravity (`agy`) offers no models: is it signed in?".into());
    }
    let order = |effort: &String| ["low", "medium", "high", "xhigh"].iter().position(|e| e == effort);
    Ok(models.into_iter().map(|(id, name, mut efforts)| {
        efforts.sort_by_key(order);
        json!({ "id": id, "name": name, "efforts": efforts })
    }).collect())
}

/// What is heard from the model.
pub enum Heard {
    /// Something whole that it says.
    Said(String),
    /// A piece of what it is saying.
    More(String),
    /// It has stopped, since a tool was refused that is not the robot's.
    Astray,
    /// It has stopped. `Err`: with an error.
    Stopped(Result<(), String>),
}

pub struct Driver {
    who: Who,
    child: Child,
    to: Arc<Mutex<ChildStdin>>,
    /// The name its program knows the conversation by.
    pub talk: String,
    asked: u64,
}

/// The other end: what comes from it, until it is gone.
pub struct Ears {
    who: Who,
    from: BufReader<ChildStdout>,
    to: Arc<Mutex<ChildStdin>>,
    wrong: JoinHandle<String>,
    /// A tool has been refused since it last stopped.
    refused: bool,
}

/// What it is told at the start. `again`: the conversation is gone on with, else it is new.
pub struct Start<'a> {
    pub choice: &'a Choice,
    pub words: &'a str,
    pub tools: &'a str,
    pub talk: &'a str,
    pub again: bool,
}

impl Driver {
    pub fn start(start: &Start) -> Result<(Self, Ears), String> {
        let mut command = match start.choice.who {
            Who::Claude => claude(start)?,
            Who::Gemini => gemini()?,
        };
        command.process_group(0).stdin(Stdio::piped()).stdout(Stdio::piped()).stderr(Stdio::piped());
        let mut child = command.spawn().map_err(|e| format!("{} did not start: {e}", start.choice.who.name()))?;
        let (Some(to), Some(from), Some(wrong)) = (child.stdin.take(), child.stdout.take(), child.stderr.take()) else {
            return Err("the program did not start as it should".into());
        };
        let to = Arc::new(Mutex::new(to));
        let who = start.choice.who;
        let mut driver = Self { who, child, to: to.clone(), talk: start.talk.into(), asked: 0 };
        let mut ears = Ears { who, from: BufReader::new(from), to, wrong: std::thread::spawn(move || end_of(wrong)), refused: false };
        if who == Who::Gemini && let Err(wrong) = driver.meet(&mut ears, start) {
            driver.end();
            return Err(format!("Gemini did not start: {wrong}"));
        }
        Ok((driver, ears))
    }

    pub fn process(&self) -> u32 {
        self.child.id()
    }

    pub fn tell(&mut self, text: &str) -> Result<(), String> {
        match self.who {
            Who::Claude => write(&self.to, &json!({ "type": "user", "message": { "role": "user", "content": text } })),
            Who::Gemini => self.ask("session/prompt", json!({ "sessionId": self.talk, "prompt": [{ "type": "text", "text": text }] })).map(|_| ()),
        }
    }

    pub fn interrupt(&mut self) -> Result<(), String> {
        self.asked += 1;
        write(&self.to, &match self.who {
            Who::Claude => json!({ "type": "control_request", "request_id": format!("stop-{}", self.asked), "request": { "subtype": "interrupt" } }),
            Who::Gemini => json!({ "jsonrpc": "2.0", "method": "session/cancel", "params": { "sessionId": self.talk } }),
        })
    }

    /// Ends it, and what it has started itself.
    pub fn end(&mut self) {
        let _ = Command::new("kill").args(["-KILL", "--", &format!("-{}", self.child.id())]).stderr(Stdio::null()).status();
        let _ = self.child.kill();
        let _ = self.child.wait();
    }

    fn ask(&mut self, method: &str, params: Value) -> Result<u64, String> {
        self.asked += 1;
        write(&self.to, &json!({ "jsonrpc": "2.0", "id": self.asked, "method": method, "params": params }))?;
        Ok(self.asked)
    }

    /// Asks Antigravity something and waits for the answer (ACP: JSON-RPC, a line each).
    fn answer(&mut self, ears: &mut Ears, method: &str, params: Value) -> Result<Value, String> {
        let id = self.ask(method, params)?;
        loop {
            let line = ears.line().ok_or("its program ended")?;
            if line["id"] == id && line["method"].is_null() {
                return match line["error"]["message"].as_str() {
                    Some(wrong) => Err(wrong.into()),
                    None => Ok(line["result"].clone()),
                };
            }
        }
    }

    fn meet(&mut self, ears: &mut Ears, start: &Start) -> Result<(), String> {
        self.answer(ears, "initialize", json!({ "protocolVersion": 1, "clientCapabilities": {}, "clientInfo": { "name": "robot", "version": "1" } }))?;
        let mut params = json!({
            "cwd": empty_folder()?,
            "mcpServers": [{ "type": "http", "name": tools::NAME, "url": start.tools, "headers": [] }],
            "_meta": { "antigravity": { "systemPrompt": { "append": start.words }, "eagerMcpServers": [tools::NAME] } },
        });
        if start.again {
            params["sessionId"] = json!(start.talk);
            self.answer(ears, "session/resume", params)?;
        } else {
            let begun = self.answer(ears, "session/new", params)?;
            self.talk = begun["sessionId"].as_str().ok_or("it gave the conversation no name")?.into();
        }
        for (what, value) in [("model", &start.choice.model), ("thought_level", &start.choice.effort)] {
            self.answer(ears, "session/set_config_option", json!({ "sessionId": self.talk, "configId": what, "value": value }))?;
        }
        Ok(())
    }
}

impl Ears {
    /// The next that is heard. None: the program has ended.
    pub fn hear(&mut self) -> Option<Heard> {
        loop {
            let line = self.line()?;
            let heard = match self.who {
                Who::Claude => heard_from_claude(&line),
                Who::Gemini => heard_from_gemini(&line),
            };
            match heard {
                Some(Heard::Stopped(how)) => {
                    let refused = std::mem::take(&mut self.refused);
                    return Some(if refused && how.is_ok() { Heard::Astray } else { Heard::Stopped(how) });
                }
                Some(heard) => return Some(heard),
                None => {}
            }
        }
    }

    /// The last it wrote about what went wrong, when it has ended.
    pub fn why(self) -> String {
        self.wrong.join().unwrap_or_default()
    }

    /// A line that is not a question. Questions, whether a tool may be used, are answered here.
    fn line(&mut self) -> Option<Value> {
        loop {
            let mut text = String::new();
            if self.from.read_line(&mut text).ok()? == 0 {
                return None;
            }
            let Ok(line) = serde_json::from_str::<Value>(&text) else { continue };
            if self.who == Who::Claude || line["method"].is_null() || line["id"].is_null() {
                return Some(line);
            }
            let mut answer = json!({ "jsonrpc": "2.0", "id": line["id"] });
            if line["method"] == "session/request_permission" {
                let ours = is_ours(&line["params"]["toolCall"]);
                self.refused |= !ours;
                let kind = if ours { "allow_once" } else { "reject_once" };
                let option = line["params"]["options"].as_array().into_iter().flatten().find(|option| option["kind"] == kind);
                answer["result"] = json!({ "outcome": option.map_or(json!({ "outcome": "cancelled" }), |o| json!({ "outcome": "selected", "optionId": o["optionId"] })) });
            } else {
                answer["error"] = json!({ "code": -32601, "message": "not here" });
            }
            write(&self.to, &answer).ok()?;
        }
    }
}

/// Whether what Antigravity wants to use is one of the robot's tools: "mcp_robot_run_script", "robot/run_script".
fn is_ours(call: &Value) -> bool {
    let name = call["name"].as_str().or(call["title"].as_str()).unwrap_or_default();
    let name = name.trim_start_matches("mcp").trim_start_matches('_');
    let tool = name.strip_prefix(tools::NAME).map(|rest| rest.trim_start_matches(['_', '/', '.', ':']));
    tool.is_some_and(|tool| tools::names().iter().any(|known| known == tool))
}

fn heard_from_claude(line: &Value) -> Option<Heard> {
    match line["type"].as_str()? {
        "assistant" => {
            let parts = line["message"]["content"].as_array()?.iter().filter_map(|part| part["text"].as_str());
            let text = parts.filter(|text| !text.trim().is_empty()).collect::<Vec<_>>().join("\n\n");
            (!text.is_empty()).then_some(Heard::Said(text))
        }
        "result" => Some(Heard::Stopped(match line["is_error"] == true {
            true => Err(line["result"].as_str().unwrap_or("Claude Code stopped with an error").into()),
            false => Ok(()),
        })),
        _ => None,
    }
}

fn heard_from_gemini(line: &Value) -> Option<Heard> {
    if let Some(wrong) = line["error"]["message"].as_str() {
        return Some(Heard::Stopped(Err(wrong.into())));
    }
    if let Some(why) = line["result"]["stopReason"].as_str() {
        return Some(Heard::Stopped(if why == "refusal" { Err("Gemini refused to answer.".into()) } else { Ok(()) }));
    }
    let update = &line["params"]["update"];
    let text = update["content"]["text"].as_str().filter(|_| update["sessionUpdate"] == "agent_message_chunk")?;
    Some(Heard::More(text.into()))
}

fn write(to: &Mutex<ChildStdin>, line: &Value) -> Result<(), String> {
    let mut to = to.lock().unwrap_or_else(|e| e.into_inner());
    writeln!(to, "{line}").and_then(|()| to.flush()).map_err(|e| e.to_string())
}

/// Reads all of it, so that the program never waits for a reader, and keeps the end.
fn end_of(wrong: impl Read) -> String {
    let mut last = String::new();
    for line in BufReader::new(wrong).lines().map_while(Result::ok).filter(|line| !line.trim().is_empty()) {
        last = line;
    }
    last
}

// ---- The two programs ----

impl Who {
    pub fn name(self) -> &'static str {
        match self {
            Who::Claude => "Claude",
            Who::Gemini => "Gemini",
        }
    }
}

fn home() -> Result<PathBuf, String> {
    Ok(PathBuf::from(std::env::var_os("HOME").ok_or("there is no HOME")?))
}

fn path() -> Result<String, String> {
    Ok(format!("{}:/opt/homebrew/bin:/usr/local/bin:/usr/bin:/bin", home()?.join(".local/bin").display()))
}

fn program(name: &str) -> Result<PathBuf, String> {
    let found = path()?.split(':').map(|folder| PathBuf::from(folder).join(name)).find(|file| file.exists());
    found.ok_or(format!("the program '{name}' is not installed"))
}

/// Given nothing of what this program was started with: no keys, so that it runs on the subscription it is signed in to.
fn clean(program: &PathBuf) -> Result<Command, String> {
    let mut command = Command::new(program);
    command.env_clear().env("HOME", home()?).env("PATH", path()?).env("LANG", "en_US.UTF-8");
    for name in ["USER", "TMPDIR"] {
        if let Some(value) = std::env::var_os(name) {
            command.env(name, value);
        }
    }
    command.current_dir(std::env::temp_dir());
    Ok(command)
}

fn claude(start: &Start) -> Result<Command, String> {
    let servers = json!({ "mcpServers": { tools::NAME: { "type": "http", "url": start.tools } } }).to_string();
    let mut command = clean(&program("claude")?)?;
    command
        .env("MCP_TOOL_TIMEOUT", "300000")
        .args(["-p", "--verbose", "--input-format", "stream-json", "--output-format", "stream-json"])
        .args(["--tools", "", "--allowedTools", &format!("mcp__{}", tools::NAME), "--strict-mcp-config", "--mcp-config", &servers])
        .args(["--setting-sources", "", "--disable-slash-commands", "--no-chrome", "--system-prompt", start.words])
        .args(["--model", &start.choice.model, "--effort", &start.choice.effort])
        .args([if start.again { "--resume" } else { "--session-id" }, start.talk]);
    Ok(command)
}

fn gemini() -> Result<Command, String> {
    let cage = PathBuf::from("/usr/bin/sandbox-exec");
    if !cage.exists() {
        return Err("Gemini's program reads files without asking, and only on a Mac is there a way here to keep it from the owner's".into());
    }
    let home = home()?;
    let home = home.display();
    let rules = format!(
        r#"(version 1)
        (allow default)
        (deny file-read-data file-write* (subpath "/Users") (subpath "/Volumes") (subpath "/private/tmp"))
        (allow file-read-data (literal "/Users") (literal "{home}"))
        (allow file-read-data file-write* (subpath "{home}/.gemini"))"#
    );
    let mut command = clean(&cage)?;
    command
        .env("AGY_CLI_DISABLE_AUTO_UPDATE", "true")
        .current_dir(empty_folder()?)
        .args(["-p", &rules])
        .arg(program("agy")?)
        .args(["acp", "--stdio", "--include-default-customizations=false", "--sandbox", "--disable-telemetry"]);
    Ok(command)
}

fn empty_folder() -> Result<PathBuf, String> {
    let folder = std::env::temp_dir().join("robot-gemini");
    std::fs::create_dir_all(&folder).map_err(|e| e.to_string())?;
    folder.canonicalize().map_err(|e| e.to_string())
}

#[test]
fn only_the_robots_tools_are_allowed() {
    for ours in ["mcp_robot_run_script", "mcp__robot__reset_world", "robot/finish"] {
        assert!(is_ours(&json!({ "name": ours })), "{ours}");
    }
    for other in ["run_command", "read_file", "robot_delete", "mcp_other_run_script", ""] {
        assert!(!is_ours(&json!({ "name": other, "title": "robot/run_script" })), "{other}");
    }
}
