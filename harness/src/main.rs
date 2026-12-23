//! The page: the saved runs, and a chat where Claude Code steers the robot in a living world while one watches.
//!
//! - `session`: the conversation, its world, and the Claude Code that is talked to
//! - `tools`: what that Claude can do
//! - `checkpoint`: the conversation on disk, to go on from after a restart
//! - `driver`: the model that steers, Claude or Gemini, each through its own program
//! - `make`: scenes made on the page
//!
//! cargo run --release --bin page        then open http://localhost:8782
//! Another port: `page -- 8783`.

mod checkpoint;
mod driver;
mod make;
mod session;
mod tools;

use std::collections::BTreeMap;
use std::fs;
use std::hash::{DefaultHasher, Hash, Hasher};
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::Path;

use functions::{Library, lock};
use runner::{Scene, Systems};
use runner::live::Live;
use scripts::benchmarks::{self, Benchmark};
use scripts::{data_folder, saved_runs};
use serde::Deserialize;
use serde_json::{Value, json};
use driver::Choice;
use session::Harness;

const PORT: &str = "8782";

/// `page [--tailscale] [port] [folder for the conversations]`: only this computer reaches it, and with `--tailscale` your own devices there.
fn main() {
    let (flags, words): (Vec<String>, Vec<String>) = std::env::args().skip(1).partition(|word| word == "--tailscale");
    let mut words = words.into_iter();
    let port = words.next().unwrap_or(PORT.into());
    let talks = words.next().map_or(data_folder().join("talks"), Into::into);
    let listener = TcpListener::bind(format!("127.0.0.1:{port}")).expect("the port is taken: is the page already running?");
    println!("http://localhost:{port}");
    let mut names = vec!["localhost".to_string(), "127.0.0.1".into()];
    let also = if flags.is_empty() { None } else { tailscale() }.and_then(|at| match TcpListener::bind(format!("{at}:{port}")) {
        Ok(listener) => {
            println!("http://{at}:{port}");
            names.push(at);
            Some(listener)
        }
        Err(wrong) => {
            eprintln!("not on Tailscale: {wrong}");
            None
        }
    });
    let here = Here { hosts: names.iter().map(|name| format!("{name}:{port}")).collect(), port, secret: secret(), harness: Harness::new(talks) };
    std::thread::scope(|threads| {
        // Beside the answering: the model asks for its tools before it has started.
        threads.spawn(|| {
            if let Err(wrong) = here.harness.go_on_from_checkpoint(&here.tools()) {
                eprintln!("could not go on from the checkpoint: {wrong}");
            }
        });
        if let Some(also) = also {
            let here = &here;
            threads.spawn(move || {
                for stream in also.incoming().flatten() {
                    threads.spawn(|| here.answer(stream));
                }
            });
        }
        for stream in listener.incoming().flatten() {
            threads.spawn(|| here.answer(stream));
        }
    });
}

/// This computer's address on Tailscale, if that is on. Only asked for: nothing there is changed.
fn tailscale() -> Option<String> {
    ["tailscale", "/usr/local/bin/tailscale", "/opt/homebrew/bin/tailscale", "/Applications/Tailscale.app/Contents/MacOS/Tailscale"].iter().find_map(|tool| {
        let said = std::process::Command::new(tool).args(["ip", "-4"]).output().ok()?;
        let at = String::from_utf8(said.stdout).ok()?.lines().next()?.trim().to_string();
        at.parse::<std::net::Ipv4Addr>().is_ok().then_some(at)
    })
}

struct Here {
    port: String,
    /// What it may be asked for by: name and port.
    hosts: Vec<String>,
    /// Part of the address of Claude's tools, so that only the Claude started here finds them.
    secret: String,
    harness: Harness,
}

struct Request {
    method: String,
    path: String,
    body: Vec<u8>,
    /// What it has of this already, by the mark it was given with it.
    has: Option<String>,
    /// It is to be packed: it can be, and comes from another device, for which every byte is slow.
    packed: bool,
}

const LARGEST: usize = 4_000_000;

impl Here {
    /// The address of Claude's tools.
    fn tools(&self) -> String {
        format!("http://127.0.0.1:{}/mcp/{}", self.port, self.secret)
    }

    fn answer(&self, mut stream: TcpStream) {
        let Some(request) = self.read(&stream) else { return };
        let json = |value: Value| Some(("application/json", value.to_string().into_bytes()));
        let answer = match (request.method.as_str(), request.path.split('?').next().unwrap_or_default()) {
            ("GET", "/") => fs::read(Path::new(env!("CARGO_MANIFEST_DIR")).join("web/page.html")).ok().map(|page| ("text/html", page)),
            ("GET", "/icon.svg") => Some(("image/svg+xml", include_bytes!("../web/icon.svg").to_vec())),
            ("GET", "/favicon.ico") => Some(("image/png", include_bytes!("../web/icon.png").to_vec())), // for a browser that takes no svg
            ("GET", "/tree") => json(tree(&data_folder())),
            ("GET", "/live") => json(self.live(&request.path)),
            ("GET", "/benchmarks") => json(benchmarks()),
            ("GET", "/talks") => json(json!(checkpoint::all(&self.harness.talks))),
            ("GET", "/models") => json(driver::models()),
            ("GET", "/library") => Library::load().ok().and_then(|library| json(library.told())),
            ("GET", "/things") => json(json!(make::things())),
            ("GET", path) if path.starts_with("/scene/") => still(&path[7..]).and_then(json),
            ("GET", path) => run_file(path).map(|file| ("application/json", file)),
            ("POST", path) => {
                let asked = serde_json::from_slice(&request.body).unwrap_or(Value::Null);
                if path == format!("/mcp/{}", self.secret) {
                    match tools::answer(&self.harness, &asked) {
                        Some(answer) => json(answer),
                        None => Some(("", Vec::new())),
                    }
                } else {
                    json(self.post(path, &asked).unwrap_or_else(|wrong| json!({ "wrong": wrong })))
                }
            }
            _ => None,
        };
        let (kind, body) = answer.as_ref().map(|(kind, body)| (*kind, body.as_slice())).unwrap_or_default();
        let mark = format!("\"{:x}\"", { let mut hash = DefaultHasher::new(); body.hash(&mut hash); hash.finish() });
        let has_it = request.method == "GET" && !body.is_empty() && request.has.as_ref() == Some(&mark);
        let status = match &answer {
            Some(_) if has_it => "304 Not Modified",
            Some(("", _)) => "202 Accepted", // it was told something, and asked nothing
            Some(_) => "200 OK",
            None if request.path.starts_with("/mcp/") => "405 Method Not Allowed",
            None => "404 Not Found",
        };
        const WORTH_IT: usize = 1000;
        let packed = (request.packed && !has_it && body.len() > WORTH_IT).then(|| pack(body));
        let (body, how) = match &packed {
            _ if has_it => (&[][..], ""),
            Some(packed) => (packed.as_slice(), "Content-Encoding: gzip\r\n"),
            None => (body, ""),
        };
        let head = format!(
            "HTTP/1.1 {status}\r\nContent-Type: {kind}; charset=utf-8\r\nContent-Length: {}\r\n{how}ETag: {mark}\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n",
            body.len()
        );
        let _ = stream.write_all(head.as_bytes()).and_then(|()| stream.write_all(body));
    }

    /// Reads a request. None for one that another site's page sent: it must be asked for by this address, and what is posted must
    /// say that it is JSON, which another site may not without asking first.
    fn read(&self, stream: &TcpStream) -> Option<Request> {
        let mut from = BufReader::new(stream.take(LARGEST as u64));
        let mut line = String::new();
        from.read_line(&mut line).ok()?;
        let mut words = line.split_whitespace().map(String::from);
        let (method, path) = (words.next()?, words.next()?);
        let mut heads = BTreeMap::new();
        loop {
            let mut line = String::new();
            from.read_line(&mut line).ok()?;
            let Some((name, value)) = line.split_once(':') else { break };
            heads.insert(name.to_lowercase(), value.trim().to_string());
        }
        let host = heads.get("host")?;
        let ours = self.hosts.contains(host);
        let is_json = heads.get("content-type").is_some_and(|kind| kind.starts_with("application/json"));
        if !ours || method == "POST" && !is_json {
            return None;
        }
        let long = heads.get("content-length").and_then(|n| n.parse().ok()).unwrap_or(0).min(LARGEST);
        let mut body = vec![0; long];
        from.read_exact(&mut body).ok()?;
        let is_far = stream.peer_addr().is_ok_and(|from| !from.ip().is_loopback());
        let packed = is_far && heads.get("accept-encoding").is_some_and(|how| how.contains("gzip"));
        Some(Request { method, path, body, has: heads.remove("if-none-match"), packed })
    }

    fn post(&self, path: &str, asked: &Value) -> Result<Value, String> {
        let text = |name: &str| asked[name].as_str().ok_or(format!("'{name}' is missing"));
        let wish = || make::Wish::deserialize(&asked["scene"]).map_err(|e| e.to_string());
        let choice = || Choice::deserialize(&asked["choice"]).map_err(|e| e.to_string());
        match path {
            "/scene/look" => return make::look(&wish()?),
            "/scene/save" => return Ok(json!({ "scene": make::save(&wish()?, text("name")?)? })),
            "/live/open" => self.harness.open(text("scene")?, choice()?, &self.tools()),
            "/live/again" => self.harness.again(text("talk")?, &self.tools()),
            "/live/model" => self.harness.change(choice()?, &self.tools()),
            "/live/close" => {
                self.harness.close();
                Ok(())
            }
            "/live/say" => self.harness.session().as_mut().ok_or("no world is open")?.tell(text("text")?),
            "/live/test" => self.harness.session().as_mut().ok_or("no world is open")?.test(text("benchmark")?, text("settle")?),
            "/live/stop" => self.harness.session().as_mut().ok_or("no world is open")?.interrupt(),
            _ => Err("there is no such thing to do".into()),
        }?;
        Ok(json!({}))
    }

    /// `/live?world=0&from=120&said=4`: what is new since then. The worlds are one after another: a new one after every reset.
    fn live(&self, path: &str) -> Value {
        const AT_MOST: usize = 600;
        let number = |name: &str| {
            let mut given = path.split(['?', '&']).filter_map(|one| one.split_once('='));
            given.find(|(n, _)| *n == name).and_then(|(_, value)| value.parse::<usize>().ok()).unwrap_or(0)
        };
        let session = self.harness.session();
        let Some(session) = session.as_ref() else { return Value::Null };
        let (nth, from) = (number("world"), number("from"));
        let live = lock(&session.world);
        // A film from before the scene was changed cannot be shown with the bodies there are now: it is passed over.
        let count = |film: &mut dyn Iterator<Item = &Value>| film.next().and_then(|p| p["bodies"].as_array().map(Vec::len));
        let fits = |film: &[Value]| count(&mut film.iter()) == count(&mut live.pictures());
        let pictures: Vec<&Value> = match session.before.get(nth) {
            Some(film) if !fits(film) => Vec::new(),
            Some(film) => film.iter().skip(from).take(AT_MOST).collect(),
            None => live.pictures().skip(from).take(AT_MOST).collect(),
        };
        // This world is over, and all of it has been given: on to the next.
        let over = session.before.get(nth).is_some_and(|film| !fits(film) || from + pictures.len() >= film.len());
        json!({
            "id": session.id,
            "scene": session.scene,
            "choice": session.choice,
            "task": live.scene().task,
            "errand": live.scene().errand,
            "bodies": if nth + from == 0 { live.picture(None).map(|(bodies, _)| bodies).unwrap_or_default() } else { Value::Null },
            "pictures": pictures,
            "over": over,
            "said": session.said.iter().skip(number("said")).collect::<Vec<_>>(),
            "talked": session.said.len(),
            "busy": session.busy,
        })
    }
}

fn pack(body: &[u8]) -> Vec<u8> {
    let mut packed = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::default());
    packed.write_all(body).and_then(|()| packed.finish()).expect("writing to memory cannot fail")
}

fn secret() -> String {
    let mut bytes = [0u8; 16];
    fs::File::open("/dev/urandom").and_then(|mut file| file.read_exact(&mut bytes)).expect("no randomness to be had");
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

/// `/run/<scene>/<run>`: what happened in that run, and `/calls/<scene>/<run>`: which functions were called in it.
/// A scene's name may have folders in it.
fn run_file(path: &str) -> Option<Vec<u8>> {
    let (what, run) = path.strip_prefix('/')?.split_once('/')?;
    let file = match what {
        "run" => "run.json",
        "calls" => "calls.jsonl",
        _ => return None,
    };
    if run.contains(['\\', '%']) || run.split('/').any(|name| name.is_empty() || name.starts_with('.')) {
        return None;
    }
    fs::read(data_folder().join(run).join(file)).ok()
}

/// The tests Claude can be given, and what one may settle for in each.
fn benchmarks() -> Value {
    let levels = |b: &Benchmark| b.levels.iter().filter_map(|level| Some(json!([level.tag, level.settle?]))).collect::<Vec<_>>();
    benchmarks::ALL.iter().map(|b| json!({ "name": b.name, "settle": levels(b) })).collect()
}

/// A scene that has not been run, as it is at first.
fn still(name: &str) -> Option<Value> {
    let known = Scene::names_in("").iter().any(|scene| scene == name);
    let live = known.then(|| Live::open(name).ok()).flatten()?;
    let (bodies, picture) = live.picture(None).ok()?;
    Some(json!({ "bodies": bodies, "pictures": [picture], "task": live.scene().task, "errand": live.scene().errand }))
}

/// Every scene with its runs, the newest first: what ran, and what the benchmarks said. `test`: the one that fits what there is
/// for a robot to do in it, if there is anything.
fn tree(data: &Path) -> Value {
    let mut scenes: BTreeMap<String, Vec<Value>> = Scene::names_in("").into_iter().map(|scene| (scene, Vec::new())).collect();
    for run in saved_runs(data).into_iter().rev() {
        let (Some(scene), Some(folder)) = (run.parent().and_then(|p| p.strip_prefix(data).ok()), run.file_name()) else {
            continue;
        };
        let Some(mut about) = json_file(&run.join("about.json")) else { continue };
        if about["settings"].is_null() {
            about["settings"] = runner::systems::motors::settings(about["systems"].as_str().unwrap_or_default()).unwrap_or_default(); // a run from before they were saved
        }
        let verdicts: BTreeMap<String, Value> = fs::read_dir(run.join("benchmarks"))
            .into_iter()
            .flatten()
            .flatten()
            .filter_map(|e| Some((e.path().file_stem()?.to_string_lossy().into_owned(), json_file(&e.path())?)))
            .collect();
        let systems: Option<toml::Value> = fs::read_to_string(run.join("systems.toml")).ok().and_then(|text| toml::from_str(&text).ok());
        let hardware = systems.as_ref().and_then(|s| s.get("hardware")?.as_str());
        let is_own = Scene::load(&scene.to_string_lossy()).map_or(true, |scene| Systems::load(&scene.steered_by()).map_or(true, |own| own.hardware.as_deref() == hardware && about["systems"].as_str().is_none_or(|ran| !ran.contains('+') || ran == own.name)));
        let run = json!({ "folder": folder.to_string_lossy(), "about": about, "hardware": hardware, "own": is_own, "benchmarks": verdicts,
            "calls": run.join("calls.jsonl").exists() });
        scenes.entry(scene.to_string_lossy().into_owned()).or_default().push(run);
    }
    scenes.into_iter().map(|(scene, runs)| {
        let there = Scene::load(&scene).ok().filter(|scene| scene.robot.is_some() && (scene.task.is_some() || scene.errand.is_some()));
        let test = there.as_ref().map(|there| Benchmark::of(there.errand.is_some()).name);
        let words = there.and_then(|there| Some(there.errand?.words));
        json!({ "scene": scene, "test": test, "words": words, "runs": runs })
    }).collect()
}

fn json_file(file: &Path) -> Option<Value> {
    serde_json::from_str(&fs::read_to_string(file).ok()?).ok()
}
