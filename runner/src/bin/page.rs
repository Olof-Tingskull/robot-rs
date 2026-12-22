//! The page that shows the runs. It only reads the data folder.
//!
//! cargo run --release --bin page        then open http://localhost:8782

use std::collections::BTreeMap;
use std::fs;
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::Path;

use runner::{record, setup};
use serde_json::{Value, json};

const ADDRESS: &str = "127.0.0.1:8782";

fn main() {
    let listener = TcpListener::bind(ADDRESS).expect("the port is taken: is the page already running?");
    println!("http://{ADDRESS}");
    for stream in listener.incoming().flatten() {
        std::thread::spawn(move || answer(stream));
    }
}

fn answer(mut stream: TcpStream) {
    let mut buffer = [0u8; 4096];
    let n = stream.read(&mut buffer).unwrap_or(0);
    let request = String::from_utf8_lossy(&buffer[..n]);
    let path = request.split_whitespace().nth(1).unwrap_or("/");
    let (kind, body) = match path {
        "/" => ("text/html", fs::read(setup::runner_folder().join("web/page.html")).ok()),
        "/tree" => ("application/json", Some(tree(&record::data_folder()).to_string().into_bytes())),
        _ => ("application/json", run_file(path)),
    };
    let status = if body.is_some() { "200 OK" } else { "404 Not Found" };
    let body = body.unwrap_or_default();
    let head = format!(
        "HTTP/1.1 {status}\r\nContent-Type: {kind}; charset=utf-8\r\nContent-Length: {}\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",
        body.len()
    );
    let _ = stream.write_all(head.as_bytes()).and_then(|()| stream.write_all(&body));
}

/// `/run/<scene>/<run>`: what happened in that run. A scene's name may have folders in it.
fn run_file(path: &str) -> Option<Vec<u8>> {
    let run = path.strip_prefix("/run/")?;
    if run.contains(['\\', '%']) || run.split('/').any(|name| name.is_empty() || name.starts_with('.')) {
        return None;
    }
    fs::read(record::data_folder().join(run).join("run.json")).ok()
}

/// Every scene that has been run, with its runs, the newest first: what ran, and what the benchmarks said.
fn tree(data: &Path) -> Value {
    let mut scenes: BTreeMap<String, Vec<Value>> = BTreeMap::new();
    for run in record::saved_runs(data).into_iter().rev() {
        let (Some(scene), Some(folder)) = (run.parent().and_then(|p| p.strip_prefix(data).ok()), run.file_name()) else {
            continue;
        };
        let Some(about) = json_file(&run.join("about.json")) else { continue };
        let verdicts: BTreeMap<String, Value> = fs::read_dir(run.join("benchmarks"))
            .into_iter()
            .flatten()
            .flatten()
            .filter_map(|e| Some((e.path().file_stem()?.to_string_lossy().into_owned(), json_file(&e.path())?)))
            .collect();
        let run = json!({ "folder": folder.to_string_lossy(), "about": about, "benchmarks": verdicts });
        scenes.entry(scene.to_string_lossy().into_owned()).or_default().push(run);
    }
    scenes.into_iter().map(|(scene, runs)| json!({ "scene": scene, "runs": runs })).collect()
}

fn json_file(file: &Path) -> Option<Value> {
    serde_json::from_str(&fs::read_to_string(file).ok()?).ok()
}
