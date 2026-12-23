//! One conversation: a living world, and the model that steers it (`driver`) through the tools in `tools.rs`.

use std::collections::BTreeSet;
use std::io::Read;
use std::path::PathBuf;
use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};

use functions::{Library, World, library, lock};
use runner::Scene;
use runner::live::Live;
use scripts::benchmarks::Benchmark;
use serde_json::{Value, json};

use crate::checkpoint::{self, Talk};
use crate::driver::{Choice, Driver, Ears, Heard, Start};

pub struct Session {
    /// Another for every conversation, and after a restart.
    pub id: u32,
    pub scene: String,
    pub world: World,
    /// The films of the worlds before this one: what was done before each reset.
    pub before: Vec<Vec<Value>>,
    pub memory: Value,
    /// Everything that was said and done, in order, for the page.
    pub said: Vec<Value>,
    pub busy: bool,
    /// The test that was given as the task, if one was.
    pub goal: Option<Goal>,
    /// Breaks off the script that is running.
    pub stop: Arc<AtomicBool>,
    /// The files of the library that were there from the start: they are not to be changed.
    pub fixed: BTreeSet<String>,
    pub choice: Choice,
    /// How many times it has reached for a tool that is not the robot's, since it was last spoken to.
    astray: usize,
    driver: Option<Driver>,
    /// The name the model's program knows the conversation by.
    name: String,
    /// Where it is written down (`checkpoint`), and the world as it was after the last tool that was done: `Live::so_far`.
    folder: PathBuf,
    settled: Value,
}

/// A benchmark to pass, and the least that is good enough.
#[derive(Clone)]
pub struct Goal {
    pub benchmark: &'static Benchmark,
    pub settle: &'static str,
    pub reached: bool,
    /// What the last try got.
    pub last: Option<String>,
    /// How many times the model has been told to go on since it last handed something in or was spoken to.
    pub told: usize,
}

/// So many times in a row the model is told to go on without handing anything in. Then a person has to say something. GUESS
const TOLD_AT_MOST: usize = 3;

/// The one conversation there is, if any.
#[derive(Clone)]
pub struct Harness {
    /// The folder where conversations are written down.
    pub talks: PathBuf,
    session: Arc<Mutex<Option<Session>>>,
    /// Held while a tool works: one at a time.
    pub working: Arc<Mutex<()>>,
}

impl Harness {
    pub fn new(talks: PathBuf) -> Self {
        Self { talks, session: Arc::default(), working: Arc::default() }
    }

    pub fn session(&self) -> MutexGuard<'_, Option<Session>> {
        self.session.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// A new world and a new conversation, in place of the one before. `tools`: the address the model finds its tools at.
    pub fn open(&self, scene: &str, choice: Choice, tools: &str) -> Result<(), String> {
        let live = Live::open(scene)?;
        to_do(live.scene())?;
        self.close();
        let session = Session {
            id: 0,
            scene: scene.into(),
            settled: live.so_far(),
            world: Arc::new(Mutex::new(live)),
            before: Vec::new(),
            memory: json!({}),
            said: Vec::new(),
            busy: false,
            goal: None,
            stop: Arc::default(),
            fixed: Library::load()?.files().map(String::from).collect(),
            choice,
            astray: 0,
            driver: None,
            name: new_name()?,
            folder: checkpoint::new_folder(&self.talks, scene),
        };
        self.begin(session, tools)
    }

    /// Goes on with the conversation that was open when this program was last stopped, if there was one.
    pub fn go_on_from_checkpoint(&self, tools: &str) -> Result<(), String> {
        checkpoint::newest(&self.talks).map_or(Ok(()), |folder| self.take_up(folder, tools))
    }

    /// Goes on with a conversation that was left, by the name of its folder.
    pub fn again(&self, talk: &str, tools: &str) -> Result<(), String> {
        let known = checkpoint::all(&self.talks).iter().any(|known| known["talk"] == talk);
        self.close();
        if known { self.take_up(self.talks.join(talk), tools) } else { Err("there is no such conversation".into()) }
    }

    fn take_up(&self, folder: PathBuf, tools: &str) -> Result<(), String> {
        let (mut talk, before) = checkpoint::read(&folder)?;
        end_left_over(talk.process, &talk.name);
        for what in &mut talk.said {
            let undone = ["script", "function", "finish"].iter().any(|who| what["who"] == *who) && what["result"].is_null();
            if undone {
                what["result"] = json!("Broken off.");
                what["failed"] = json!(true);
            }
        }
        let live = Live::from(&talk.scene, &talk.world)?;
        let time = live.time();
        let goal = talk.goal.and_then(|goal| {
            let benchmark = Benchmark::named(&goal.benchmark)?;
            let settle = benchmark.levels.iter().find(|level| level.tag == goal.settle)?.tag;
            Some(Goal { benchmark, settle, reached: goal.reached, last: goal.last, told: 0 })
        });
        let session = Session {
            id: 0,
            scene: talk.scene,
            world: Arc::new(Mutex::new(live)),
            before,
            memory: talk.memory,
            said: talk.said,
            busy: false,
            goal,
            stop: Arc::default(),
            fixed: talk.fixed.into_iter().collect(),
            choice: talk.choice,
            astray: 0,
            driver: None,
            name: talk.name,
            folder,
            settled: talk.world,
        };
        self.begin(session, tools)?;
        if let (true, Some(session)) = (talk.busy, self.session().as_mut()) {
            session.send_text(&format!(
                "The program was restarted while you worked, and goes on from the last checkpoint: the world is at {time:.2} s, and it and \
                 `memory` are as they were after your last tool call that was finished. One that was going on was not done. Go on.",
            ))?;
            session.say("back", json!({}));
            session.keep();
        }
        Ok(())
    }

    /// Another model, or another effort, in the same conversation. Another company only before anything is said.
    pub fn change(&self, choice: Choice, tools: &str) -> Result<(), String> {
        let mut session = {
            let mut there = self.session();
            let session = there.as_ref().ok_or("no world is open")?;
            if session.busy {
                return Err("it is working: stop it first".into());
            }
            if session.choice.who != choice.who && !session.said.is_empty() {
                return Err(format!("a conversation begun with {} goes on with it: start over to change", session.choice.who.name()));
            }
            there.take().ok_or("no world is open")?
        };
        if let Some(driver) = &mut session.driver {
            driver.end();
        }
        if session.choice.who != choice.who || session.said.is_empty() {
            session.name = new_name()?;
        }
        session.choice = choice;
        self.begin(session, tools)
    }

    /// Starts the model for a conversation, and makes it the one there is. If it does not start, the conversation says why.
    fn begin(&self, mut session: Session, tools: &str) -> Result<(), String> {
        let words = session.words()?;
        let started = Driver::start(&Start {
            choice: &session.choice,
            words: &words,
            tools,
            talk: &session.name,
            again: !session.said.is_empty(),
        });
        let (driver, ears) = match started {
            Ok(both) => both,
            Err(wrong) => {
                session.driver = None;
                if session.said.is_empty() {
                    return Err(wrong);
                }
                session.say("wrong", json!({ "text": wrong }));
                *self.session() = Some(session);
                return Ok(());
            }
        };
        let process = driver.process();
        if session.id == 0 {
            session.id = process;
        }
        session.name = driver.talk.clone();
        session.driver = Some(driver);
        session.keep();
        *self.session() = Some(session);
        let harness = self.clone();
        std::thread::spawn(move || harness.listen(process, ears));
        Ok(())
    }

    /// Hears what the model says until it is gone.
    fn listen(&self, process: u32, mut ears: Ears) {
        let is_it = |session: &&mut Session| session.driver.as_ref().is_some_and(|driver| driver.process() == process);
        while let Some(heard) = ears.hear() {
            let mut session = self.session();
            let Some(session) = session.as_mut().filter(is_it) else { return };
            match heard {
                Heard::Said(text) => {
                    session.say("claude", json!({ "text": text }));
                }
                Heard::More(text) => {
                    match session.said.last_mut().filter(|last| last["who"] == "claude") {
                        Some(last) => last["text"] = json!(format!("{}{text}", last["text"].as_str().unwrap_or_default())),
                        None => drop(session.say("claude", json!({ "text": text }))),
                    }
                    continue;
                }
                Heard::Astray if !session.stop.load(Ordering::Relaxed) && session.astray < TOLD_AT_MOST => {
                    session.astray += 1;
                    let text = "That is not one of the robot's tools, and nothing else can be used here. Go on with the robot's tools.";
                    session.busy = session.driver.as_mut().is_some_and(|driver| driver.tell(text).is_ok());
                }
                Heard::Astray => session.busy = false,
                Heard::Stopped(how) => {
                    session.busy = false;
                    match how {
                        _ if session.stop.load(Ordering::Relaxed) => {}
                        Ok(()) => session.go_on(),
                        Err(wrong) => drop(session.say("wrong", json!({ "text": wrong }))),
                    }
                }
            }
            session.keep();
        }
        let why = ears.why();
        if let Some(session) = self.session().as_mut().filter(is_it) {
            session.busy = false;
            session.driver = None;
            session.say("wrong", json!({ "text": format!("{} is no longer running. {why}", session.choice.who.name()) }));
            session.keep();
        }
    }

    pub fn close(&self) {
        if let Some(mut session) = self.session().take() {
            session.stop.store(true, Ordering::Relaxed);
            if let Some(driver) = &mut session.driver {
                driver.end();
            }
            session.busy = false;
            session.write_down(false);
        }
    }
}

impl Session {
    /// Writes something down for the page, and where in the film it was.
    pub fn say(&mut self, who: &str, mut what: Value) -> usize {
        what["who"] = json!(who);
        what["film"] = json!([self.before.len(), lock(&self.world).pictures().len() - 1]);
        self.said.push(what);
        self.said.len() - 1
    }

    /// What the model is told at the start.
    fn words(&self) -> Result<String, String> {
        let (library, live) = (Library::load()?, lock(&self.world));
        let (words, to_do) = to_do(live.scene())?;
        Ok(format!(
            "{}\n# The world\n\nThe task: {}\nEvery name there is: {}\n\n# What a script can reach (robot.d.ts)\n\n{}\n# The library (./library/)\n{}",
            [include_str!("words.md"), words].join("\n"),
            to_do,
            live.list()["parts"],
            std::fs::read_to_string(library::folder().join("robot.d.ts")).map_err(|e| e.to_string())?,
            library.tree(),
        ))
    }

    /// Gives the model a benchmark as its task. `settle`: the worst tag that is good enough.
    pub fn test(&mut self, benchmark: &str, settle: &str) -> Result<(), String> {
        let benchmark = Benchmark::named(benchmark).ok_or("there is no such test")?;
        let level = benchmark.levels.iter().find(|level| level.tag == settle).ok_or("the test has no such level")?;
        let words = level.settle.ok_or("that is nothing to settle for")?;
        let tags: Vec<&str> = benchmark.levels.iter().map(|level| level.tag).collect();
        let text = format!(
            "Your task is to pass the test '{}'.\n\n{}\nWhat it can say, the best first: {}. Good enough is '{settle}' or better ({words}). \
             Call finish for every try you believe in: you are told what the test found, and go on from there until it is good enough. \
             Here you do not stop after five ways.",
            benchmark.name, benchmark.goal, tags.join(", "),
        );
        self.stop.store(false, Ordering::Relaxed);
        self.send_text(&text)?;
        self.goal = Some(Goal { benchmark, settle: level.tag, reached: false, last: None, told: 0 });
        self.say("test", json!({ "what": benchmark.name, "settle": words, "text": benchmark.goal }));
        self.keep();
        Ok(())
    }

    /// The model has stopped by itself. If the test is not passed, it is told to go on.
    fn go_on(&mut self) {
        let Some(goal) = self.goal.as_mut().filter(|goal| !goal.reached && goal.told < TOLD_AT_MOST) else { return };
        goal.told += 1;
        let last = goal.last.clone().map_or("You have not handed in a try yet.".into(), |last| format!("The last try: {last}."));
        let text = format!("The test is not passed. {last} Go on, with another way if this one leads nowhere, and call finish.");
        if self.send_text(&text).is_ok() {
            self.say("on", json!({}));
        }
    }

    fn send_text(&mut self, text: &str) -> Result<(), String> {
        self.driver.as_mut().ok_or("the model is not running: start over, or pick one again")?.tell(text)?;
        self.busy = true;
        Ok(())
    }

    /// From the person to the model.
    pub fn tell(&mut self, text: &str) -> Result<(), String> {
        if let Some(goal) = &mut self.goal {
            goal.told = 0;
        }
        self.stop.store(false, Ordering::Relaxed);
        self.astray = 0;
        self.send_text(text)?;
        self.say("you", json!({ "text": text }));
        self.keep();
        Ok(())
    }

    /// A tool is done: from here one can go on.
    pub fn settle(&mut self) {
        self.settled = lock(&self.world).so_far();
        self.keep();
    }

    /// Writes the conversation down, to go on from if this program is stopped.
    fn keep(&self) {
        self.write_down(true);
    }

    fn write_down(&self, open: bool) {
        if self.said.is_empty() && !open {
            let _ = std::fs::remove_dir_all(&self.folder); // nothing was said: nothing to keep
            return;
        }
        let talk = Talk {
            open,
            name: self.name.clone(),
            choice: self.choice.clone(),
            process: self.driver.as_ref().map_or(0, Driver::process),
            scene: self.scene.clone(),
            said: self.said.clone(),
            busy: self.busy,
            goal: self.goal.as_ref().map(|goal| checkpoint::Goal {
                benchmark: goal.benchmark.name.into(),
                settle: goal.settle.into(),
                reached: goal.reached,
                last: goal.last.clone(),
            }),
            memory: self.memory.clone(),
            fixed: self.fixed.iter().cloned().collect(),
            before: self.before.len(),
            world: self.settled.clone(),
        };
        if let Err(wrong) = checkpoint::write(&self.folder, talk, &self.before) {
            eprintln!("the conversation could not be written down: {wrong}");
        }
    }

    pub fn interrupt(&mut self) -> Result<(), String> {
        self.stop.store(true, Ordering::Relaxed);
        self.driver.as_mut().ok_or("the model is not running")?.interrupt()
    }

    /// Everything from the start. The film of what was goes on being shown.
    pub fn new_world(&mut self) -> Result<(), String> {
        let film = lock(&self.world).pictures().cloned().collect();
        let live = Live::open(&self.scene)?;
        self.settled = live.so_far();
        self.world = Arc::new(Mutex::new(live));
        self.before.push(film);
        self.memory = json!({});
        Ok(())
    }
}

/// What there is to do in a scene, and the words that go with that robot.
fn to_do(scene: &Scene) -> Result<(&'static str, Value), String> {
    match (&scene.task, &scene.errand) {
        (Some(task), _) => Ok((include_str!("words_hand.md"), json!(task))),
        (_, Some(errand)) => Ok((include_str!("words_arm.md"), json!(errand))),
        _ => Err("there is nothing to do in this scene".into()),
    }
}

/// A name for a conversation (a UUID). Gemini gives its own.
fn new_name() -> Result<String, String> {
    let mut bytes = [0u8; 16];
    std::fs::File::open("/dev/urandom").and_then(|mut file| file.read_exact(&mut bytes)).map_err(|e| e.to_string())?;
    (bytes[6], bytes[8]) = (bytes[6] & 0x0f | 0x40, bytes[8] & 0x3f | 0x80);
    let hex: String = bytes.iter().map(|b| format!("{b:02x}")).collect();
    Ok(format!("{}-{}-{}-{}-{}", &hex[..8], &hex[8..12], &hex[12..16], &hex[16..20], &hex[20..]))
}

/// Ends the Claude Code of a program that was stopped, if it is still there (Gemini's ends by itself): two must not speak in the same conversation.
fn end_left_over(process: u32, name: &str) {
    let process = process.to_string();
    let runs = Command::new("ps").args(["-p", &process, "-o", "command="]).output();
    if runs.is_ok_and(|out| String::from_utf8_lossy(&out.stdout).contains(name)) {
        let _ = Command::new("kill").arg(&process).status();
    }
}
