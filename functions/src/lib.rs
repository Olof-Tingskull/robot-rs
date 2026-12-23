//! Runs the functions: TypeScript (`library`), in the same program as the physics. What a function can reach is said in
//! `robot.d.ts`: it can look at everything, and order nothing but the hand. A new one can be written and run while a world lives.
//!
//! - `library`: the functions as files, and what is known of each
//! - `typescript`: takes the types away, so that it can be run
//! - `recipes` (and `recipes.toml`, `recipes/`): how each thing is taken: which functions are called, in which order

pub mod library;
pub mod recipes;
mod typescript;

use std::cell::RefCell;
use std::rc::Rc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use math::Vec3;
use rquickjs::prelude::Func;
use rquickjs::{CatchResultExt, Context, Module, Runtime};
use runner::live::{Live, Order, Wanted};
use scripts::chart::{self, Chart};
use scripts::draw::{self, Moment, View};
use scripts::image::Image;
use serde::Deserialize;
use serde_json::{Value, json};

pub use library::Library;

/// A living world, that others may look at while a script steers it.
pub type World = Arc<Mutex<Live>>;

pub fn lock(world: &World) -> MutexGuard<'_, Live> {
    world.lock().unwrap_or_else(|e| e.into_inner())
}

/// What a script asks, besides the orders. `prelude.js` makes `robot.d.ts` of these.
#[derive(Deserialize)]
#[serde(tag = "ask", rename_all = "lowercase", deny_unknown_fields)]
enum Ask {
    Time,
    List,
    Look { name: String, t: Option<f64> },
    Press { by: String, on: String, t: Option<f64> },
    Doing { t: Option<f64> },
    Times { from: f64, to: f64, every: f64 },
    Chart(Chart),
    Pictures(Pictures),
    Run { seconds: f64 },
    Arrive,
    Way(Wanted),
    Called { name: String, with: Value },
    Returned,
    Print { text: String },
}

/// See `pictures` in `robot.d.ts`.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Pictures {
    views: Vec<View>,
    times: Vec<f64>,
    words: Vec<String>,
    hide: Vec<String>,
    trail: Vec<String>,
    speed: Vec<String>,
    forces: bool,
}

/// What a script has shown to whoever wrote it.
#[derive(Default)]
pub struct Shown {
    pub text: String,
    /// As PNG.
    pub pictures: Vec<Vec<u8>>,
}

/// So many sheets and charts one script may show.
const MOST_SHOWN: usize = 6;
/// A body's speed is drawn as how far it goes in this time.
const SPEED_S: f64 = 0.1;

/// One script may take so long, in the world and on the clock. The clock only stops what never ends: it must not decide how
/// something goes on a computer that has much to do.
const LONGEST_S: f64 = 600.0;
const LONGEST: Duration = Duration::from_secs(1200);

/// Runs a script. `memory`: what scripts keep from one to the next. Gives what it showed, and what went wrong if anything did.
pub fn run(world: &World, library: &Library, script: &str, memory: &mut Value, stop: &AtomicBool) -> (Shown, Result<(), String>) {
    let printed = Rc::new(RefCell::new(Shown::default()));
    let result = run_script(world, library, script, memory, stop, &printed);
    lock(world).returned_from_all(); // also from those that were broken off
    (printed.take(), result)
}

fn run_script(
    world: &World,
    library: &Library,
    script: &str,
    memory: &mut Value,
    stop: &AtomicBool,
    printed: &Rc<RefCell<Shown>>,
) -> Result<(), String> {
    let script = typescript::read("script.ts", script)?.code;
    let wrong = |e: rquickjs::Error| e.to_string();
    let runtime = Runtime::new().map_err(wrong)?;
    runtime.set_loader(library.clone(), library.clone());
    // The runtime lives only in here, but asks for what lives for ever.
    let (began, from_s) = (Instant::now(), lock(world).time());
    std::thread::scope(|_| {
        let halt = Arc::new(AtomicBool::new(false));
        let context = Context::full(&runtime).map_err(wrong)?;
        let answer = {
            let (world, printed, halt) = (world.clone(), printed.clone(), halt.clone());
            let stop: *const AtomicBool = stop;
            move |line: String| {
                // SAFETY: the context, and this with it, is gone before `run_script` returns.
                let stopped = unsafe { &*stop }.load(Ordering::Relaxed);
                if stopped {
                    halt.store(true, Ordering::Relaxed);
                }
                let answer = if stopped { Err("stopped".into()) } else { answer(&world, &printed, from_s, &line) };
                answer.unwrap_or_else(|wrong| json!({ "wrong": wrong })).to_string()
            }
        };
        runtime.set_interrupt_handler(Some(Box::new(move || halt.load(Ordering::Relaxed) || began.elapsed() > LONGEST)));
        context.with(|js| {
            let caught = |e: rquickjs::CaughtError| e.to_string();
            js.globals().set("__ask", Func::from(answer)).map_err(wrong)?;
            js.eval::<(), _>(include_str!("prelude.js")).catch(&js).map_err(caught)?;
            let before = format!("globalThis.memory = {memory};");
            js.eval::<(), _>(before).catch(&js).map_err(caught)?;
            let ran = Module::evaluate(js.clone(), "script.ts", script).and_then(|promise| promise.finish::<()>());
            let ran = ran.catch(&js).map_err(caught);
            let kept: Option<String> = js.eval("JSON.stringify(globalThis.memory)").unwrap_or_default();
            *memory = kept.and_then(|text| serde_json::from_str(&text).ok()).unwrap_or(json!({}));
            ran
        })
    })
}

fn answer(world: &World, printed: &RefCell<Shown>, from_s: f64, line: &str) -> Result<Value, String> {
    let asked: Value = serde_json::from_str(line).map_err(|e| e.to_string())?;
    if asked.get("do").is_some() {
        lock(world).order(Order::deserialize(&asked).map_err(|e| e.to_string())?)?;
        return Ok(Value::Null);
    }
    let mut live = lock(world);
    match Ask::deserialize(&asked).map_err(|e| e.to_string())? {
        Ask::Time => return Ok(json!(live.time())),
        Ask::List => return Ok(live.list()),
        Ask::Look { name, t } => return live.look(&name, t),
        Ask::Press { by, on, t } => return Ok(json!(live.press(&by, &on, t))),
        Ask::Doing { t } => return Ok(json!(live.doing(t))),
        Ask::Times { from, to, every } => return Ok(json!(live.times(from, to, every))),
        Ask::Chart(what) => show(printed, chart::draw(&what)?)?,
        Ask::Pictures(what) => show(printed, sheet(&live, &what)?)?,
        Ask::Run { seconds } => {
            if live.time() + seconds - from_s > LONGEST_S {
                return Err(format!("one script may go on for at most {LONGEST_S} seconds"));
            }
            live.run(seconds);
        }
        Ask::Arrive => live.arrive()?,
        Ask::Way(wanted) => return Ok(json!(live.way(&wanted)?)),
        Ask::Called { name, with } => live.called(&name, with),
        Ask::Returned => live.returned(),
        Ask::Print { text } => {
            let printed = &mut printed.borrow_mut().text;
            if printed.len() < 20_000 {
                *printed += &format!("{text}\n");
            }
        }
    }
    Ok(Value::Null)
}

fn show(shown: &RefCell<Shown>, image: Image) -> Result<(), String> {
    let pictures = &mut shown.borrow_mut().pictures;
    if pictures.len() >= MOST_SHOWN {
        return Err(format!("one script may show {MOST_SHOWN} pictures: put more on each"));
    }
    pictures.push(image.png());
    Ok(())
}

fn sheet(live: &Live, what: &Pictures) -> Result<Image, String> {
    if what.times.len() * what.views.len() > draw::MOST {
        return Err(format!("{} times from {} sides: a sheet has at most {} pictures", what.times.len(), what.views.len(), draw::MOST));
    }
    let wrong = |e: serde_json::Error| e.to_string();
    let bodies: Vec<scripts::Body> = serde_json::from_value(live.picture(None)?.0).map_err(wrong)?;
    let first = what.times.iter().copied().fold(f64::MAX, f64::min);
    let moments = what.times.iter().zip(&what.words).map(|(&t, words)| {
        let arrows = what.speed.iter().map(|name| {
            let is = &live.look(name, Some(t))?["body"];
            let vector = |of: &str| <[f64; 3]>::deserialize(&is[of]).map(|[x, y, z]| Vec3::new(x, y, z)).map_err(wrong);
            Ok((vector("at")?, vector("speed")? * SPEED_S, [25, 80, 215]))
        });
        // With one time only, its way from the start.
        let since = if what.times.len() > 1 { first } else { 0.0 };
        Ok(Moment {
            picture: serde_json::from_value::<scripts::Picture>(live.picture(Some(t))?.1).map_err(wrong)?.whole(&bodies),
            words: words.clone(),
            arrows: arrows.collect::<Result<_, String>>()?,
            trails: what.trail.iter().map(|name| live.trail(name, since, t)).collect::<Result<_, _>>()?,
        })
    });
    let moments: Vec<Moment> = moments.collect::<Result<_, String>>()?;
    draw::sheet(&bodies, &moments, &what.views, &what.hide, what.forces)
}
