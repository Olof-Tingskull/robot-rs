//! The functions: a thing taken by its recipe, the run done again from its orders, and what a script may and may not do.

use std::fs;
use std::sync::atomic::AtomicBool;
use std::sync::{Arc, Mutex};

use functions::{Library, World, library, recipes, run};
use runner::Scene;
use runner::live::Live;
use scripts::benchmarks;
use serde_json::{Value, json};

fn phone() -> World {
    Arc::new(Mutex::new(Live::open("hand/from_above/boxes/phone").unwrap()))
}

fn script(world: &World, memory: &mut Value, code: &str) -> (String, Result<(), String>) {
    let (shown, result) = run(world, &Library::load().unwrap(), code, memory, &AtomicBool::new(false));
    (shown.text, result)
}

#[test]
fn a_thing_is_taken_by_its_recipe_and_the_run_can_be_done_again() {
    let data = std::env::temp_dir().join(format!("functions-test-{}", std::process::id())).join("data");
    let library = Library::load().unwrap();
    let run = recipes::save(&recipes::take("hand/from_side/cylinders/can", &library, &[]).unwrap().0, &data).unwrap();
    assert_eq!(benchmarks::judge(&run).unwrap()[0].tag, "clean");
    let about: Value = serde_json::from_str(&fs::read_to_string(run.join("about.json")).unwrap()).unwrap();
    assert_eq!(about["versions"], json!({ "function runner": 1, "hand3": 1, "instincts": 1, "physics": 1 }));

    let again = Live::again(&run).unwrap().save(None, &data).unwrap();
    assert!(fs::read(run.join("run.json")).unwrap() == fs::read(again.join("run.json")).unwrap(), "not the same");
}

#[test]
fn scripts_go_on_from_each_other() {
    let (world, mut memory) = (phone(), json!({}));
    let (_, first) = script(&world, &mut memory, "import { measure } from './library/hand/grip.ts';\nmemory.grip = measure();\nrun(0.5);");
    first.unwrap();
    let (printed, second) = script(&world, &mut memory, "print(memory.grip.thing, world.time());");
    second.unwrap();
    assert_eq!(printed, "phone 0.5\n");
}

#[test]
fn what_is_wrong_is_said() {
    let world = phone();
    let wrong = |code: &str| script(&world, &mut json!({}), code).1.unwrap_err();
    assert!(wrong("world.body('telephone')").contains("telephone"));
    assert!(wrong("robot.go({ to: [0, 0, 1] }); run(601)").contains("at most"));
    assert!(wrong("import { open_to } from './library/take/above.ts';\nopen_to({}, { rom: 1 });").contains("takes no 'rom'"));
    assert!(wrong("__ask('{\"do\":\"go\",\"body\":\"phone\",\"to\":[0,0,1],\"turn\":null,\"m_s\":1,\"rad_s\":1}') === 'null' || (() => { throw new Error('refused') })()").contains("refused"));
    // Nothing but the world and the hand is within reach.
    assert!(wrong("import fs from 'fs';").contains("fs"));
    script(&world, &mut json!({}), "if (typeof fetch !== 'undefined' || typeof process !== 'undefined') throw new Error('out');").1.unwrap();
}

/// The way it is to go with what is too low or too wide to take as it lies: here only the first half of it.
#[test]
fn a_book_can_be_drawn_to_the_edge_of_the_table_and_falls_if_drawn_too_far() {
    // How far its near end sticks out over the worktop's edge, and how high its middle is.
    let drawn = |out: f64| {
        let world: World = Arc::new(Mutex::new(Live::open("hand/from_edge/book").unwrap()));
        let code = format!(
            "import {{ measure }} from './library/hand/grip.ts';
            import {{ flat_hand }} from './library/edge/edge.ts';
            import {{ draw_round }} from './library/edge/draw.ts';
            const end = (name) => Math.max(...world.body(name).corners.map((c) => c[0])), edge = 0.15;
            const grip = measure(); flat_hand(grip); draw_round(grip, {{ out: {out} }}); run(0.5);
            print(end('book') - edge, world.body('book').at[2]);"
        );
        let (printed, result) = script(&world, &mut json!({}), &code);
        result.unwrap();
        printed.split_whitespace().map(|n| n.trim_matches(',').parse().unwrap()).collect::<Vec<f64>>()
    };
    let near = drawn(0.05);
    assert!((near[0] - 0.05).abs() < 0.01 && near[1] > 0.01, "it sticks out over the edge and lies there: {near:?}");
    let far = drawn(0.13);
    assert!(far[1] < -0.1, "it falls to the floor: {far:?}");
}

#[test]
fn a_script_can_be_broken_off() {
    let (world, stop) = (phone(), AtomicBool::new(true));
    let (_, result) = run(&world, &Library::load().unwrap(), "while (true) world.time();", &mut json!({}), &stop);
    assert!(result.is_err());
}

#[test]
fn every_thing_has_a_recipe_of_functions_that_are_there() {
    let library = Library::load().unwrap();
    library.one_of_each().unwrap();
    for name in Scene::names_in("hand").into_iter().chain(Scene::names_in("arm")).chain(Scene::names_in("hand_and_arm")) {
        let task = Scene::load(&name).unwrap().task;
        let recipe = match recipes::of(&name, task.as_ref(), &[]) {
            Err(wrong) if wrong.contains("no ordinary way yet") => continue, // the chopstick and the table knife
            recipe => recipe.unwrap(),
        };
        for (function, _) in recipe {
            assert!(library.file_of(&function).is_some(), "{function}, for {name}");
        }
    }
}

/// Only where `deno` is installed; elsewhere this says nothing.
#[test]
fn the_types_are_right() {
    for file in Library::load().unwrap().files() {
        let source = fs::read_to_string(library::folder().join("library").join(file)).unwrap();
        library::check(&format!("library/{file}"), &source).unwrap();
        assert!(library::purpose(&source).is_some(), "{file} does not say what it is for");
        assert!(library::about(file.rsplit_once('/').unwrap().0).is_some(), "nor does the folder of {file}");
    }
}

#[test]
fn what_happened_can_be_looked_at_afterwards() {
    let world = recipes::take("hand/from_side/cylinders/can", &Library::load().unwrap(), &[]).unwrap().0;
    let before = functions::lock(&world).time();
    let code = "
        import { happened, track } from './library/look/see.ts';
        const all = happened('can'), lifted = all.find(one => one.what === 'table no longer touches');
        const rows = track('can', { every: 0.1, against: 'palm' });
        print(all.some(one => one.what.startsWith('thumb')), lifted.t > 1, ['Close', 'Lift'].includes(world.doing(lifted.t)), rows.length > 20, Math.max(...rows.filter(r => r.doing === 'Carry').map(r => r.thumb)) > 1);
        chart(rows, { panels: [['x', 'y', 'z'], 'tilt'], marks: all });
        pictures({ from: ['side', 'top', [1, 1, 1]], t: [-0.1, 0, 0.1].map(d => lifted.t + d), speed: ['can'], trail: ['palm'], hide: ['little'] });";
    let (shown, result) = run(&world, &Library::load().unwrap(), code, &mut json!({}), &AtomicBool::new(false));
    result.unwrap();
    assert_eq!(shown.text, "true true true true true\n");
    assert_eq!(shown.pictures.len(), 2);
    assert!(shown.pictures.iter().all(|png| png.starts_with(b"\x89PNG") && png.len() < 1_500_000), "too large to be sent");
    assert_eq!(functions::lock(&world).time(), before, "looking took time");
    if let Some(folder) = std::env::var_os("SHOW") {
        for (n, png) in shown.pictures.iter().enumerate() {
            fs::write(std::path::Path::new(&folder).join(format!("shown_{n}.png")), png).unwrap();
        }
    }
    assert!(script(&world, &mut json!({}), "pictures({ t: world.times() })").1.unwrap_err().contains("at most"));
}
