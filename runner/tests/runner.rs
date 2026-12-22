use runner::reading::{Saved, benchmarks, story};
use runner::{Runner, Scene, Systems, record};

fn runner(scene: &str, systems: &str) -> Runner {
    Runner::new(&Scene::load(scene).unwrap(), &Systems::load(systems).unwrap()).unwrap()
}

fn run(runner: &mut Runner) {
    for _ in 0..runner.steps {
        runner.step();
    }
}

fn height(r: &Runner, body: &str) -> f64 {
    r.world.body_state(r.bodies[body]).pos.z
}

#[test]
fn without_systems_nothing_moves() {
    let mut r = runner("first_steps/tower", "none");
    let before = height(&r, "ball");
    run(&mut r);
    assert_eq!(height(&r, "ball"), before);
}

#[test]
fn with_physics_the_ball_falls_and_knocks_the_tower_over() {
    let mut r = runner("first_steps/tower", "physics");
    run(&mut r);
    assert!(height(&r, "ball") < 0.05);
    assert!(height(&r, "box_3") < 0.15, "box_3 is at {}", height(&r, "box_3"));
}

#[test]
fn parts_go_where_they_are_put_and_the_door_stays_on_its_hinge() {
    let mut r = runner("first_steps/tower", "physics");
    let hinge = |r: &Runner| {
        let d = r.world.body_state(r.bodies["door"]);
        d.pos + d.quat.rotate(sim_rs::Vec3::new(0.0, -0.11, 0.0))
    };
    let before = hinge(&r);
    assert!((before.x - 0.3).abs() < 1e-9 && (before.y + 0.11).abs() < 1e-9);
    run(&mut r);
    assert!((hinge(&r) - before).len() < 0.002);
    assert!(r.world.body_state(r.bodies["door"]).quat.z.abs() > 0.02, "something should have hit the door");
}

#[test]
fn the_same_setup_goes_the_same_way() {
    let (mut a, mut b) = (runner("first_steps/tower", "physics"), runner("first_steps/tower", "physics"));
    run(&mut a);
    run(&mut b);
    for (x, y) in a.world.bodies.iter().zip(&b.world.bodies) {
        assert_eq!((x.pos.x, x.pos.y, x.pos.z), (y.pos.x, y.pos.y, y.pos.z));
    }
}

/// Runs a scene with the robot and says how high the can got and how far it was moved (m).
fn take(scene: &Scene) -> (f64, f64, f64) {
    let mut r = Runner::new(scene, &Systems::load("robot_instinct").unwrap()).unwrap();
    let can = |r: &Runner| r.world.body_state(r.bodies["can"]).pos;
    let start = can(&r);
    let mut highest = start.z;
    for _ in 0..r.steps {
        r.step();
        highest = highest.max(can(&r).z);
    }
    let end = can(&r);
    assert!((end.z - start.z).abs() < 0.002, "the can should stand on the floor again");
    (highest - start.z, end.x - start.x, end.y - start.y)
}

#[test]
fn the_robot_takes_the_can_where_it_stands() {
    for (dx, dy) in [(0.0, 0.0), (0.10, 0.0), (-0.03, 0.0), (0.0, 0.03), (0.0, 0.06), (0.0, -0.06)] {
        let mut scene = Scene::load("first_steps/take_can").unwrap();
        scene.add[1].at[0] += dx;
        scene.add[1].at[1] += dy;
        let (up, x, y) = take(&scene);
        assert!(up > 0.05, "lifted {up} m");
        assert!(x.hypot(y - 0.12) < 0.008, "put down at {x}, {y}");
    }
}

#[test]
fn what_does_not_fit_together_is_said_at_once() {
    let robot = Systems::load("robot_instinct").unwrap();
    let mut scene = Scene::load("first_steps/take_can").unwrap();
    scene.add[2].axis_angle_deg = [0.0; 4];
    assert!(Runner::new(&scene, &robot).is_err(), "the hand is turned the wrong way");
    assert!(Runner::new(&Scene::load("first_steps/tower").unwrap(), &robot).is_err(), "nothing to do for a robot");
}

#[test]
fn a_run_is_saved_whole_and_two_at_once_do_not_mix() {
    let data = std::env::temp_dir().join(format!("runner-test-{}", std::process::id()));
    let (scene, systems) = (Scene::load("first_steps/take_can").unwrap(), Systems::load("robot_instinct").unwrap());
    let a = record::run_and_save(&scene, &systems, &data).unwrap();
    let b = record::run_and_save(&scene, &systems, &data).unwrap();
    assert_ne!(a, b);
    let read = |f: &str| std::fs::read_to_string(a.join(f)).unwrap();
    let run: serde_json::Value = serde_json::from_str(&read("run.json")).unwrap();
    let pictures = run["pictures"].as_array().unwrap();
    assert_eq!(pictures.last().unwrap()["t"], 8.0);
    assert_eq!(pictures[0]["bodies"].as_array().unwrap().len(), run["bodies"].as_array().unwrap().len());
    assert!(!run["bodies"].as_array().unwrap().contains(&serde_json::Value::Null));
    assert!(pictures.iter().any(|p| p["notes"][0]["doing"] == "Lift"));
    for file in ["about.json", "scene.toml", "systems.toml", "parts/hand3.toml", "parts/can.toml"] {
        assert!(!read(file).is_empty(), "{file}");
    }
    std::fs::remove_dir_all(data).unwrap();
}

#[test]
fn a_folder_of_scenes_gives_all_scenes_in_it() {
    let all = Scene::names_in("grip");
    assert_eq!(all.len(), 44);
    assert!(all.contains(&"grip/from_side/cylinders/can".to_string()));
    assert_eq!(Scene::names_in("first_steps/tower"), ["first_steps/tower"]);
    for name in all {
        Runner::new(&Scene::load(&name).unwrap(), &Systems::load("robot_instinct").unwrap()).unwrap();
    }
}

/// Runs a scene, saves it, and gives back its folder and the tag of the benchmark.
fn judged(scene: &str, systems: &str, data: &str) -> (std::path::PathBuf, Option<String>) {
    let data = std::env::temp_dir().join(format!("runner-test-{data}-{}", std::process::id()));
    let run = record::run_and_save(&Scene::load(scene).unwrap(), &Systems::load(systems).unwrap(), &data).unwrap();
    let tag = benchmarks::judge(&run).unwrap().pop().map(|v| v.tag);
    (run, tag)
}

#[test]
fn the_benchmark_tags_a_saved_run() {
    let (run, tag) = judged("grip/from_side/cylinders/can", "robot_instinct", "clean");
    assert_eq!(tag.as_deref(), Some("clean"));
    assert!(run.join("benchmarks/grip.json").exists());
    let told = story::tell(&Saved::load(&run).unwrap(), 1.0);
    assert!(told.contains("Lift") && told.contains("thumb_3"), "{told}");

    // The same run, but with the thing left lying where it was all the time: no grip.
    let mut saved: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(run.join("run.json")).unwrap()).unwrap();
    let can = saved["bodies"].as_array().unwrap().iter().position(|b| b["name"] == "can").unwrap();
    let first = saved["pictures"][0]["bodies"][can].clone();
    for picture in saved["pictures"].as_array_mut().unwrap() {
        picture["bodies"][can] = first.clone();
    }
    std::fs::write(run.join("run.json"), saved.to_string()).unwrap();
    assert_eq!(benchmarks::judge(&run).unwrap()[0].tag, "no grip");
}

#[test]
fn a_run_without_a_robot_gets_no_tag() {
    assert_eq!(judged("first_steps/tower", "physics", "tower").1, None);
    assert_eq!(judged("grip/from_side/cylinders/can", "physics", "alone").1, None);
}
