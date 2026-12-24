use runner::{Runner, Scene, Systems, record};
use scripts::{Saved, benchmarks, story};

fn runner(scene: &str, systems: &str) -> Runner {
    Runner::new(&Scene::load(scene).unwrap(), &Systems::load(systems).unwrap()).unwrap()
}

fn run(runner: &mut Runner) {
    for _ in 0..runner.steps {
        runner.step();
    }
}

fn height(r: &Runner, body: &str) -> f64 {
    r.state.world.body_state(r.state.bodies[body]).pos.z
}

#[test]
fn without_systems_nothing_moves() {
    let mut r = runner("physics/tower", "none");
    let before = height(&r, "ball");
    run(&mut r);
    assert_eq!(height(&r, "ball"), before);
}

#[test]
fn with_physics_the_ball_falls_and_knocks_the_tower_over() {
    let mut r = runner("physics/tower", "physics");
    run(&mut r);
    assert!(height(&r, "ball") < 0.05);
    assert!(height(&r, "box_3") < 0.15, "box_3 is at {}", height(&r, "box_3"));
}

#[test]
fn parts_go_where_they_are_put_and_the_door_stays_on_its_hinge() {
    let mut r = runner("physics/tower", "physics");
    let hinge = |r: &Runner| {
        let d = r.state.world.body_state(r.state.bodies["door"]);
        d.pos + d.quat.rotate(sim_rs::Vec3::new(0.0, -0.11, 0.0))
    };
    let before = hinge(&r);
    assert!((before.x - 0.3).abs() < 1e-9 && (before.y + 0.11).abs() < 1e-9);
    run(&mut r);
    assert!((hinge(&r) - before).len() < 0.002);
    assert!(r.state.world.body_state(r.state.bodies["door"]).quat.z.abs() > 0.02, "something should have hit the door");
}

#[test]
fn the_same_setup_goes_the_same_way() {
    let (mut a, mut b) = (runner("physics/tower", "physics"), runner("physics/tower", "physics"));
    run(&mut a);
    run(&mut b);
    for (x, y) in a.state.world.bodies.iter().zip(&b.state.world.bodies) {
        assert_eq!((x.pos.x, x.pos.y, x.pos.z), (y.pos.x, y.pos.y, y.pos.z));
    }
}

/// Runs a scene with the robot and says how high the can got and how far it was moved (m).
fn take(scene: &Scene) -> (f64, f64, f64) {
    let mut r = Runner::new(scene, &Systems::load("robot_instinct").unwrap()).unwrap();
    let can = |r: &Runner| r.state.world.body_state(r.state.bodies["can"]).pos;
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
        let mut scene = Scene::load("physics/take_can").unwrap();
        scene.add[0].at[0] += dx;
        scene.add[0].at[1] += dy;
        let (up, x, y) = take(&scene);
        assert!(up > 0.05, "lifted {up} m");
        assert!(x.hypot(y - 0.12) < 0.008, "put down at {x}, {y}");
    }
}

#[test]
fn what_does_not_fit_together_is_said_at_once() {
    let robot = Systems::load("robot_instinct").unwrap();
    let mut scene = Scene::load("physics/take_can").unwrap();
    scene.robot.as_mut().unwrap().axis_angle_deg = [0.0; 4];
    assert!(Runner::new(&scene, &robot).is_err(), "the hand is turned the wrong way");
    assert!(Runner::new(&Scene::load("physics/tower").unwrap(), &robot).is_err(), "nothing to do for a robot");
}

#[test]
fn a_run_is_saved_whole_and_two_at_once_do_not_mix() {
    let data = std::env::temp_dir().join(format!("runner-test-{}", std::process::id()));
    let (scene, systems) = (Scene::load("physics/take_can").unwrap(), Systems::load("robot_instinct").unwrap());
    let a = record::run_and_save(&scene, &systems, &data).unwrap();
    let b = record::run_and_save(&scene, &systems, &data).unwrap();
    assert_ne!(a, b);
    let read = |f: &str| std::fs::read_to_string(a.join(f)).unwrap();
    let run: serde_json::Value = serde_json::from_str(&scripts::unpacked(&a).unwrap()).unwrap();
    let pictures = run["pictures"].as_array().unwrap();
    assert_eq!(pictures.last().unwrap()["t"], 8.0);
    assert_eq!(pictures[0]["bodies"].as_array().unwrap().len(), run["bodies"].as_array().unwrap().len());
    assert!(!run["bodies"].as_array().unwrap().contains(&serde_json::Value::Null));
    assert!(pictures.iter().any(|p| p["notes"][0]["doing"] == "Lift"));
    for file in ["about.json", "scene.toml", "systems.toml", "parts/hand3.toml", "parts/can.toml"] {
        assert!(!read(file).is_empty(), "{file}");
    }
    let about: serde_json::Value = serde_json::from_str(&read("about.json")).unwrap();
    assert_eq!(about["versions"], serde_json::json!({ "physics": 1, "robot hand3": 1, "brain instinct": 1 }));

    // Another physics has been there since: it gets the next number, and the same one keeps its own.
    let book = data.join("versions.json");
    let known = std::fs::read_to_string(&book).unwrap();
    std::fs::write(&book, known.replace(r#""physics":["#, r#""physics":["another","#)).unwrap();
    let c = record::run_and_save(&scene, &systems, &data).unwrap();
    let about: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(c.join("about.json")).unwrap()).unwrap();
    assert_eq!(about["versions"], serde_json::json!({ "physics": 2, "robot hand3": 1, "brain instinct": 1 }));
    std::fs::remove_dir_all(data).unwrap();
}

/// A new file in the physics or the robot must count when their versions are told apart.
#[test]
fn every_file_of_a_system_counts_in_its_version() {
    for (folder, files) in [("simulation/src", runner::systems::physics::PHYSICS), ("robot/src", runner::systems::robot::BRAIN)] {
        for entry in std::fs::read_dir(runner::setup::part_file(folder)).unwrap().flatten() {
            let name = format!("{folder}/{}", entry.file_name().to_string_lossy());
            let counts = files.iter().any(|(file, _)| *file == name);
            assert!(counts || !name.ends_with(".rs") || name.ends_with("main.rs"), "{name} is missing where its system says what it is made of");
        }
    }
}

#[test]
fn a_folder_of_scenes_gives_all_scenes_in_it() {
    let all = Scene::names_in("hand");
    assert_eq!(all.len(), 49);
    assert!(all.contains(&"hand/from_side/cylinders/can".to_string()));
    assert_eq!(Scene::names_in("physics/tower"), ["physics/tower"]);
    // The whole robot does the hand's scenes once more, and has two of its own: the rampage and the fridge.
    let whole = Scene::names_in("hand_and_arm");
    assert_eq!(whole.len(), 46);
    assert!(whole.contains(&"hand_and_arm/rampage".to_string()));
    for name in all.into_iter().filter(|name| !name.contains("from_edge")) { // the built-in brain takes nothing from the edge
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
    let (run, tag) = judged("hand/from_side/cylinders/can", "robot_instinct", "clean");
    assert_eq!(tag.as_deref(), Some("clean"));
    assert!(run.join("benchmarks/grip.json").exists());
    let told = story::tell(&Saved::load(&run).unwrap(), 1.0);
    assert!(told.contains("Lift") && told.contains("thumb_3"), "{told}");

    // The same run, but with the thing left lying where it was all the time: no grip.
    let mut saved: serde_json::Value = serde_json::from_str(&scripts::unpacked(&run).unwrap()).unwrap();
    let can = saved["bodies"].as_array().unwrap().iter().position(|b| b["name"] == "can").unwrap();
    let first = saved["pictures"][0]["bodies"][can].clone();
    for picture in saved["pictures"].as_array_mut().unwrap() {
        picture["bodies"][can] = first.clone();
    }
    std::fs::write(run.join(scripts::RUN), scripts::pack(saved.to_string().as_bytes())).unwrap();
    assert_eq!(benchmarks::judge(&run).unwrap()[0].tag, "no grip");
}

#[test]
fn a_run_without_a_robot_gets_no_tag() {
    assert_eq!(judged("physics/tower", "physics", "tower").1, None);
    assert_eq!(judged("hand/from_side/cylinders/can", "physics", "alone").1, None);
}

/// Other motors and faults are the run's settings: the systems stay the versions they are.
#[test]
fn settings_change_no_version() {
    let of = |systems: &str| {
        let runner = Runner::new(&Scene::load("arm/mug").unwrap(), &Systems::load(systems).unwrap()).unwrap();
        runner.systems.iter().map(|system| system.version()).map(|version| (version.name, version.made_of)).collect::<Vec<_>>()
    };
    assert!(of("arm_real") == of("arm_real+lean+rough-2+physics=rough"));
    let set = runner::settings::settings("arm_real+lean+late+play-2+physics=light").unwrap();
    assert_eq!(set, serde_json::json!({ "motors": "lean", "faults": "late + play, lot 2", "physics": "light" }));
}

#[test]
fn the_world_is_unlike_what_the_robot_thinks_of_it() {
    let of = |name: &str| {
        let live = runner::live::Live::open(&format!("arm/mug@{name}")).unwrap();
        let state = &live.runner.state;
        let id = state.bodies["mug_1"];
        (state.world.bodies[id].mass(), state.world.bodies[id].material.friction, state.thought_kg(id).unwrap(), state.thought_friction(id))
    };
    let (as_said, rough) = (of("arm_real"), of("arm_real+physics=rough"));
    let near = |a: f64, b: f64, most: f64| a != b && (a / b - 1.0).abs() <= most;
    assert!(near(rough.0, as_said.0, 0.2) && near(rough.1, as_said.1, 0.3), "{rough:?} {as_said:?}");
    assert!((rough.2 - as_said.0).abs() < 1e-12 && rough.3 == as_said.1);
    assert_eq!(rough, of("arm_real+physics=rough"));
    assert!(rough != of("arm_real+physics=rough-2"));
    assert!(runner::live::Live::open("arm/mug@arm_real+physics=nonsense").is_err());
}

#[test]
fn other_motors_are_as_strong_and_as_heavy_as_they_are() {
    let robot = |name: &str| Systems::load(name).unwrap().robot_text().unwrap().parse::<toml::Table>().unwrap();
    let of = |robot: &toml::Table, kind: &str, name: &str, key: &str| {
        robot[kind].as_array().unwrap().iter().find(|one| one["name"].as_str() == Some(name)).unwrap()[key].as_float().unwrap()
    };
    let (own, drawn, lean) = (robot("arm_hand"), robot("arm_hand+drawn"), robot("arm_hand+lean+late"));
    for joint in ["turn", "shoulder", "upper_twist", "elbow", "fore_twist", "wrist_bend", "wrist_side"] {
        assert_eq!(of(&own, "servo", joint, "max_torque"), of(&drawn, "servo", joint, "max_torque"));
    }
    assert_eq!(of(&lean, "servo", "turn", "max_torque"), 17.0);
    assert!((of(&own, "body", "body", "mass") - of(&lean, "body", "body", "mass") - 0.475).abs() < 1e-9);
}

#[test]
fn a_motor_does_nothing_in_its_dead_zone_and_goes_a_little_wrong_by_chance() {
    use runner::systems::hardware::motors::{Motors, Wear};
    let joints = ["turn", "shoulder", "upper_twist", "elbow", "fore_twist", "wrist_bend", "wrist_side"].map(String::from);
    let goes = |name: &str, told: &[f64]| {
        let (real, mut wear) = (Motors::load(name, &joints, &[]).unwrap().unwrap(), Wear::default());
        told.iter().map(|degrees| real.reached(&mut wear, &[], [(degrees.to_radians(), 0.0); 7], 0.1).1[3].0.to_degrees()).collect::<Vec<_>>()
    };
    let near = |is: Vec<f64>, to: [f64; 3], most: f64| is.iter().zip(to).all(|(is, to)| (is - to).abs() <= most);
    assert!(near(goes("arm_real+dead", &[1.0, 1.05, 1.3]), [1.0, 1.0, 1.3], 1e-9));
    let told = [1.0, 1.0, 1.0];
    let wrong = goes("arm_real+wander", &told);
    assert!(near(wrong.clone(), told, 0.2) && wrong[0] != wrong[1], "{wrong:?}");
    assert_eq!(wrong, goes("arm_real+wander", &told));
    assert!(runner::live::Live::open("arm/mug@arm_real+nonsense").is_err());
}
