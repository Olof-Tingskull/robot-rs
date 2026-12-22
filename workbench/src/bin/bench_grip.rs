//! Parallel pick-and-place runner + 3D replay recorder for ALL 50 objects in `workbench/config/things.toml`
//! on the real Hand 3 (`robot/config/hand3.toml`) driven by `plan_for` + reactive `Instinct` (`robot/config/grip.toml`).
//!
//! Every object runs the full task:
//!   PreOpen → Approach → Close → Lift → Carry (12 cm) → Lower → Release → Retract
//!
//! Every run automatically saves:
//!   runs/<run_id>/manifest.json    (timestamp, version, function, settings, grades)
//!   runs/<run_id>/<object>.json    (interactive 3D replay for scrubbing & orbiting)
//!
//! Usage:
//!   cargo run --release --bin bench_grip
//!   cargo run --release --bin bench_grip -- --note "all 50 objects pick-carry-place" --iters 36

use std::path::PathBuf;
use std::time::Instant;

use workbench::recording::{
    RunCounts, RunEntry, RunManifest, SceneRecording, capture_frame, export_bodies, export_cables,
    now_stamps, slugify, version_tag, write_json,
};
use workbench::{read_feel, spawn_thing};
use workbench::{
    Body, DEFAULT_GRIP_TOML, DEFAULT_HAND_TOML, DEFAULT_RECIPES_JSON, DEFAULT_THINGS_TOML,     GraspAudit, GripConfig, Hand, Instinct, Material, ModelSpec, Phase, RecipeDb, SettleTracker,
    ThingShape, ThingSpec, TrialResult, Vec3, World, plan_for,
};

const DT: f64 = 0.001;
const G: f64 = 9.81;
const RECORD_EVERY: usize = 30; // ~33 fps replay (compact across 50 full pick-place runs)

fn object_color(shape: ThingShape, later_edge: bool) -> &'static str {
    if later_edge {
        return "#a78bfa";
    }
    match shape {
        ThingShape::Cylinder => "#34d399",
        ThingShape::Cuboid => "#60a5fa",
        ThingShape::Sphere => "#fbbf24",
    }
}

fn run_edge_one(
    spec: &ModelSpec,
    cfg: &GripConfig,
    thing: &ThingSpec,
    iters: usize,
) -> (TrialResult, SceneRecording, String) {
    let plan = workbench::plan_edge(thing);
    let slug = slugify(&thing.name);
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.solver_cfg.iterations = iters;
    workbench::spawn_edge_tabletop(&mut w);

    let obj = spawn_thing(thing, &mut w, plan.obj_pos.x, plan.obj_pos.y);
    w.bodies[obj].pos = plan.obj_pos;
    w.bodies[obj].quat = plan.obj_quat;
    let start_pos = w.bodies[obj].pos;
    let start_quat = w.bodies[obj].quat;
    let place_target = start_pos + plan.carry_offset;

    let mut hand = Hand::from_spec(
        &mut w,
        spec,
        plan.wrist_slide_start + Vec3::new(0.0, 0.0, 0.055),
        plan.slide_quat,
        0.0,
    )
    .expect("failed to spawn hand3.toml for edge");

    let mut colors = vec!["#475569", object_color(thing.shape, true)];
    colors.extend(spec.body_colors());

    let mut ctrl = workbench::EdgeController::new();
    let mut audit = GraspAudit::new(&w, obj, 0.30, 0.85);
    let mut settle = SettleTracker::default();
    let max_steps = ((ctrl.total_motion_s() + settle.max_wait_s) / DT).round() as usize;

    let mut frames = Vec::with_capacity(max_steps / RECORD_EVERY + 2);
    frames.push(capture_frame(&w, DT, 60));

    let mut peak_lift_m = 0.0_f64;
    let mut max_x_m = start_pos.x;
    let mut carry_start_q = None;

    for s in 1..=max_steps {
        let feel = read_feel(&w, &hand, obj, DT);
        let (cmd, wrist_target, quat_target) = ctrl.step(&plan, &feel, DT);
        hand.apply_command(&mut w, cmd, DT);
        hand.move_wrist_pose(&mut w, wrist_target, quat_target, DT);
        w.step(DT);

        max_x_m = max_x_m.max(w.bodies[obj].pos.x);
        if matches!(
            ctrl.phase,
            workbench::EdgePhase::Lift | workbench::EdgePhase::Carry | workbench::EdgePhase::Lower
        ) {
            peak_lift_m = peak_lift_m.max(w.bodies[obj].pos.z - start_pos.z);
            if s % 10 == 0 {
                let cq0 = *carry_start_q.get_or_insert(w.bodies[obj].quat);
                let ct = thing.measure_tilt_deg(cq0, w.bodies[obj].quat);
                audit.sample_carry(&w, &hand, obj, ct, cfg.levels.min_lift_mm * 0.001);
            }
        }
        if s % 40 == 0 && matches!(
            ctrl.phase,
            workbench::EdgePhase::EdgePinch
                | workbench::EdgePhase::Lift
                | workbench::EdgePhase::Carry
                | workbench::EdgePhase::Lower
        ) {
            audit.sample(&w, &hand, obj, DT);
        }
        let done = ctrl.phase == workbench::EdgePhase::Done && settle.step(&w, obj, DT);
        if s % RECORD_EVERY == 0 || done {
            let mut fr = capture_frame(&w, DT, 60);
            fr.feel = Some(workbench::recording::FeelOut {
                th: (feel.thumb_n * 100.0).round() * 0.01,
                fg: (feel.finger_sum() * 100.0).round() * 0.01,
                pm: (feel.palm_n * 100.0).round() * 0.01,
                slip_r: (feel.slip_ratio * 100.0).round() * 0.01,
                margin: (feel.friction_margin * 100.0).round() * 0.01,
                v_slip: (feel.slip_speed_m_s * 10000.0).round() * 0.1,
                w_slip: (feel.spin_speed_rad_s.to_degrees() * 10.0).round() * 0.1,
                bal: (feel.balance * 100.0).round() * 0.01,
                q: (feel.quality * 100.0).round() * 0.01,
            });
            frames.push(fr);
        }
        if done {
            break;
        }
    }

    let end_pos = w.bodies[obj].pos;
    let place_err_mm = (end_pos.x - place_target.x).hypot(end_pos.y - place_target.y) * 1000.0;
    let after_tilt_deg = thing.measure_tilt_deg(start_quat, w.bodies[obj].quat).unwrap_or(0.0);
    let overhang_mm = ((max_x_m + plan.obj_half_x) - workbench::EDGE_TABLE_X) * 1000.0;
    let result = TrialResult::evaluate_settled(
        thing.name.clone(),
        workbench::ApproachKind::Above,
        true,
        thing.weight_g,
        workbench::ClosingMode::AbovePinch,
        peak_lift_m * 1000.0,
        place_err_mm,
        after_tilt_deg,
        settle.is_settled,
        &audit,
        &cfg.levels,
    );
    let passed = result.grade == workbench::Grade::Clean;
    let metric = format!(
        "{} — edge overhang {:.0}mm, peak {:.0}mm, off {:.1}mm, end_z {:.0}mm, tilt {:.1}°",
        result.grade.label().to_uppercase(),
        overhang_mm,
        result.peak_lift_mm,
        result.place_err_mm,
        end_pos.z * 1000.0,
        result.after_tilt_deg,
    );
    let rec = SceneRecording {
        title: thing.name.clone(),
        desc: format!(
            "{:.0} g • edge-slide → flip → under-edge pinch → carry • it={} • dt=1 ms",
            thing.weight_g, iters
        ),
        passed,
        metric,
        frame_dt: DT * RECORD_EVERY as f64,
        force_scale: 0.012,
        tension_scale: 0.002,
        camera: (0.65, 0.35, 0.62, [0.02, 0.02, 0.04]),
        bodies: export_bodies(&w, &colors),
        cables: export_cables(&w),
        frames,
    };
    (result, rec, slug)
}

fn run_one(
    spec: &ModelSpec,
    base_cfg: &GripConfig,
    thing: &ThingSpec,
    default_iters: usize,
    recipes: Option<&RecipeDb>,
    use_ik: bool,
) -> (TrialResult, SceneRecording, String) {
    if thing.later_edge {
        return run_edge_one(spec, base_cfg, thing, default_iters);
    }
    let mut cfg = base_cfg.clone();
    let mut plan = plan_for(thing, &cfg);
    let mut iters = default_iters;
    let slug = slugify(&thing.name);
    let mut recipe_tag = "";
    if let Some(db) = recipes {
        if let Some(r) = db.get(&slug) {
            r.apply_to(&mut plan, &mut cfg);
            iters = r.iters.max(default_iters);
            recipe_tag = " · recipe";
        }
    } else if use_ik && plan.approach == workbench::ApproachKind::Above {
        let half = thing.resting_half_extents();
        let w_m = if thing.shape == ThingShape::Cylinder && !thing.standing {
            half.x * 2.0
        } else {
            half.x.min(half.y) * 2.0
        };
        workbench::ik::apply_ik_to_above_plan(spec, w_m, half.z * 2.0, &mut plan);
        recipe_tag = " · ik";
    }
    let cfg = &cfg;
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.solver_cfg.iterations = iters;
    w.add_body(Body::plane(Vec3::Z, 0.0, Material::rigid(0.6, 0.0)));

    let obj = spawn_thing(thing, &mut w, plan.obj_pos.x, plan.obj_pos.y);
    w.bodies[obj].quat = plan.obj_quat;
    let half = thing.resting_half_extents();
    let start_pos = w.bodies[obj].pos;
    let start_quat = w.bodies[obj].quat;
    let place_target = start_pos + plan.carry_offset;

    let mut hand = Hand::from_spec(&mut w, spec, plan.wrist_start, plan.wrist_quat, 0.0)
        .expect("failed to spawn hand3.toml");

    let mut colors = vec!["", object_color(thing.shape, thing.later_edge)];
    colors.extend(spec.body_colors());

    let mut instinct = Instinct::new(&plan);
    let mut audit = GraspAudit::new(
        &w,
        obj,
        cfg.timing.pre_open_s,
        cfg.timing.pre_open_s + cfg.timing.approach_s,
    );

    let max_s = cfg.timing.pre_open_s
        + cfg.timing.approach_s
        + cfg.timing.close_max_s
        + cfg.timing.lift_s
        + cfg.timing.carry_s
        + cfg.timing.lower_s
        + cfg.timing.release_s
        + cfg.timing.retract_s;
    let mut settle = SettleTracker::default();
    let max_steps = ((max_s + settle.max_wait_s) / DT).round() as usize;

    let mut frames = Vec::with_capacity(max_steps / RECORD_EVERY + 2);
    frames.push(capture_frame(&w, DT, 60));

    let mut peak_lift_m = 0.0_f64;
    let mut carry_start_q = None;

    for s in 1..=max_steps {
        let feel = read_feel(&w, &hand, obj, DT);
        let (cmd, wrist_target) = instinct.step(&plan, &feel, cfg, w.time, DT);
        hand.apply_command(&mut w, cmd, DT);
        hand.move_wrist(&mut w, wrist_target, DT);
        w.step(DT);

        let lift_now = w.bodies[obj].pos.z - start_pos.z;
        peak_lift_m = peak_lift_m.max(lift_now);
        if matches!(instinct.phase, Phase::Lift | Phase::Carry | Phase::Lower) && s % 10 == 0 {
            let c_q0 = *carry_start_q.get_or_insert(w.bodies[obj].quat);
            let ct = thing.measure_tilt_deg(c_q0, w.bodies[obj].quat);
            audit.sample_carry(&w, &hand, obj, ct, cfg.levels.min_lift_mm * 0.001);
        }

        if s % 40 == 0 {
            audit.sample(&w, &hand, obj, DT);
        }
        let done = instinct.phase == Phase::Done && settle.step(&w, obj, DT);
        if s % RECORD_EVERY == 0 || done {
            let mut fr = capture_frame(&w, DT, 60);
            fr.feel = Some(workbench::recording::FeelOut {
                th: (feel.thumb_n * 100.0).round() * 0.01,
                fg: (feel.finger_sum() * 100.0).round() * 0.01,
                pm: (feel.palm_n * 100.0).round() * 0.01,
                slip_r: (feel.slip_ratio * 100.0).round() * 0.01,
                margin: (feel.friction_margin * 100.0).round() * 0.01,
                v_slip: (feel.slip_speed_m_s * 10000.0).round() * 0.1, // mm/s
                w_slip: (feel.spin_speed_rad_s.to_degrees() * 10.0).round() * 0.1, // deg/s
                bal: (feel.balance * 100.0).round() * 0.01,
                q: (feel.quality * 100.0).round() * 0.01,
            });
            frames.push(fr);
        }
        if done {
            break;
        }
    }

    let end_pos = w.bodies[obj].pos;
    let place_err_mm = (end_pos.x - place_target.x).hypot(end_pos.y - place_target.y) * 1000.0;
    let tilt_opt = thing.measure_tilt_deg(start_quat, w.bodies[obj].quat);
    let after_tilt_deg = tilt_opt.unwrap_or(0.0);
    let peak_lift_mm = peak_lift_m * 1000.0;

    let result = TrialResult::evaluate_settled(
        thing.name.clone(),
        plan.approach,
        thing.later_edge,
        thing.weight_g,
        plan.mode,
        peak_lift_mm,
        place_err_mm,
        after_tilt_deg,
        settle.is_settled,
        &audit,
        &cfg.levels,
    );

    let cam_target = [
        plan.obj_pos.x * 0.55,
        plan.obj_pos.y + plan.carry_offset.y * 0.45,
        (half.z + plan.lift_height_m * 0.45).max(0.11),
    ];
    let cam_dist = (0.44 + half.z * 1.15).clamp(0.48, 0.78);
    let passed = result.grade == workbench::Grade::Clean;
    let metric = format!(
        "{} — peak {:.0}mm, off {:.1}mm, slip {:.1}mm, tilt {:.1}° (carry {:.1}°), shove {:.1}mm, pen {:.1}mm, gap {:.2}mm, pad {:+.2}/{:+.2}",
        result.grade.label().to_uppercase(),
        result.peak_lift_mm,
        result.place_err_mm,
        result.carry_slip_mm,
        result.after_tilt_deg,
        result.carry_tilt_deg,
        result.shove_mm,
        result.self_pen_mm,
        result.joint_gap_mm,
        result.thumb_dot,
        result.finger_dot,
    );
    let edge_tag = if thing.later_edge { " · edge-later" } else { "" };
    let desc = format!(
        "{:.0} g • {} / {}{}{} • pick → carry 12 cm → place • it={} • dt=1 ms",
        thing.weight_g,
        plan.approach.label(),
        plan.mode.label(),
        edge_tag,
        recipe_tag,
        iters
    );

    let rec = SceneRecording {
        title: thing.name.clone(),
        desc,
        passed,
        metric,
        frame_dt: DT * RECORD_EVERY as f64,
        force_scale: 0.012,
        tension_scale: 10.0,
        camera: (-0.72, 0.34, cam_dist, cam_target),
        bodies: export_bodies(&w, &colors),
        cables: export_cables(&w),
        frames,
    };

    let slug = slugify(&thing.name);
    (result, rec, slug)
}

fn parse_args() -> (String, usize, bool, bool) {
    let args: Vec<String> = std::env::args().collect();
    let mut note = String::new();
    let mut iters = 36usize;
    let mut use_recipes = false;
    let mut use_ik = false;
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--note" if i + 1 < args.len() => {
                note = args[i + 1].clone();
                i += 2;
            }
            "--iters" if i + 1 < args.len() => {
                iters = args[i + 1].parse().unwrap_or(iters);
                i += 2;
            }
            "--use-recipes" => {
                use_recipes = true;
                i += 1;
            }
            "--ik" => {
                use_ik = true;
                i += 1;
            }
            _ => i += 1,
        }
    }
    (note, iters, use_recipes, use_ik)
}

fn main() {
    let (note, iters, use_recipes, use_ik) = parse_args();
    let spec = ModelSpec::load_from_toml(DEFAULT_HAND_TOML).expect("failed to load hand3.toml");
    let cfg = GripConfig::load_from_toml(DEFAULT_GRIP_TOML).expect("failed to load grip.toml");
    let things = ThingSpec::load_from_toml(DEFAULT_THINGS_TOML).expect("failed to load things.toml");
    let recipe_db = if use_recipes {
        Some(RecipeDb::load(DEFAULT_RECIPES_JSON))
    } else {
        None
    };

    let (id_stamp, created_at, unix_s) = now_stamps();
    let mode_tag = if use_recipes { "recipes" } else if use_ik { "ik" } else { "plan" };
    let run_id = format!("{id_stamp}_all{}_{mode_tag}_it{iters}", things.len());
    let run_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("runs")
        .join(&run_id);

    // Pre-warm cached FK table once on main thread when using `--ik`.
    if use_ik {
        let mut dummy = plan_for(&things[0], &cfg);
        workbench::ik::apply_ik_to_above_plan(&spec, 0.05, 0.05, &mut dummy);
    }

    let workers = 6usize.min(things.len().max(1));
    println!(
        "=== Hand 3 Pick → Carry (12 cm) → Place — ALL {} objects ({mode_tag}, 6 threads, it={iters}, dt=1ms) ===",
        things.len()
    );
    let t0 = Instant::now();
    let outputs: Vec<(TrialResult, SceneRecording, String)> = std::thread::scope(|s| {
        let chunk_size = things.len().div_ceil(workers);
        let handles: Vec<_> = things
            .chunks(chunk_size)
            .map(|chunk| {
                let spec_ref = &spec;
                let cfg_ref = &cfg;
                let db_ref = recipe_db.as_ref();
                s.spawn(move || {
                    chunk
                        .iter()
                        .map(|t| run_one(spec_ref, cfg_ref, t, iters, db_ref, use_ik))
                        .collect::<Vec<_>>()
                })
            })
            .collect();
        handles
            .into_iter()
            .flat_map(|h| h.join().unwrap())
            .collect()
    });
    let wall_ms = t0.elapsed().as_secs_f64() * 1000.0;

    let mut entries = Vec::with_capacity(outputs.len());
    let mut results = Vec::with_capacity(outputs.len());
    for (r, rec, slug) in &outputs {
        let duration_s = (rec.frames.len().saturating_sub(1)) as f64 * rec.frame_dt;
        let path = run_dir.join(format!("{slug}.json"));
        write_json(&path, rec).expect("failed to write replay json");
        entries.push(RunEntry::from_trial(
            slug.clone(),
            r,
            duration_s,
            rec.frames.len(),
        ));
        results.push(r.clone());
    }

    let counts = RunCounts::from_trials(&results);
    let manifest = RunManifest {
        id: run_id.clone(),
        created_at,
        unix_s,
        version: version_tag(),
        function: if use_recipes {
            "recipes.json (per-object) + Instinct (strict 7-level)".to_string()
        } else {
            "plan_for (side + above) + Instinct (strict 7-level)".to_string()
        },
        model: "hand3.toml (exact hand.xml, 0.77× thumb)".to_string(),
        note: if note.is_empty() {
            if use_recipes {
                format!("all {} objects — recipes.json replay (strict 7-level)", things.len())
            } else {
                format!("all {} objects — plan_for baseline (strict 7-level)", things.len())
            }
        } else {
            note
        },
        params: format!(
            "condition=perfect · carry={:.0} mm · dt=1 ms · it={iters} · μ={:.2}",
            cfg.geometry.carry_y_m * 1000.0,
            cfg.plan.friction_guess
        ),
        wall_ms: (wall_ms * 10.0).round() * 0.1,
        counts: counts.clone(),
        entries,
    };
    write_json(run_dir.join("manifest.json"), &manifest).expect("failed to write manifest.json");

    println!(
        "{:<22} | {:<5} | {:>5} | {:<11} | {:<6} | {:>5} | {:>5} | {:>5} | {:>5} | {}",
        "object", "from", "mass", "mode", "grade", "peak", "off", "tilt", "shove", "notes"
    );
    println!("{}", "-".repeat(118));
    for r in &results {
        let from_lbl = if r.later_edge { "edge" } else { r.approach.label() };
        println!(
            "{:<22} | {:<5} | {:>3.0} g | {:<11} | {:<6} | {:>4.0}m | {:>4.0}m | {:>4.1}° | {:>4.1}m | {}",
            r.name,
            from_lbl,
            r.mass_g,
            r.mode.label(),
            r.grade.label(),
            r.peak_lift_mm,
            r.place_err_mm,
            r.after_tilt_deg,
            r.shove_mm,
            r.reason,
        );
    }
    println!("{}", "-".repeat(118));
    println!(
        "Total {}: clean={}, tilted={}, slipped={}, misplaced={}, dropped={}, gripped={}, no_grip={} | wall {:.2} s ({:.0} ms/obj)",
        counts.total,
        counts.clean,
        counts.tilted,
        counts.slipped,
        counts.misplaced,
        counts.dropped,
        counts.gripped,
        counts.no_grip,
        wall_ms / 1000.0,
        wall_ms / counts.total.max(1) as f64
    );
    println!("Saved replayable 3D run -> {}", run_dir.display());
}
