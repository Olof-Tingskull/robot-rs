//! MCP-ready JSON tool CLI for AI-driven, contact-first grasping + persistent object memory.
//!
//! Subcommands:
//!   sim_tool list
//!   sim_tool inspect <name>
//!   sim_tool probe   <name> [--pitch DEG] [--ox M] [--wz M] [--open 0..1] [--tip 0..1] [--th-min DEG] [--th-sw DEG] [--squeeze K]
//!   sim_tool run     <name> [same overrides] [--save-recipe] [--save-run] [--note "..."]
//!   sim_tool seed    (seeds config/recipes.json with currently passing side/above defaults)
//!   sim_tool trace    <name> [overrides] [--csv path.csv] [--svg path.svg]  (events + CSV + SVG plot)
//!   sim_tool ik       <gap_mm> <contact_z_mm>                               (contact-target IK)
//!   sim_tool snapshot <name> [overrides] [--t SEC] [--out shot.png]         (2x2 multi-angle PNG)
//!   sim_tool branch   <name> [overrides]                                    (fast-forward + clone lift/release variants)

use std::path::PathBuf;

use workbench::memory::shape_label;
use workbench::recording::{
    FeelOut, RunCounts, RunEntry, RunManifest, SceneRecording, capture_frame, export_bodies,
    export_cables, now_stamps, slugify, version_tag, write_json,
};
use workbench::{read_feel, spawn_thing};
use workbench::{
    ApproachKind, Body, DEFAULT_GRIP_TOML, DEFAULT_HAND_TOML, DEFAULT_RECIPES_JSON,
    DEFAULT_THINGS_TOML, Feel, Grade, GraspAudit, GraspPlan, GripConfig, GripRecipe, Hand,
    Instinct, Material, ModelSpec, Phase, Quat, RecipeDb, SettleTracker, SoftPad, ThingShape,
    ThingSpec, TrialResult, Vec3, World, plan_for, predict_lift,
};

const DT: f64 = 0.001;
const G: f64 = 9.81;
const RECORD_EVERY: usize = 30;

#[derive(Default, Clone)]
struct Overrides {
    pitch_deg: Option<f64>,
    ox: Option<f64>,
    oy: Option<f64>,
    wz: Option<f64>,
    open: Option<f64>,
    tip: Option<f64>,
    th_min: Option<f64>,
    th_sw: Option<f64>,
    th_bend: Option<f64>,
    squeeze: Option<f64>,
    lift_s: Option<f64>,
    rel_s: Option<f64>,
    clear_m: Option<f64>,
    soft_pad: bool,
    save_recipe: bool,
    save_run: bool,
    note: String,
    iters: usize,
}

fn parse_overrides(args: &[String]) -> Overrides {
    let mut o = Overrides {
        iters: 36,
        ..Default::default()
    };
    let mut i = 0;
    while i < args.len() {
        let next_f64 = |idx: usize| args.get(idx + 1).and_then(|s| s.parse::<f64>().ok());
        match args[i].as_str() {
            "--pitch" => { o.pitch_deg = next_f64(i); i += 2; }
            "--ox" => { o.ox = next_f64(i); i += 2; }
            "--oy" => { o.oy = next_f64(i); i += 2; }
            "--wz" => { o.wz = next_f64(i); i += 2; }
            "--open" => { o.open = next_f64(i); i += 2; }
            "--tip" => { o.tip = next_f64(i); i += 2; }
            "--th-min" => { o.th_min = next_f64(i); i += 2; }
            "--th-sw" => { o.th_sw = next_f64(i); i += 2; }
            "--th-bend" => { o.th_bend = next_f64(i); i += 2; }
            "--squeeze" => { o.squeeze = next_f64(i); i += 2; }
            "--lift-s" => { o.lift_s = next_f64(i); i += 2; }
            "--rel-s" => { o.rel_s = next_f64(i); i += 2; }
            "--clear" => { o.clear_m = next_f64(i); i += 2; }
            "--soft-pad" => { o.soft_pad = true; i += 1; }
            "--iters" => { o.iters = next_f64(i).unwrap_or(36.0) as usize; i += 2; }
            "--note" => { o.note = args.get(i + 1).cloned().unwrap_or_default(); i += 2; }
            "--save-recipe" => { o.save_recipe = true; i += 1; }
            "--save-run" => { o.save_run = true; i += 1; }
            _ => i += 1,
        }
    }
    o
}

fn apply_overrides(plan: &mut GraspPlan, o: &Overrides) {
    if let Some(p) = o.pitch_deg {
        if plan.approach == ApproachKind::Above {
            plan.wrist_quat = Quat::from_axis_angle(Vec3::Y, p.to_radians());
        }
    }
    if let Some(ox) = o.ox {
        plan.obj_pos.x = ox;
    }
    if let Some(oy) = o.oy {
        plan.obj_pos.y = oy;
    }
    if let Some(wz) = o.wz {
        let dz = wz - plan.wrist_grasp.z;
        plan.wrist_grasp.z = wz;
        plan.wrist_start.z += dz;
    }
    if let Some(open) = o.open {
        plan.above_base_close = open;
    }
    if let Some(tip) = o.tip {
        plan.above_tip_close = tip;
    }
    if let Some(th_min) = o.th_min {
        plan.thumb_min_rad = th_min.to_radians();
    }
    if let Some(th_sw) = o.th_sw {
        plan.thumb_swing_rad = th_sw.to_radians();
    }
    if let Some(th_bend) = o.th_bend {
        plan.thumb_bend = th_bend;
    }
    if let Some(k) = o.squeeze {
        plan.target_thumb_n *= k;
        plan.target_finger_n *= k;
    }
    if let Some(c) = o.clear_m {
        plan.place_clear_m = c;
    }
}

fn apply_soft_pad(w: &mut World, hand: &Hand, enabled: bool) {
    if !enabled {
        return;
    }
    for &bid in hand.model.body_ids.iter() {
        w.bodies[bid].material.soft_pad = Some(SoftPad::SILICONE_GRIP);
    }
}

fn effective_cfg(cfg: &GripConfig, o: &Overrides) -> GripConfig {
    let mut c = cfg.clone();
    if let Some(ls) = o.lift_s {
        c.timing.lift_s = ls;
    }
    if let Some(rs) = o.rel_s {
        c.timing.release_s = rs;
    }
    c
}

fn find_thing<'a>(things: &'a [ThingSpec], name: &str) -> Result<&'a ThingSpec, String> {
    let q = name.trim().to_ascii_lowercase();
    things
        .iter()
        .find(|t| t.name.to_ascii_lowercase() == q || slugify(&t.name) == q)
        .ok_or_else(|| format!("object '{name}' not found in config/things.toml"))
}

fn run_probe(
    spec: &ModelSpec,
    cfg: &GripConfig,
    thing: &ThingSpec,
    plan: &GraspPlan,
    iters: usize,
) -> workbench::LiftPrediction {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.solver_cfg.iterations = iters;
    w.add_body(Body::plane(Vec3::Z, 0.0, Material::rigid(0.6, 0.0)));
    let obj = spawn_thing(thing, &mut w, plan.obj_pos.x, plan.obj_pos.y);
    w.bodies[obj].quat = plan.obj_quat;
    let start_pos = w.bodies[obj].pos;

    let mut hand = Hand::from_spec(&mut w, spec, plan.wrist_start, plan.wrist_quat, 0.0).unwrap();
    let mut instinct = Instinct::new(plan);

    let max_probe_s = cfg.timing.pre_open_s + cfg.timing.approach_s + cfg.timing.close_max_s;
    let max_steps = (max_probe_s / DT).round() as usize;
    let mut last_feel = Feel::default();

    for _ in 0..max_steps {
        let feel = read_feel(&w, &hand, obj, DT);
        let (cmd, wrist_target) = instinct.step(plan, &feel, &cfg, w.time, DT);
        hand.apply_command(&mut w, cmd, DT);
        hand.move_wrist(&mut w, wrist_target, DT);
        w.step(DT);
        last_feel = read_feel(&w, &hand, obj, DT);
        if instinct.phase == Phase::Lift {
            break;
        }
    }
    predict_lift(&w, &hand, obj, &last_feel, start_pos, DT, G)
}

fn run_full(
    spec: &ModelSpec,
    cfg: &GripConfig,
    thing: &ThingSpec,
    plan: &GraspPlan,
    o: &Overrides,
) -> (TrialResult, SceneRecording, f64) {
    let cfg = effective_cfg(cfg, o);
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.solver_cfg.iterations = o.iters;
    w.add_body(Body::plane(Vec3::Z, 0.0, Material::rigid(0.6, 0.0)));
    let obj = spawn_thing(thing, &mut w, plan.obj_pos.x, plan.obj_pos.y);
    w.bodies[obj].quat = plan.obj_quat;
    let half = thing.resting_half_extents();
    let start_pos = w.bodies[obj].pos;
    let start_quat = w.bodies[obj].quat;
    let place_target = start_pos + plan.carry_offset;

    let mut hand = Hand::from_spec(&mut w, spec, plan.wrist_start, plan.wrist_quat, 0.0).unwrap();
    apply_soft_pad(&mut w, &hand, o.soft_pad);
    let obj_color = match thing.shape {
        ThingShape::Cylinder => "#34d399",
        ThingShape::Cuboid => "#60a5fa",
        ThingShape::Sphere => "#fbbf24",
    };
    let mut colors = vec!["", obj_color];
    colors.extend(spec.body_colors());

    let mut instinct = Instinct::new(plan);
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
    let mut carry_start_q: Option<Quat> = None;
    let mut q_sum = 0.0_f64;
    let mut q_n = 0usize;

    for s in 1..=max_steps {
        let feel = read_feel(&w, &hand, obj, DT);
        if matches!(instinct.phase, Phase::Lift | Phase::Carry | Phase::Lower) {
            q_sum += feel.quality;
            q_n += 1;
        }
        let (cmd, wrist_target) = instinct.step(plan, &feel, &cfg, w.time, DT);
        hand.apply_command(&mut w, cmd, DT);
        hand.move_wrist(&mut w, wrist_target, DT);
        w.step(DT);
        peak_lift_m = peak_lift_m.max(w.bodies[obj].pos.z - start_pos.z);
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
            fr.feel = Some(FeelOut {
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
    let result = TrialResult::evaluate_settled(
        thing.name.clone(),
        plan.approach,
        thing.later_edge,
        thing.weight_g,
        plan.mode,
        peak_lift_m * 1000.0,
        place_err_mm,
        after_tilt_deg,
        settle.is_settled,
        &audit,
        &cfg.levels,
    );
    let avg_q = if q_n > 0 { q_sum / q_n as f64 } else { 0.0 };
    let cam_target = [
        plan.obj_pos.x * 0.55,
        plan.obj_pos.y + plan.carry_offset.y * 0.45,
        (half.z + plan.lift_height_m * 0.45).max(0.11),
    ];
    let cam_dist = (0.44 + half.z * 1.15).clamp(0.48, 0.78);
    let rec = SceneRecording {
        title: thing.name.clone(),
        desc: format!(
            "{:.0} g • {} / {} • sim_tool recipe {}",
            thing.weight_g,
            plan.approach.label(),
            plan.mode.label(),
            if o.note.is_empty() { "" } else { &o.note }
        ),
        passed: res_is_clean(&result),
        metric: format!(
            "{} — peak {:.0}mm, off {:.1}mm, slip {:.1}mm, tilt {:.1}° (carry {:.1}°), shove {:.1}mm, avgQ {:.0}%",
            result.grade.label().to_uppercase(),
            result.peak_lift_mm,
            result.place_err_mm,
            result.carry_slip_mm,
            result.after_tilt_deg,
            result.carry_tilt_deg,
            result.shove_mm,
            avg_q * 100.0
        ),
        frame_dt: DT * RECORD_EVERY as f64,
        force_scale: 0.012,
        tension_scale: 10.0,
        camera: (-0.72, 0.34, cam_dist, cam_target),
        bodies: export_bodies(&w, &colors),
        cables: export_cables(&w),
        frames,
    };
    (result, rec, avg_q)
}

fn res_is_clean(r: &TrialResult) -> bool {
    r.grade == Grade::Clean
}

fn to_recipe(
    thing: &ThingSpec,
    plan: &GraspPlan,
    cfg: &GripConfig,
    o: &Overrides,
    res: &TrialResult,
    avg_q: f64,
) -> GripRecipe {
    let eff = effective_cfg(cfg, o);
    let pitch = if plan.approach == ApproachKind::Above {
        o.pitch_deg.unwrap_or(if thing.resting_half_extents().z * 2.0 <= 0.046 {
            90.0
        } else {
            cfg.above.pitch_deg
        })
    } else {
        0.0
    };
    GripRecipe {
        id: slugify(&thing.name),
        shape: shape_label(thing.shape).to_string(),
        size_mm: thing.size_mm.clone(),
        standing: thing.standing,
        weight_g: thing.weight_g,
        approach: plan.approach.label().to_string(),
        mode: plan.mode.label().to_string(),
        pitch_deg: pitch,
        obj_offset_x_m: (plan.obj_pos.x * 10000.0).round() * 0.0001,
        obj_offset_y_m: (plan.obj_pos.y * 10000.0).round() * 0.0001,
        wrist_z_m: (plan.wrist_grasp.z * 10000.0).round() * 0.0001,
        thumb_swing_deg: (plan.thumb_swing_rad.to_degrees() * 10.0).round() * 0.1,
        thumb_start_lift_deg: (plan.thumb_start_rad.to_degrees() * 10.0).round() * 0.1,
        thumb_min_lift_deg: (plan.thumb_min_rad.to_degrees() * 10.0).round() * 0.1,
        thumb_bend: (plan.thumb_bend * 100.0).round() * 0.01,
        above_base_open: (plan.above_base_close * 100.0).round() * 0.01,
        above_tip_close: (plan.above_tip_close * 100.0).round() * 0.01,
        squeeze_scale: o.squeeze.unwrap_or(1.0),
        release_s: eff.timing.release_s,
        place_clear_m: plan.place_clear_m,
        iters: o.iters,
        grade: res.grade.label().to_string(),
        peak_lift_mm: (res.peak_lift_mm * 10.0).round() * 0.1,
        place_err_mm: (res.place_err_mm * 10.0).round() * 0.1,
        after_tilt_deg: (res.after_tilt_deg * 10.0).round() * 0.1,
        quality: (avg_q * 100.0).round() * 0.01,
        note: o.note.clone(),
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let cmd = args.get(1).map(String::as_str).unwrap_or("list");
    let spec = ModelSpec::load_from_toml(DEFAULT_HAND_TOML).expect("load hand3.toml");
    let cfg = GripConfig::load_from_toml(DEFAULT_GRIP_TOML).expect("load grip.toml");
    let things = ThingSpec::load_from_toml(DEFAULT_THINGS_TOML).expect("load things.toml");
    let mut db = RecipeDb::load(DEFAULT_RECIPES_JSON);

    match cmd {
        "list" => {
            println!("{:<22} | {:<5} | {:>6} | {:<9} | {}", "object", "from", "mass", "recipe", "size_mm");
            println!("{}", "-".repeat(72));
            for t in &things {
                let from = if t.later_edge { "edge" } else if t.from_side { "side" } else { "above" };
                let rec = db
                    .get(&slugify(&t.name))
                    .map(|r| r.grade.as_str())
                    .unwrap_or("-");
                println!("{:<22} | {:<5} | {:>4.0} g | {:<9} | {:?}", t.name, from, t.weight_g, rec, t.size_mm);
            }
            println!("Recipes in memory: {} / {}", db.recipes.len(), things.len());
        }
        "inspect" => {
            let name = args.get(2).expect("usage: sim_tool inspect <name>");
            let t = find_thing(&things, name).expect("object lookup");
            let half = t.resting_half_extents();
            let exact = db.get(&slugify(&t.name));
            let similar = db.find_similar(t, 3);
            let out = serde_json::json!({
                "name": t.name,
                "id": slugify(&t.name),
                "shape": shape_label(t.shape),
                "standing": t.standing,
                "from": if t.from_side { "side" } else { "above" },
                "later_edge": t.later_edge,
                "size_mm": t.size_mm,
                "resting_size_m": [half.x * 2.0, half.y * 2.0, half.z * 2.0],
                "weight_g": t.weight_g,
                "friction": t.friction,
                "exact_recipe": exact,
                "similar_recipes": similar.iter().map(|(d, r)| serde_json::json!({
                    "distance": (*d * 100.0).round() * 0.01,
                    "id": r.id,
                    "grade": r.grade,
                    "pitch_deg": r.pitch_deg,
                    "obj_offset_x_m": r.obj_offset_x_m,
                    "wrist_z_m": r.wrist_z_m,
                    "above_base_open": r.above_base_open,
                    "above_tip_close": r.above_tip_close,
                    "thumb_min_lift_deg": r.thumb_min_lift_deg,
                    "squeeze_scale": r.squeeze_scale,
                })).collect::<Vec<_>>(),
            });
            println!("{}", serde_json::to_string_pretty(&out).unwrap());
        }
        "probe" => {
            let name = args.get(2).expect("usage: sim_tool probe <name> [overrides]");
            let t = find_thing(&things, name).expect("object lookup");
            let o = parse_overrides(&args[3..]);
            let mut plan = plan_for(t, &cfg);
            apply_overrides(&mut plan, &o);
            let pred = run_probe(&spec, &cfg, t, &plan, o.iters);
            let out = serde_json::json!({
                "object": t.name,
                "plan": {
                    "approach": plan.approach.label(),
                    "mode": plan.mode.label(),
                    "obj_x": plan.obj_pos.x,
                    "obj_y": plan.obj_pos.y,
                    "wrist_z": plan.wrist_grasp.z,
                    "pitch_deg": o.pitch_deg.unwrap_or(if plan.approach == ApproachKind::Above { 104.0 } else { 0.0 }),
                    "open": plan.above_base_close,
                    "tip": plan.above_tip_close,
                    "th_min_deg": plan.thumb_min_rad.to_degrees(),
                },
                "prediction": pred,
            });
            println!("{}", serde_json::to_string_pretty(&out).unwrap());
        }
        "run" => {
            let name = args.get(2).expect("usage: sim_tool run <name> [overrides]");
            let t = find_thing(&things, name).expect("object lookup");
            let o = parse_overrides(&args[3..]);
            let mut plan = plan_for(t, &cfg);
            apply_overrides(&mut plan, &o);
            let t0 = std::time::Instant::now();
            let (res, rec, avg_q) = run_full(&spec, &cfg, t, &plan, &o);
            let wall_ms = t0.elapsed().as_secs_f64() * 1000.0;

            if o.save_recipe && res.grade != Grade::NoGrip {
                let recipe = to_recipe(t, &plan, &cfg, &o, &res, avg_q);
                db.upsert(recipe);
                db.save(DEFAULT_RECIPES_JSON).expect("save recipes.json");
            }
            let saved_run = if o.save_run {
                let (id_stamp, created_at, unix_s) = now_stamps();
                let slug = slugify(&t.name);
                let run_id = format!("{id_stamp}_tool_{slug}");
                let run_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                    .join("runs")
                    .join(&run_id);
                let duration_s = (rec.frames.len().saturating_sub(1)) as f64 * rec.frame_dt;
                write_json(run_dir.join(format!("{slug}.json")), &rec).expect("write replay");
                let counts = RunCounts::from_trials(std::slice::from_ref(&res));
                let manifest = RunManifest {
                    id: run_id.clone(),
                    created_at,
                    unix_s,
                    version: version_tag(),
                    function: "sim_tool (contact-first + memory)".to_string(),
                    model: "hand3.toml (exact hand.xml, 0.77× thumb)".to_string(),
                    note: if o.note.is_empty() {
                        format!("{} — {}", t.name, res.grade.label())
                    } else {
                        o.note.clone()
                    },
                    params: format!(
                        "ox={:.3} wz={:.3} open={:.2} tip={:.2} th_min={:.0}° sq={:.2}",
                        plan.obj_pos.x,
                        plan.wrist_grasp.z,
                        plan.above_base_close,
                        plan.above_tip_close,
                        plan.thumb_min_rad.to_degrees(),
                        o.squeeze.unwrap_or(1.0)
                    ),
                    wall_ms: (wall_ms * 10.0).round() * 0.1,
                    counts,
                    entries: vec![RunEntry::from_trial(slug, &res, duration_s, rec.frames.len())],
                };
                write_json(run_dir.join("manifest.json"), &manifest).expect("write manifest");
                Some(run_id)
            } else {
                None
            };

            let out = serde_json::json!({
                "object": res.name,
                "grade": res.grade.label(),
                "peak_lift_mm": (res.peak_lift_mm * 10.0).round() * 0.1,
                "place_err_mm": (res.place_err_mm * 10.0).round() * 0.1,
                "after_tilt_deg": (res.after_tilt_deg * 10.0).round() * 0.1,
                "carry_slip_mm": (res.carry_slip_mm * 10.0).round() * 0.1,
                "carry_tilt_deg": (res.carry_tilt_deg * 10.0).round() * 0.1,
                "settled": res.settled,
                "shove_mm": (res.shove_mm * 10.0).round() * 0.1,
                "self_pen_mm": (res.self_pen_mm * 10.0).round() * 0.1,
                "joint_gap_mm": (res.joint_gap_mm * 100.0).round() * 0.01,
                "thumb_dot": (res.thumb_dot * 100.0).round() * 0.01,
                "finger_dot": (res.finger_dot * 100.0).round() * 0.01,
                "avg_quality": (avg_q * 100.0).round() * 0.01,
                "reason": res.reason,
                "saved_recipe": o.save_recipe && res.grade != Grade::NoGrip,
                "saved_run": saved_run,
                "wall_ms": (wall_ms * 10.0).round() * 0.1,
            });
            println!("{}", serde_json::to_string_pretty(&out).unwrap());
        }
        "trace" => {
            let name = args.get(2).expect("usage: sim_tool trace <name> [overrides] [--csv file] [--svg file]");
            let t = find_thing(&things, name).expect("object lookup");
            let o = parse_overrides(&args[3..]);
            let mut csv_path: Option<String> = None;
            let mut svg_path: Option<String> = None;
            let mut i = 3;
            while i < args.len() {
                match args[i].as_str() {
                    "--csv" => { csv_path = args.get(i + 1).cloned(); i += 2; }
                    "--svg" => { svg_path = args.get(i + 1).cloned(); i += 2; }
                    _ => i += 1,
                }
            }
            let mut plan = plan_for(t, &cfg);
            apply_overrides(&mut plan, &o);
            let (res, rec, avg_q) = run_full(&spec, &cfg, t, &plan, &o);
            let z0 = rec.frames[0].bodies[1].p[2];
            let q0 = rec.frames[0].bodies[1].q;
            let up_of = |q: [f64; 4]| {
                let [w, x, y, z] = q;
                [2.0 * (x * z + w * y), 2.0 * (y * z - w * x), 1.0 - 2.0 * (x * x + y * y)]
            };
            let u0 = up_of(q0);
            let mut rows = Vec::with_capacity(rec.frames.len());
            let mut t_tilt15: Option<f64> = None;
            let mut t_tilt45: Option<f64> = None;
            let mut t_peak = 0.0_f64;
            let mut peak_mm = 0.0_f64;
            let mut t_first_touch: Option<f64> = None;
            for fr in &rec.frames {
                let p = fr.bodies[1].p;
                let u = up_of(fr.bodies[1].q);
                let dotp = (u[0]*u0[0] + u[1]*u0[1] + u[2]*u0[2]).clamp(-1.0, 1.0);
                let tilt = dotp.acos().to_degrees();
                let lift_mm = (p[2] - z0) * 1000.0;
                let fl = fr.feel.as_ref();
                let (th, fg, bal, slip_r, v_slip, w_slip, q) = match fl {
                    Some(f) => (f.th, f.fg, f.bal, f.slip_r, f.v_slip, f.w_slip, f.q),
                    None => (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                };
                if t_first_touch.is_none() && (th > 0.25 || fg > 0.25) {
                    t_first_touch = Some(fr.t);
                }
                if lift_mm > peak_mm {
                    peak_mm = lift_mm;
                    t_peak = fr.t;
                }
                if t_tilt15.is_none() && tilt > 15.0 { t_tilt15 = Some(fr.t); }
                if t_tilt45.is_none() && tilt > 45.0 { t_tilt45 = Some(fr.t); }
                rows.push((fr.t, p[0], p[1], lift_mm, tilt, th, fg, bal, slip_r, v_slip, w_slip, q));
            }
            if let Some(cp) = &csv_path {
                let mut csv = String::from("t_s,x_m,y_m,lift_mm,tilt_deg,thumb_n,finger_n,balance,slip_ratio,v_slip_mm_s,w_slip_deg_s,quality\n");
                for r in &rows {
                    csv.push_str(&format!(
                        "{:.3},{:.4},{:.4},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.1},{:.2}\n",
                        r.0, r.1, r.2, r.3, r.4, r.5, r.6, r.7, r.8, r.9, r.10, r.11
                    ));
                }
                std::fs::write(cp, csv).expect("write csv");
            }
            if let Some(sp) = &svg_path {
                let (w_svg, h_svg) = (760.0_f64, 240.0_f64);
                let pad = 32.0;
                let max_t = rows.last().map(|r| r.0).unwrap_or(1.0).max(0.1);
                let max_lift = peak_mm.max(100.0);
                let max_tilt = rows.iter().map(|r| r.4).fold(45.0_f64, f64::max);
                let poly = |get: &dyn Fn(&(f64,f64,f64,f64,f64,f64,f64,f64,f64,f64,f64,f64)) -> f64, lo: f64, hi: f64| {
                    rows.iter()
                        .map(|r| {
                            let x = pad + (r.0 / max_t) * (w_svg - pad * 2.0);
                            let y = h_svg - pad - ((get(r) - lo) / (hi - lo).max(1e-6)) * (h_svg - pad * 2.0);
                            format!("{x:.1},{y:.1}")
                        })
                        .collect::<Vec<_>>()
                        .join(" ")
                };
                let p_lift = poly(&|r| r.3, -10.0, max_lift);
                let p_tilt = poly(&|r| r.4, 0.0, max_tilt);
                let p_th = poly(&|r| r.5, 0.0, 10.0);
                let svg = format!(
                    "<svg xmlns='http://www.w3.org/2000/svg' width='{w_svg}' height='{h_svg}' style='background:#0f1115;font-family:sans-serif'>\
                    <text x='{pad}' y='20' fill='#e6e9ef' font-size='13'>{name} — {grade} (peak {peak_mm:.0}mm, tilt {tilt:.1}°)</text>\
                    <polyline fill='none' stroke='#34d399' stroke-width='2' points='{p_lift}'/>\
                    <polyline fill='none' stroke='#fbbf24' stroke-width='2' points='{p_tilt}'/>\
                    <polyline fill='none' stroke='#60a5fa' stroke-width='1.5' points='{p_th}'/>\
                    <text x='{pad}' y='{}' fill='#8b94a7' font-size='11'>Green=Lift(mm)  Yellow=Tilt(deg)  Blue=Thumb(N)  t=0..{max_t:.2}s</text>\
                    </svg>",
                    h_svg - 10.0,
                    name = t.name,
                    grade = res.grade.label(),
                    tilt = res.after_tilt_deg,
                );
                std::fs::write(sp, svg).expect("write svg");
            }
            let out = serde_json::json!({
                "object": t.name,
                "grade": res.grade.label(),
                "peak_lift_mm": (res.peak_lift_mm * 10.0).round() * 0.1,
                "place_err_mm": (res.place_err_mm * 10.0).round() * 0.1,
                "after_tilt_deg": (res.after_tilt_deg * 10.0).round() * 0.1,
                "avg_quality": (avg_q * 100.0).round() * 0.01,
                "events": {
                    "first_touch_s": t_first_touch,
                    "peak_lift_s": t_peak,
                    "tilt_15_deg_s": t_tilt15,
                    "tilt_45_deg_s": t_tilt45,
                },
                "csv": csv_path,
                "svg": svg_path,
                "samples": rows.len(),
            });
            println!("{}", serde_json::to_string_pretty(&out).unwrap());
        }
        "ik" => {
            let gap_mm: f64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(30.0);
            let z_mm: f64 = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(20.0);
            let sol = workbench::solve_contact_ik(&spec, gap_mm, z_mm);
            println!("{}", serde_json::to_string_pretty(&sol).unwrap());
        }
        "snapshot" => {
            let name = args.get(2).expect("usage: sim_tool snapshot <name> [overrides] [--t SEC] [--out shot.png]");
            let t = find_thing(&things, name).expect("object lookup");
            let o = parse_overrides(&args[3..]);
            let mut t_snap: Option<f64> = None;
            let mut out_path = format!("/tmp/sim_snap_{}.png", slugify(&t.name));
            let mut i = 3;
            while i < args.len() {
                match args[i].as_str() {
                    "--t" => { t_snap = args.get(i + 1).and_then(|s| s.parse().ok()); i += 2; }
                    "--out" => { if let Some(p) = args.get(i + 1) { out_path = p.clone(); } i += 2; }
                    _ => i += 1,
                }
            }
            let mut plan = plan_for(t, &cfg);
            apply_overrides(&mut plan, &o);
            let (_, rec, _) = run_full(&spec, &cfg, t, &plan, &o);
            let frame_idx = match t_snap {
                Some(sec) => rec.frames.iter().enumerate()
                    .min_by(|(_, a), (_, b)| (a.t - sec).abs().total_cmp(&(b.t - sec).abs()))
                    .map(|(idx, _)| idx)
                    .unwrap_or(0),
                None => {
                    // Default: peak lift frame!
                    rec.frames.iter().enumerate()
                        .max_by(|(_, a), (_, b)| a.bodies[1].p[2].total_cmp(&b.bodies[1].p[2]))
                        .map(|(idx, _)| idx)
                        .unwrap_or(0)
                }
            };
            let op = rec.frames[frame_idx].bodies[1].p;
            let target = Vec3::new(op[0], op[1], op[2].max(0.06));
            let canvas = workbench::render::render_recording_quad(&rec, frame_idx, target, 0.42, 320, 240);
            canvas.save_png(&out_path).expect("save png");
            let out = serde_json::json!({
                "object": t.name,
                "out": out_path,
                "size_px": [canvas.w, canvas.h],
                "timestamp_s": rec.frames[frame_idx].t,
                "panels": ["top-left: front", "top-right: side", "bottom-left: thumb", "bottom-right: top"],
            });
            println!("{}", serde_json::to_string_pretty(&out).unwrap());
        }
        "branch" => {
            let name = args.get(2).expect("usage: sim_tool branch <name> [overrides]");
            let t = find_thing(&things, name).expect("object lookup");
            let o = parse_overrides(&args[3..]);
            let mut plan = plan_for(t, &cfg);
            apply_overrides(&mut plan, &o);

            // Fast-forward ONCE to the end of `Close`, then clone the frozen physics state!
            let mut w = World::new(Vec3::new(0.0, 0.0, -G));
            w.solver_cfg.iterations = o.iters;
            w.add_body(Body::plane(Vec3::Z, 0.0, Material::rigid(0.6, 0.0)));
            let obj = spawn_thing(t, &mut w, plan.obj_pos.x, plan.obj_pos.y);
            w.bodies[obj].quat = plan.obj_quat;
            let start_pos = w.bodies[obj].pos;
            let start_quat = w.bodies[obj].quat;
            let place_target = start_pos + plan.carry_offset;
            let mut hand = Hand::from_spec(&mut w, &spec, plan.wrist_start, plan.wrist_quat, 0.0).unwrap();
            apply_soft_pad(&mut w, &hand, o.soft_pad);
            let mut instinct = Instinct::new(&plan);

            let max_ff = ((cfg.timing.pre_open_s + cfg.timing.approach_s + cfg.timing.close_max_s) / DT).round() as usize;
            let t0 = std::time::Instant::now();
            for _ in 0..max_ff {
                let feel = read_feel(&w, &hand, obj, DT);
                let (cmd, wt) = instinct.step(&plan, &feel, &cfg, w.time, DT);
                hand.apply_command(&mut w, cmd, DT);
                hand.move_wrist(&mut w, wt, DT);
                w.step(DT);
                if instinct.phase == Phase::Lift { break; }
            }
            let ff_ms = t0.elapsed().as_secs_f64() * 1000.0;
            let ff_time = w.time;

            // Branch 6 lift/release variants from the EXACT same frozen state in microseconds!
            let variants: [(&str, f64, f64, f64, f64); 6] = [
                ("baseline",         1.00, cfg.timing.lift_s, cfg.timing.release_s, cfg.geometry.place_clear_m),
                ("slow_lift",        1.00, 1.50,              cfg.timing.release_s, cfg.geometry.place_clear_m),
                ("slow_release",     1.00, cfg.timing.lift_s, 1.40,                 0.000),
                ("gentle_tight",     1.30, 1.30,              1.20,                 0.000),
                ("soft_squeeze",     0.80, 1.20,              1.20,                 0.000),
                ("fast_lift_tight",  1.40, 0.65,              1.10,                 0.001),
            ];
            let mut rows = Vec::new();
            let tb = std::time::Instant::now();
            for (label, sq, lift_s, rel_s, clr) in variants {
                let mut wb = w.clone();
                let mut hb = hand.clone();
                let mut ib = instinct.clone();
                let mut pb = plan.clone();
                pb.target_thumb_n *= sq;
                pb.target_finger_n *= sq;
                pb.place_clear_m = clr;
                let mut cb = cfg.clone();
                cb.timing.lift_s = lift_s;
                cb.timing.release_s = rel_s;
                let mut audit = GraspAudit::new(&wb, obj, 0.0, 0.0);
                let mut settle = SettleTracker::default();
                let mut peak_m = 0.0_f64;
                let mut carry_start_q: Option<Quat> = None;
                let steps = ((lift_s + cb.timing.carry_s + cb.timing.lower_s + rel_s + cb.timing.retract_s + settle.max_wait_s) / DT).round() as usize;
                for s in 0..steps {
                    let feel = read_feel(&wb, &hb, obj, DT);
                    let (cmd, wt) = ib.step(&pb, &feel, &cb, wb.time, DT);
                    hb.apply_command(&mut wb, cmd, DT);
                    hb.move_wrist(&mut wb, wt, DT);
                    wb.step(DT);
                    peak_m = peak_m.max(wb.bodies[obj].pos.z - start_pos.z);
                    if matches!(ib.phase, Phase::Lift | Phase::Carry | Phase::Lower) && s % 10 == 0 {
                        let c_q0 = *carry_start_q.get_or_insert(wb.bodies[obj].quat);
                        let ct = t.measure_tilt_deg(c_q0, wb.bodies[obj].quat);
                        audit.sample_carry(&wb, &hb, obj, ct, cb.levels.min_lift_mm * 0.001);
                    }
                    if s % 40 == 0 { audit.sample(&wb, &hb, obj, DT); }
                    if ib.phase == Phase::Done && settle.step(&wb, obj, DT) { break; }
                }
                let ep = wb.bodies[obj].pos;
                let off_mm = (ep.x - place_target.x).hypot(ep.y - place_target.y) * 1000.0;
                let tilt_deg = t.measure_tilt_deg(start_quat, wb.bodies[obj].quat).unwrap_or(0.0);
                let res = TrialResult::evaluate_settled(
                    t.name.clone(), pb.approach, t.later_edge, t.weight_g, pb.mode,
                    peak_m * 1000.0, off_mm, tilt_deg, settle.is_settled, &audit, &cb.levels,
                );
                rows.push(serde_json::json!({
                    "variant": label,
                    "squeeze": sq,
                    "lift_s": lift_s,
                    "release_s": rel_s,
                    "place_clear_m": clr,
                    "grade": res.grade.label(),
                    "peak_lift_mm": (res.peak_lift_mm * 10.0).round() * 0.1,
                    "place_err_mm": (res.place_err_mm * 10.0).round() * 0.1,
                    "after_tilt_deg": (res.after_tilt_deg * 10.0).round() * 0.1,
                }));
            }
            let out = serde_json::json!({
                "object": t.name,
                "checkpoint_time_s": (ff_time * 1000.0).round() * 0.001,
                "fast_forward_ms": (ff_ms * 10.0).round() * 0.1,
                "branches_total_ms": (tb.elapsed().as_secs_f64() * 1000.0 * 10.0).round() * 0.1,
                "branches": rows,
            });
            println!("{}", serde_json::to_string_pretty(&out).unwrap());
        }
        "seed" => {
            let mut added = 0usize;
            for t in &things {
                if t.later_edge {
                    continue;
                }
                let plan = plan_for(t, &cfg);
                let o = Overrides {
                    iters: 32,
                    note: "seeded baseline".into(),
                    ..Default::default()
                };
                let (res, _, avg_q) = run_full(&spec, &cfg, t, &plan, &o);
                if res.grade == Grade::Clean {
                    db.upsert(to_recipe(t, &plan, &cfg, &o, &res, avg_q));
                    added += 1;
                }
            }
            db.save(DEFAULT_RECIPES_JSON).expect("save recipes.json");
            println!("Seeded {added} verified recipes -> {DEFAULT_RECIPES_JSON}");
        }
        _ => {
            eprintln!("Usage: sim_tool <list|inspect|probe|run|seed> ...");
            std::process::exit(1);
        }
    }
}
