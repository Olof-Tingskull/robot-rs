//! Parallel, floor-safe multi-pose grasp searcher (`search_grips`).
//!
//! For each active object (by default, every non-`clean` or floor-slamming active object):
//! - Round 1: structured FK-guided candidate grid (pitch, wrist_z, ox, oy, open, tip, th_min, squeeze)
//!   around the current recipe & planner baseline.
//! - Round 2: fine local refinement around the best floor-free pose from Round 1.
//!
//! Hard physical honesty rules:
//! - Any contact between a hand body and the table (`body 0`) above `3.0 N` is heavily penalized.
//! - Downward `top_press` onto the object while it rests on the table is penalized.
//! - Never loosens any threshold in `robot/config/grip.toml`.
//! - Only updates `robot/config/recipes.json` when `--save` is passed and the winner strictly beats the current recipe.
//!
//! Usage:
//!   cargo run --release --bin search_grips -- --save
//!   cargo run --release --bin search_grips -- --only "cereal box,tea box,lipstick box" --save

use std::time::Instant;

use workbench::memory::shape_label;
use workbench::recording::slugify;
use workbench::{read_feel, spawn_thing};
use workbench::{
    ApproachKind, Body, DEFAULT_GRIP_TOML, DEFAULT_HAND_TOML, DEFAULT_RECIPES_JSON,
    DEFAULT_THINGS_TOML, Grade, GraspAudit, GripConfig, GripRecipe, Hand, Instinct, Material,
    ModelSpec, Phase, Quat, RecipeDb, SettleTracker, ThingSpec, TrialResult, Vec3, World,
    plan_for,
};

const DT: f64 = 0.001;
const G: f64 = 9.81;

#[derive(Clone, Debug)]
struct Cand {
    pitch_deg: f64,
    ox: f64,
    oy: f64,
    wz: f64,
    open: f64,
    tip: f64,
    th_sw: f64,
    th_min: f64,
    th_bend: f64,
    squeeze: f64,
    rel_s: f64,
    clear_m: f64,
}

#[derive(Clone, Debug)]
struct Eval {
    cand: Cand,
    result: TrialResult,
    max_floor_fn: f64,
    max_top_press: f64,
    avg_q: f64,
    score: f64,
}

fn grade_rank(g: Grade) -> usize {
    match g {
        Grade::Clean => 0,
        Grade::Tilted => 1,
        Grade::Slipped => 2,
        Grade::Misplaced => 3,
        Grade::Dropped => 4,
        Grade::Gripped => 5,
        Grade::NoGrip => 6,
    }
}

fn eval_score(r: &TrialResult, max_floor_fn: f64, max_top_press: f64, avg_q: f64) -> f64 {
    let mut s = grade_rank(r.grade) as f64 * 120.0;
    if max_floor_fn > 3.0 {
        s += 1000.0 + (max_floor_fn - 3.0) * 15.0;
    } else if max_floor_fn > 0.5 {
        s += (max_floor_fn - 0.5) * 20.0;
    }
    if max_top_press > 1.0 {
        s += max_top_press * 4.0;
    }
    if r.joint_gap_mm > 0.8 {
        s += (r.joint_gap_mm - 0.8) * 120.0;
    }
    let th_pen = (0.48 - r.thumb_dot).max(0.0) * 90.0;
    let fg_pen = (0.48 - r.finger_dot).max(0.0) * 90.0;
    s += r.shove_mm * 1.3
        + r.carry_slip_mm * 1.6
        + r.place_err_mm * 1.2
        + r.carry_tilt_deg * 2.2
        + r.after_tilt_deg * 3.5
        + th_pen
        + fg_pen
        - avg_q * 8.0;
    s
}

fn cand_from_recipe(r: &GripRecipe) -> Cand {
    Cand {
        pitch_deg: r.pitch_deg,
        ox: r.obj_offset_x_m,
        oy: r.obj_offset_y_m,
        wz: r.wrist_z_m,
        open: r.above_base_open,
        tip: r.above_tip_close,
        th_sw: r.thumb_swing_deg,
        th_min: r.thumb_min_lift_deg,
        th_bend: r.thumb_bend,
        squeeze: r.squeeze_scale,
        rel_s: r.release_s,
        clear_m: r.place_clear_m,
    }
}

fn cand_from_plan(thing: &ThingSpec, cfg: &GripConfig) -> Cand {
    let p = plan_for(thing, cfg);
    let pitch_deg = if p.approach == ApproachKind::Above {
        // Recover Y pitch from wrist_quat
        let v = p.wrist_quat.rotate(Vec3::Z);
        v.x.atan2(v.z).to_degrees()
    } else {
        0.0
    };
    Cand {
        pitch_deg,
        ox: p.obj_pos.x,
        oy: p.obj_pos.y,
        wz: p.wrist_grasp.z,
        open: p.above_base_close,
        tip: p.above_tip_close,
        th_sw: p.thumb_swing_rad.to_degrees(),
        th_min: p.thumb_min_rad.to_degrees(),
        th_bend: p.thumb_bend,
        squeeze: 1.0,
        rel_s: 1.4,
        clear_m: 0.0,
    }
}

fn eval_one(
    spec: &ModelSpec,
    base_cfg: &GripConfig,
    thing: &ThingSpec,
    c: &Cand,
    iters: usize,
) -> Eval {
    let mut cfg = base_cfg.clone();
    let mut plan = plan_for(thing, &cfg);
    if plan.approach == ApproachKind::Above {
        plan.wrist_quat = Quat::from_axis_angle(Vec3::Y, c.pitch_deg.to_radians());
        plan.above_base_close = c.open;
        plan.above_tip_close = c.tip;
    }
    plan.obj_pos.x = c.ox;
    plan.obj_pos.y = c.oy;
    let dz = c.wz - plan.wrist_grasp.z;
    plan.wrist_grasp.z = c.wz;
    plan.wrist_start.z += dz;
    plan.thumb_swing_rad = c.th_sw.to_radians();
    plan.thumb_min_rad = c.th_min.to_radians();
    plan.thumb_bend = c.th_bend;
    plan.target_thumb_n *= c.squeeze;
    plan.target_finger_n *= c.squeeze;
    plan.place_clear_m = c.clear_m;
    cfg.timing.release_s = c.rel_s;

    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.solver_cfg.iterations = iters;
    w.add_body(Body::plane(Vec3::Z, 0.0, Material::rigid(0.6, 0.0)));
    let obj = spawn_thing(thing, &mut w, plan.obj_pos.x, plan.obj_pos.y);
    w.bodies[obj].quat = plan.obj_quat;
    let start_pos = w.bodies[obj].pos;
    let start_quat = w.bodies[obj].quat;
    let place_target = start_pos + plan.carry_offset;

    let mut hand = Hand::from_spec(&mut w, spec, plan.wrist_start, plan.wrist_quat, 0.0)
        .expect("spawn hand3");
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
        + cfg.timing.release_s * 1.6
        + cfg.timing.retract_s;
    let mut settle = SettleTracker::default();
    let max_steps = ((max_s + settle.max_wait_s) / DT).round() as usize;

    let mut peak_lift_m = 0.0_f64;
    let mut carry_start_q: Option<Quat> = None;
    let mut max_floor_fn = 0.0_f64;
    let mut max_top_press = 0.0_f64;
    let mut q_sum = 0.0_f64;
    let mut q_n = 0usize;
    let inv_dt = 1.0 / DT;

    for s in 1..=max_steps {
        let feel = read_feel(&w, &hand, obj, DT);
        if matches!(instinct.phase, Phase::Lift | Phase::Carry | Phase::Lower) {
            q_sum += feel.quality;
            q_n += 1;
        }
        let (cmd, wrist_target) = instinct.step(&plan, &feel, &cfg, w.time, DT);
        hand.apply_command(&mut w, cmd, DT);
        hand.move_wrist(&mut w, wrist_target, DT);
        w.step(DT);
        let lift_m = w.bodies[obj].pos.z - start_pos.z;
        peak_lift_m = peak_lift_m.max(lift_m);

        // Monitor floor slams (hand touching table body 0) and downward top_press while resting.
        if s % 10 == 0 {
            for con in &w.solver.constraints {
                let fn_mag = con.jn * inv_dt;
                if fn_mag <= 0.1 {
                    continue;
                }
                if (con.a == 0 && con.b != obj) || (con.b == 0 && con.a != obj) {
                    max_floor_fn = max_floor_fn.max(fn_mag);
                } else if lift_m < 0.005 && (con.a == obj || con.b == obj) {
                    let other = if con.a == obj { con.b } else { con.a };
                    if other != 0 {
                        let sign = if con.b == obj { 1.0 } else { -1.0 };
                        let fz = con.normal.z * fn_mag * sign;
                        if fz < -0.5 {
                            max_top_press = max_top_press.max(-fz);
                        }
                    }
                }
            }
        }

        if matches!(instinct.phase, Phase::Lift | Phase::Carry | Phase::Lower) && s % 10 == 0 {
            let cq0 = *carry_start_q.get_or_insert(w.bodies[obj].quat);
            let ct = thing.measure_tilt_deg(cq0, w.bodies[obj].quat);
            audit.sample_carry(&w, &hand, obj, ct, cfg.levels.min_lift_mm * 0.001);
        }
        if s % 40 == 0 {
            audit.sample(&w, &hand, obj, DT);
        }
        if instinct.phase == Phase::Done && settle.step(&w, obj, DT) {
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
    let score = eval_score(&result, max_floor_fn, max_top_press, avg_q);
    Eval {
        cand: c.clone(),
        result,
        max_floor_fn,
        max_top_press,
        avg_q,
        score,
    }
}

fn min_safe_wz(pitch_deg: f64, obj_h_m: f64) -> f64 {
    // Exact FK bottom clearance of thumb_3 at sw=5, li=90 + 2 mm margin, plus palm clearance for tall objects.
    let th_drop: f64 = if pitch_deg <= 87.0 {
        0.110
    } else if pitch_deg <= 92.0 {
        0.109
    } else if pitch_deg <= 97.0 {
        0.108
    } else if pitch_deg <= 101.0 {
        0.106
    } else {
        0.104
    };
    th_drop.max(obj_h_m + 0.025)
}

fn dedup_cands(mut list: Vec<Cand>) -> Vec<Cand> {
    let mut out: Vec<Cand> = Vec::new();
    for c in list.drain(..) {
        let dup = out.iter().any(|o| {
            (o.pitch_deg - c.pitch_deg).abs() < 0.5
                && (o.ox - c.ox).abs() < 0.0005
                && (o.oy - c.oy).abs() < 0.0005
                && (o.wz - c.wz).abs() < 0.0005
                && (o.tip - c.tip).abs() < 0.01
                && (o.open - c.open).abs() < 0.01
                && (o.th_min - c.th_min).abs() < 1.0
                && (o.th_sw - c.th_sw).abs() < 1.0
                && (o.squeeze - c.squeeze).abs() < 0.05
        });
        if !dup {
            out.push(c);
        }
    }
    out
}

fn round1_cands(thing: &ThingSpec, seed: &Cand, plan_seed: &Cand) -> Vec<Cand> {
    let half = thing.resting_half_extents();
    let obj_h = half.z * 2.0;
    let sx = if thing.shape == workbench::ThingShape::Cylinder && !thing.standing {
        half.x
    } else {
        half.x.min(half.y)
    };
    let mut list = vec![seed.clone(), plan_seed.clone()];

    if thing.from_side {
        for doy in [-0.004, -0.002, 0.0, 0.002, 0.004, 0.006] {
            for dox in [-0.004, 0.0, 0.004] {
                for sq in [1.0, 1.3] {
                    list.push(Cand {
                        ox: seed.ox + dox,
                        oy: seed.oy + doy,
                        squeeze: sq,
                        ..seed.clone()
                    });
                }
            }
        }
        return dedup_cands(list);
    }

    // Above pinch: always enforce FK floor-safe wrist_z!
    let base_wz = seed.wz.max(min_safe_wz(90.0, obj_h));
    for dox in [-0.008, -0.004, 0.0, 0.004, 0.008] {
        for &tip in &[
            (seed.tip - 0.08).clamp(0.06, 0.40),
            seed.tip.clamp(0.06, 0.40),
            (seed.tip + 0.08).clamp(0.06, 0.40),
        ] {
            let p = if seed.pitch_deg > 98.0 { 90.0 } else { seed.pitch_deg.clamp(86.0, 96.0) };
            let wz = base_wz.max(min_safe_wz(p, obj_h));
            list.push(Cand {
                pitch_deg: p,
                ox: seed.ox + dox,
                oy: if sx < 0.025 { -0.018 } else { seed.oy },
                wz,
                open: seed.open.clamp(0.18, 0.56),
                tip,
                th_sw: 5.0,
                th_min: seed.th_min.clamp(60.0, 74.0),
                th_bend: 0.10,
                squeeze: seed.squeeze,
                rel_s: 1.4,
                clear_m: 0.0,
            });
        }
    }
    // Also try slightly different pitch & height & squeeze around seed
    for &p in &[88.0, 92.0, 96.0] {
        let wz = min_safe_wz(p, obj_h);
        for &dwz in &[0.0, 0.008] {
            for &sq in &[0.9, 1.4, 2.0] {
                list.push(Cand {
                    pitch_deg: p,
                    ox: seed.ox - if p > 92.0 { 0.005 } else { 0.0 },
                    oy: seed.oy,
                    wz: wz + dwz,
                    open: (0.58 - sx * 5.0).clamp(0.20, 0.56),
                    tip: if sx < 0.018 { 0.28 } else if sx < 0.028 { 0.18 } else { 0.10 },
                    th_sw: 5.0,
                    th_min: if sx < 0.025 { 68.0 } else { 64.0 },
                    th_bend: 0.10,
                    squeeze: sq,
                    rel_s: 1.4,
                    clear_m: 0.0,
                });
            }
        }
    }
    // Also try slightly shifted oy (-0.018, -0.012, -0.006, 0.0)
    for &oy in &[-0.020, -0.014, -0.008, 0.0] {
        list.push(Cand {
            oy,
            wz: base_wz,
            pitch_deg: 90.0,
            th_sw: 5.0,
            ..seed.clone()
        });
    }
    dedup_cands(list)
}

fn round2_refine(thing: &ThingSpec, best: &Cand) -> Vec<Cand> {
    let half = thing.resting_half_extents();
    let obj_h = half.z * 2.0;
    let mut list = vec![best.clone()];
    if thing.from_side {
        for dox in [-0.002, -0.001, 0.0, 0.001, 0.002] {
            for doy in [-0.002, -0.001, 0.0, 0.001, 0.002] {
                for &th_sw in &[(best.th_sw - 5.0).max(5.0), best.th_sw, (best.th_sw + 5.0).min(30.0)] {
                    list.push(Cand {
                        ox: best.ox + dox,
                        oy: best.oy + doy,
                        th_sw,
                        ..best.clone()
                    });
                }
            }
        }
        return dedup_cands(list);
    }

    for dox in [-0.003, -0.0015, 0.0, 0.0015, 0.003] {
        for &dtip in &[-0.04, 0.0, 0.04] {
            for &dthm in &[-2.0, 0.0, 2.0] {
                let wz = best.wz.max(min_safe_wz(best.pitch_deg, obj_h));
                list.push(Cand {
                    ox: best.ox + dox,
                    wz,
                    tip: (best.tip + dtip).clamp(0.04, 0.42),
                    th_min: (best.th_min + dthm).clamp(58.0, 76.0),
                    ..best.clone()
                });
            }
        }
    }
    for &doy in &[-0.004, -0.002, 0.002, 0.004] {
        list.push(Cand {
            oy: best.oy + doy,
            ..best.clone()
        });
    }
    for &dsq in &[-0.2, 0.0, 0.3] {
        for &dwz in &[0.0, 0.003, 0.006] {
            let wz = (best.wz + dwz).max(min_safe_wz(best.pitch_deg, obj_h));
            list.push(Cand {
                wz,
                squeeze: (best.squeeze + dsq).clamp(0.7, 2.5),
                ..best.clone()
            });
        }
    }
    for &dopen in &[-0.04, 0.0, 0.04] {
        list.push(Cand {
            open: (best.open + dopen).clamp(0.14, 0.58),
            ..best.clone()
        });
    }
    dedup_cands(list)
}

fn eval_parallel(
    spec: &ModelSpec,
    cfg: &GripConfig,
    thing: &ThingSpec,
    cands: &[Cand],
    iters: usize,
) -> Vec<Eval> {
    let workers = 6usize.min(cands.len().max(1));
    std::thread::scope(|s| {
        let chunk = cands.len().div_ceil(workers);
        let handles: Vec<_> = cands
            .chunks(chunk)
            .map(|ch| {
                s.spawn(move || {
                    ch.iter()
                        .map(|c| eval_one(spec, cfg, thing, c, iters))
                        .collect::<Vec<_>>()
                })
            })
            .collect();
        handles.into_iter().flat_map(|h| h.join().unwrap()).collect()
    })
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut only: Option<Vec<String>> = None;
    let mut save = false;
    let mut include_clean = false;
    let mut iters = 36usize;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--only" => {
                if let Some(s) = args.get(i + 1) {
                    only = Some(
                        s.split(',')
                            .map(|x| x.trim().to_ascii_lowercase())
                            .filter(|x| !x.is_empty())
                            .collect(),
                    );
                }
                i += 2;
            }
            "--iters" => {
                iters = args.get(i + 1).and_then(|s| s.parse().ok()).unwrap_or(36);
                i += 2;
            }
            "--save" => {
                save = true;
                i += 1;
            }
            "--include-clean" => {
                include_clean = true;
                i += 1;
            }
            _ => i += 1,
        }
    }

    let spec = ModelSpec::load_from_toml(DEFAULT_HAND_TOML).expect("load hand3.toml");
    let cfg = GripConfig::load_from_toml(DEFAULT_GRIP_TOML).expect("load grip.toml");
    let things = ThingSpec::load_from_toml(DEFAULT_THINGS_TOML).expect("load things.toml");
    let mut db = RecipeDb::load(DEFAULT_RECIPES_JSON);

    let targets: Vec<&ThingSpec> = things
        .iter()
        .filter(|t| {
            if t.later_edge {
                return false;
            }
            if let Some(ref filter) = only {
                let n = t.name.to_ascii_lowercase();
                let sl = slugify(&t.name);
                return filter.iter().any(|f| f == &n || f == &sl);
            }
            if include_clean {
                return true;
            }
            let slug = slugify(&t.name);
            match db.get(&slug) {
                Some(r) => r.grade != "clean",
                None => true,
            }
        })
        .collect();

    println!(
        "=== Multi-Pose Floor-Safe Search — {} objects (6 threads, it={iters}, save={save}) ===",
        targets.len()
    );
    let t0 = Instant::now();
    let mut improved = 0usize;
    let mut became_clean = 0usize;

    for thing in targets {
        let ot = Instant::now();
        let slug = slugify(&thing.name);
        let plan_seed = cand_from_plan(thing, &cfg);
        let seed = db
            .get(&slug)
            .map(cand_from_recipe)
            .unwrap_or_else(|| plan_seed.clone());
        let before = eval_one(&spec, &cfg, thing, &seed, iters);

        // Round 1: structured FK-guided multi-pose search
        let r1_cands = round1_cands(thing, &seed, &plan_seed);
        let mut r1 = eval_parallel(&spec, &cfg, thing, &r1_cands, iters);
        r1.sort_by(|a, b| a.score.total_cmp(&b.score));
        let mut best = r1[0].clone();

        // Round 2: fine local refinement around Round 1 winner (skip if already very clean!)
        let mut total_tries = 1 + r1_cands.len();
        if best.result.grade != Grade::Clean || best.max_floor_fn > 0.5 || best.result.place_err_mm > 5.0 {
            let r2_cands = round2_refine(thing, &best.cand);
            let mut r2 = eval_parallel(&spec, &cfg, thing, &r2_cands, iters);
            r2.sort_by(|a, b| a.score.total_cmp(&b.score));
            total_tries += r2_cands.len();
            if r2[0].score < best.score {
                best = r2[0].clone();
            }
        }

        let won = best.score + 0.05 < before.score
            && (best.max_floor_fn <= 3.0 || best.max_floor_fn < before.max_floor_fn);
        let tag = if won {
            improved += 1;
            if best.result.grade == Grade::Clean && before.result.grade != Grade::Clean {
                became_clean += 1;
                "NEW CLEAN"
            } else {
                "BETTER"
            }
        } else {
            "keep"
        };

        println!(
            "{:<22} | {:3} tries {:4.1}s | {:9} (fl{:4.0}N) -> {:9} (fl{:4.0}N off={:4.1} sl={:4.1} sh={:4.1} ct={:4.1}° et={:4.1}° td={:+.2} fd={:+.2}) | {}",
            thing.name,
            total_tries,
            ot.elapsed().as_secs_f64(),
            before.result.grade.label(),
            before.max_floor_fn,
            best.result.grade.label(),
            best.max_floor_fn,
            best.result.place_err_mm,
            best.result.carry_slip_mm,
            best.result.shove_mm,
            best.result.carry_tilt_deg,
            best.result.after_tilt_deg,
            best.result.thumb_dot,
            best.result.finger_dot,
            tag,
        );

        if save && won {
            let c = &best.cand;
            let recipe = GripRecipe {
                id: slug,
                shape: shape_label(thing.shape).to_string(),
                size_mm: thing.size_mm.clone(),
                standing: thing.standing,
                weight_g: thing.weight_g,
                approach: best.result.approach.label().to_string(),
                mode: best.result.mode.label().to_string(),
                pitch_deg: (c.pitch_deg * 10.0).round() * 0.1,
                obj_offset_x_m: (c.ox * 10000.0).round() * 0.0001,
                obj_offset_y_m: (c.oy * 10000.0).round() * 0.0001,
                wrist_z_m: (c.wz * 10000.0).round() * 0.0001,
                thumb_swing_deg: (c.th_sw * 10.0).round() * 0.1,
                thumb_start_lift_deg: 90.0,
                thumb_min_lift_deg: (c.th_min * 10.0).round() * 0.1,
                thumb_bend: (c.th_bend * 100.0).round() * 0.01,
                above_base_open: (c.open * 100.0).round() * 0.01,
                above_tip_close: (c.tip * 100.0).round() * 0.01,
                squeeze_scale: (c.squeeze * 100.0).round() * 0.01,
                release_s: (c.rel_s * 100.0).round() * 0.01,
                place_clear_m: (c.clear_m * 10000.0).round() * 0.0001,
                iters,
                grade: best.result.grade.label().to_string(),
                peak_lift_mm: (best.result.peak_lift_mm * 10.0).round() * 0.1,
                place_err_mm: (best.result.place_err_mm * 10.0).round() * 0.1,
                after_tilt_deg: (best.result.after_tilt_deg * 10.0).round() * 0.1,
                quality: (best.avg_q * 100.0).round() * 0.01,
                note: format!(
                    "search_grips ({} tries, fl={:.1}N, td={:+.2}, fd={:+.2})",
                    total_tries, best.max_floor_fn, best.result.thumb_dot, best.result.finger_dot
                ),
            };
            db.upsert(recipe);
            // Flush after every saved object so progress is never lost.
            db.save(DEFAULT_RECIPES_JSON).expect("save recipes.json");
        }
    }

    println!(
        "=== Done in {:.1}s: improved={improved}, newly_clean={became_clean} ===",
        t0.elapsed().as_secs_f64()
    );
}
