//! Runs Hand 3 loaded purely from `robot/config/hand3.toml` and `workbench/config/things.toml`
//! across every `from = "side"` object, measuring exact outcomes and 1-core vs 6-core speed.

use std::time::Instant;

use workbench::{spawn_thing};
use workbench::{
    Body, DEFAULT_HAND_SIDE_TOML, DEFAULT_THINGS_TOML, Hand, HandCommand, Material, ModelSpec,
    Quat, Shape, ThingSpec, Vec3, World,
};

const DT: f64 = 0.001;
const G: f64 = 9.81;
const SIM_S: f64 = 3.0;

#[derive(Debug)]
struct GraspOutcome {
    name: String,
    mass_g: f64,
    lifted_mm: f64,
    tilt_deg: f64,
    force_n: f64,
    ms: f64,
}

fn palm_face_x(spec: &ModelSpec) -> f64 {
    spec.bodies
        .iter()
        .find(|b| b.name == "palm")
        .and_then(|b| match b.shape {
            Shape::Box { half } => Some(half.x),
            _ => None,
        })
        .unwrap_or(0.0)
}

fn run_side_grasp(spec: &ModelSpec, thing: &ThingSpec) -> GraspOutcome {
    let t0 = Instant::now();
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.solver_cfg.iterations = 48;
    w.add_body(Body::plane(Vec3::Z, 0.0, Material::rigid(0.6, 0.0)));

    let half = thing.resting_half_extents();
    let obj_x = palm_face_x(spec) + half.x + 0.016;
    let obj = spawn_thing(thing, &mut w, obj_x, 0.0);

    // Wrist height matched to object center (clamped so fingers stay clear of table).
    let wrist_z = half.z.max(0.062).min(0.115);
    let gap_y = half.y + 0.009; // 9 mm clear on each side before closing
    let wrist0 = Vec3::new(0.0, 0.0, wrist_z);
    let mut hand = Hand::from_spec(&mut w, spec, wrist0, Quat::IDENTITY, gap_y)
        .expect("failed to spawn hand from TOML");

    let steps = (SIM_S / DT).round() as usize;
    let close_goal = if thing.weight_g >= 700.0 { 0.80 } else { 0.65 };
    let mut max_f = 0.0_f64;

    for s in 0..steps {
        let t = s as f64 * DT;
        let c = (t / 0.65).min(1.0);
        hand.apply_command(
            &mut w,
            HandCommand {
                close: [c * close_goal, c * close_goal * 0.9, c * 0.62],
                thumb_root_rad: c * 0.25,
                ..Default::default()
            },
            DT,
        );
        let lift_t = ((t - 0.95) / 1.15).clamp(0.0, 1.0);
        let ease = lift_t * lift_t * lift_t * (10.0 + lift_t * (-15.0 + 6.0 * lift_t));
        hand.move_wrist(&mut w, wrist0 + Vec3::new(0.0, 0.0, 0.10 * ease), DT);
        w.step(DT);
        if s % 50 == 0 {
            max_f = max_f.max(hand.contact_force_on(&w, obj, DT));
        }
    }

    let lifted_mm = (w.bodies[obj].pos.z - half.z) * 1000.0;
    let tilt_deg = w.bodies[obj]
        .quat
        .rotate(Vec3::Z)
        .z
        .clamp(-1.0, 1.0)
        .acos()
        .to_degrees();
    GraspOutcome {
        name: thing.name.clone(),
        mass_g: thing.weight_g,
        lifted_mm,
        tilt_deg,
        force_n: max_f,
        ms: t0.elapsed().as_secs_f64() * 1000.0,
    }
}

fn main() {
    let spec = ModelSpec::load_from_toml(DEFAULT_HAND_SIDE_TOML).expect("failed to load config/hand3_side.toml");
    let all_things = ThingSpec::load_from_toml(DEFAULT_THINGS_TOML).expect("failed to load config/things.toml");
    let side_things: Vec<&ThingSpec> = all_things
        .iter()
        .filter(|t| t.from_side && !t.later_edge)
        .collect();

    println!(
        "Loaded {} ({} bodies, {} joints, {} tendons, {} servos, {} couplings) and {} things ({} side-grasp)",
        spec.name,
        spec.bodies.len(),
        spec.joints.len(),
        spec.tendons.len(),
        spec.servos.len(),
        spec.couplings.len(),
        all_things.len(),
        side_things.len()
    );
    println!("--- Single-core run (3.0 s sim per object, dt = 1 ms) ---");
    let t_seq = Instant::now();
    let mut passed = 0usize;
    for t in &side_things {
        let r = run_side_grasp(&spec, t);
        let ok = r.lifted_mm > 65.0;
        if ok {
            passed += 1;
        }
        println!(
            "  {:4} | {:22} | {:6.0} g | lift {:5.1} mm | tilt {:4.1}° | maxF {:5.1} N | {:5.0} ms",
            if ok { "PASS" } else { "FAIL" },
            r.name,
            r.mass_g,
            r.lifted_mm,
            r.tilt_deg,
            r.force_n,
            r.ms
        );
    }
    let seq_ms = t_seq.elapsed().as_secs_f64() * 1000.0;
    println!(
        "Single-core total: {passed}/{} lifted | {:.0} ms wall ({:.1}x real-time)",
        side_things.len(),
        seq_ms,
        (side_things.len() as f64 * SIM_S * 1000.0) / seq_ms
    );

    // Parallel batch across 6 worker threads (zero external crates!).
    let workers = 6usize.min(side_things.len().max(1));
    let t_par = Instant::now();
    let par_results: Vec<GraspOutcome> = std::thread::scope(|s| {
        let chunk_size = side_things.len().div_ceil(workers);
        let handles: Vec<_> = side_things
            .chunks(chunk_size)
            .map(|chunk| {
                let spec_ref = &spec;
                s.spawn(move || {
                    chunk
                        .iter()
                        .map(|t| run_side_grasp(spec_ref, t))
                        .collect::<Vec<_>>()
                })
            })
            .collect();
        handles
            .into_iter()
            .flat_map(|h| h.join().unwrap())
            .collect()
    });
    let par_ms = t_par.elapsed().as_secs_f64() * 1000.0;
    let par_pass = par_results.iter().filter(|r| r.lifted_mm > 65.0).count();
    println!(
        "6-core batch total: {par_pass}/{} lifted | {:.0} ms wall ({:.1}x real-time, {:.2}x speedup)",
        par_results.len(),
        par_ms,
        (par_results.len() as f64 * SIM_S * 1000.0) / par_ms,
        seq_ms / par_ms
    );
}
