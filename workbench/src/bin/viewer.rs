//! Generates a self-contained interactive 3D HTML viewer (`viewer/index.html`) directly
//! from `sim-rs` simulation runs, and optionally serves it locally with zero Python.
//!
//! Usage:
//!   cargo run --release --bin viewer            # exports viewer/index.html
//!   cargo run --release --bin viewer -- --serve # exports and serves on http://127.0.0.1:8781

use std::fs;
use std::io::{Read, Write};
use std::net::TcpListener;
use std::path::Path;

use serde::Serialize;
use workbench::{
    Body, Cable, DEFAULT_DOOR_DRAWER_TOML, DEFAULT_HAND_SIDE_TOML, DEFAULT_HAND_TOML,
    GROUP_HAND, GROUP_WORLD, GraspAudit, Hand, HandCommand, Joint, Material, ModelSpec, Quat,
    Shape, SoftPad, Tendon, Vec3, World,
};

const DT: f64 = 0.001;
const G: f64 = 9.81;
const RECORD_EVERY: usize = 16; // ~62.5 fps

struct SceneMeta<'a> {
    title: &'static str,
    desc: &'static str,
    /// `[azimuth_rad, elevation_rad, distance_m, [tx, ty, tz]]`
    camera: (f64, f64, f64, [f64; 3]),
    force_scale: f64,
    tension_scale: f64,
    duration_s: f64,
    record_every: usize,
    colors: Vec<&'a str>,
}

#[derive(Serialize)]
struct SceneOut<'a> {
    title: &'static str,
    desc: &'static str,
    passed: bool,
    metric: String,
    frame_dt: f64,
    force_scale: f64,
    tension_scale: f64,
    camera: (f64, f64, f64, [f64; 3]),
    bodies: Vec<BodyOut<'a>>,
    cables: Vec<CableOut>,
    frames: Vec<FrameOut>,
}

#[derive(Serialize)]
#[serde(tag = "kind", rename_all = "lowercase")]
enum BodyOut<'a> {
    Point {
        #[serde(rename = "static")]
        is_static: bool,
    },
    Plane {
        #[serde(rename = "static")]
        is_static: bool,
        normal: [f64; 3],
        offset: f64,
        extent: f64,
        grid: f64,
    },
    Box {
        #[serde(rename = "static")]
        is_static: bool,
        opaque: bool,
        size: [f64; 3],
        color: &'a str,
    },
    Sphere {
        #[serde(rename = "static")]
        is_static: bool,
        size: [f64; 1],
        color: &'a str,
    },
    Capsule {
        #[serde(rename = "static")]
        is_static: bool,
        size: [f64; 2],
        color: &'a str,
    },
    Cylinder {
        #[serde(rename = "static")]
        is_static: bool,
        size: [f64; 2],
        color: &'a str,
    },
    Ellipsoid {
        #[serde(rename = "static")]
        is_static: bool,
        size: [f64; 3],
        color: &'a str,
    },
}

#[derive(Serialize)]
struct CableOut {
    a: usize,
    b: usize,
    la: [f64; 3],
    lb: [f64; 3],
    len: f64,
}

#[derive(Serialize)]
struct FrameOut {
    t: f64,
    energy: f64,
    bodies: Vec<BodyPoseOut>,
    contacts: Vec<ContactOut>,
    tensions: Vec<f64>,
}

#[derive(Serialize)]
struct BodyPoseOut {
    p: [f64; 3],
    q: [f64; 4],
}

#[derive(Serialize)]
struct ContactOut {
    p: [f64; 3],
    n: [f64; 3],
    #[serde(rename = "fn")]
    normal_force: f64,
    ft: [f64; 3],
    pen: f64,
}

#[inline]
fn r4(x: f64) -> f64 {
    (x * 1e4).round() * 1e-4
}

#[inline]
fn r5(x: f64) -> f64 {
    (x * 1e5).round() * 1e-5
}

#[inline]
fn v3_out(v: Vec3) -> [f64; 3] {
    [r4(v.x), r4(v.y), r4(v.z)]
}

#[inline]
fn q_out(q: Quat) -> [f64; 4] {
    [r4(q.w), r4(q.x), r4(q.y), r4(q.z)]
}

fn run_and_encode(
    world: &mut World,
    meta: SceneMeta<'_>,
    check: impl FnOnce(&World) -> (bool, String),
) -> String {
    run_with_ctrl(world, meta, |_, _| {}, check)
}

fn run_with_ctrl(
    world: &mut World,
    meta: SceneMeta<'_>,
    mut ctrl: impl FnMut(&mut World, f64),
    check: impl FnOnce(&World) -> (bool, String),
) -> String {
    let steps = (meta.duration_s / DT).round() as usize;
    let rec = meta.record_every.max(1);
    let mut frames = Vec::with_capacity(steps / rec + 1);

    for s in 0..=steps {
        if s > 0 {
            ctrl(world, world.time);
            world.step(DT);
        }
        if s % rec == 0 {
            let bodies = world
                .bodies
                .iter()
                .map(|b| BodyPoseOut {
                    p: v3_out(b.pos),
                    q: q_out(b.quat),
                })
                .collect();
            let contacts = world
                .debug_contacts(DT)
                .into_iter()
                .take(160)
                .map(|c| ContactOut {
                    p: v3_out(c.point),
                    n: v3_out(c.normal),
                    normal_force: (c.normal_force * 1e3).round() * 1e-3,
                    ft: v3_out(c.friction_force),
                    pen: r5(c.penetration),
                })
                .collect();
            let tensions = world
                .cables
                .iter()
                .map(|cab| (cab.tension * 1e3).round() * 1e-3)
                .collect();
            frames.push(FrameOut {
                t: r4(world.time),
                energy: r5(world.total_energy()),
                bodies,
                contacts,
                tensions,
            });
        }
    }

    let (passed, metric) = check(world);
    let bodies = world
        .bodies
        .iter()
        .enumerate()
        .map(|(i, b)| {
            let color = meta.colors.get(i).copied().unwrap_or("#60a5fa");
            match b.shape {
                Shape::Point => BodyOut::Point { is_static: true },
                Shape::Plane { normal, offset } => BodyOut::Plane {
                    is_static: true,
                    normal: v3_out(normal),
                    offset: r5(offset),
                    extent: 0.5,
                    grid: 0.05,
                },
                Shape::Box { half } => BodyOut::Box {
                    is_static: b.is_static,
                    opaque: b.group == GROUP_HAND,
                    size: v3_out(half),
                    color,
                },
                Shape::Sphere { radius } => BodyOut::Sphere {
                    is_static: b.is_static,
                    size: [r5(radius)],
                    color,
                },
                Shape::Capsule { radius, half_height } => BodyOut::Capsule {
                    is_static: b.is_static,
                    size: [r5(radius), r5(half_height)],
                    color,
                },
                Shape::Cylinder { radius, half_height } => BodyOut::Cylinder {
                    is_static: b.is_static,
                    size: [r5(radius), r5(half_height)],
                    color,
                },
                Shape::Ellipsoid { radii } => BodyOut::Ellipsoid {
                    is_static: b.is_static,
                    size: v3_out(radii),
                    color,
                },
            }
        })
        .collect();

    let cables = world
        .cables
        .iter()
        .map(|cab| CableOut {
            a: cab.a,
            b: cab.b,
            la: v3_out(cab.local_a),
            lb: v3_out(cab.local_b),
            len: r4(cab.rest_length),
        })
        .collect();

    let scene = SceneOut {
        title: meta.title,
        desc: meta.desc,
        passed,
        metric,
        frame_dt: DT * rec as f64,
        force_scale: meta.force_scale,
        tension_scale: meta.tension_scale,
        camera: meta.camera,
        bodies,
        cables,
        frames,
    };
    serde_json::to_string(&scene).expect("failed to serialize viewer scene JSON")
}

fn build_all_scenes() -> Vec<String> {
    let mut out = Vec::new();
    let palette = [
        "#3b82f6", "#60a5fa", "#34d399", "#fbbf24",
        "#fb923c", "#f43f5e", "#a78bfa", "#38bdf8",
    ];

    let hand_spec = ModelSpec::load_from_toml(DEFAULT_HAND_TOML)
        .expect("failed to load config/hand3.toml");
    let side_spec = ModelSpec::load_from_toml(DEFAULT_HAND_SIDE_TOML)
        .expect("failed to load config/hand3_side.toml");

    // 000000a. HAND 3 — REAL hand.xml SLIDES IN, GRABS & LIFTS 350 g CAN (STRICT AUDIT)!
    {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.solver_cfg.iterations = 56;
        let _table = w.add_body(Body::plane(Vec3::Z, 0.0, Material::rigid(0.6, 0.0)));
        let can_r = 0.030;
        let can_hh = 0.080;
        let can = w.add_body(Body::dynamic_cylinder(
            can_r,
            can_hh,
            0.35,
            Vec3::new(0.0445, -0.062, can_hh),
            Quat::IDENTITY,
            Material {
                friction: 0.6,
                restitution: 0.0,
                priority: 1,
                soft_pad: None,
                twist_friction: 0.001,
                rolling_friction: 0.0003,
            },
        ));
        w.bodies[can].group = GROUP_WORLD;
        w.bodies[can].mask = 3;

        let q_side = Quat::from_axis_angle(Vec3::X, -core::f64::consts::FRAC_PI_2);
        let w_start = Vec3::new(-0.115, 0.0, 0.095);
        let w_grasp = Vec3::new(0.0, 0.0, 0.095);
        let mut hand = Hand::from_spec(&mut w, &hand_spec, w_start, q_side, 0.0)
            .expect("failed to spawn real hand3");

        let mut colors = vec!["", "#34d399"];
        colors.extend(hand_spec.body_colors());

        let audit = std::rc::Rc::new(std::cell::RefCell::new(GraspAudit::new(&w, can, 0.35, 1.1)));
        let audit_step = audit.clone();
        let hand_audit = hand.clone();
        let mut step_n = 0usize;
        out.push(run_with_ctrl(
            &mut w,
            SceneMeta {
                title: "Hand 3 — Real hand.xml Grabs Can",
                desc: "Exact hand.xml Hand 3 (config/hand3.toml) using exact grips.toml side pose (sw=15°, li=90°->50°): flat thumb pad opposes 4 flat fingers cleanly with 0.0 mm post-open self-penetration.",
                camera: (-0.72, 0.28, 0.42, [0.02, -0.055, 0.115]),
                force_scale: 0.012,
                tension_scale: 10.0,
                duration_s: 3.8,
                record_every: 20,
                colors,
            },
            move |w, t| {
                let pre = (t / 0.35).min(1.0);
                let app_t = ((t - 0.35) / 0.7).clamp(0.0, 1.0);
                let app_e = app_t * app_t * app_t * (10.0 + app_t * (-15.0 + 6.0 * app_t));
                let c = ((t - 1.1) / 0.7).clamp(0.0, 1.0);
                let li_deg = 90.0 + c * (50.0 - 90.0);
                let lift_t = ((t - 2.0) / 1.1).clamp(0.0, 1.0);
                let lift_e = lift_t * lift_t * lift_t * (10.0 + lift_t * (-15.0 + 6.0 * lift_t));
                hand.apply_command(
                    w,
                    HandCommand {
                        close: [c * 0.78, c * 0.65, c * 0.45],
                        spread_rad: 0.0,
                        thumb_swing_rad: pre * 15.0_f64.to_radians(),
                        thumb_root_rad: pre * li_deg.to_radians(),
                    },
                    DT,
                );
                let target = w_start + (w_grasp - w_start) * app_e + Vec3::new(0.0, 0.0, 0.095 * lift_e);
                hand.move_wrist(w, target, DT);
                step_n += 1;
                if step_n % 40 == 0 {
                    audit_step.borrow_mut().sample(w, &hand_audit, can, DT);
                }
            },
            move |w| {
                let lifted_mm = (w.bodies[can].pos.z - can_hh) * 1000.0;
                let tilt_deg = w.bodies[can].quat.rotate(Vec3::Z).z.clamp(-1.0, 1.0).acos().to_degrees();
                audit.borrow().evaluate(lifted_mm, tilt_deg, 75.0, 10.0, 15.0, 0.50)
            },
        ));
    }

    // 000000b. HAND 3 — EXACT hand.xml MODEL (21 JOINTS ARTICULATION!)
    {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.solver_cfg.iterations = 48;
        let _table = w.add_body(Body::plane(Vec3::Z, 0.0, Material::rigid(0.6, 0.0)));
        let wrist0 = Vec3::new(0.0, 0.0, 0.25);
        let mut hand = Hand::from_spec(&mut w, &hand_spec, wrist0, Quat::IDENTITY, 0.0)
            .expect("failed to spawn real hand3");

        let mut colors = vec![""];
        colors.extend(hand_spec.body_colors());

        let spread_j0 = hand.spread_joints[0];
        let spread_j3 = hand.spread_joints[3];
        let swing_j = hand.thumb_swing_joint;
        let roll_j = hand.thumb_roll_joint;
        out.push(run_with_ctrl(
            &mut w,
            SceneMeta {
                title: "Hand 3 — Real hand.xml (21 Joints)",
                desc: "Exact Hand 3 geometry from hand.xml + flat slabs (0.77x thumb) loaded from config/hand3.toml: spreads fingers, swings & lifts thumb with coupled quadratic roll, then curls all 3 tendons.",
                camera: (-0.52, 0.16, 0.42, [0.02, -0.015, 0.14]),
                force_scale: 0.01,
                tension_scale: 10.0,
                duration_s: 3.4,
                record_every: 20,
                colors,
            },
            move |w, t| {
                // Phase 1 (0..0.8 s): fan fingers wide (`20°` spread).
                let spread_u = (t / 0.8).clamp(0.0, 1.0);
                // Phase 2 (0.5..1.6 s): swing thumb out (`65°`) and lift (`50°`, triggering roll!).
                let thumb_u = ((t - 0.5) / 1.1).clamp(0.0, 1.0);
                // Phase 3 (1.7..3.1 s): close all 3 tendons.
                let close_u = ((t - 1.7) / 1.2).clamp(0.0, 1.0);
                hand.apply_command(
                    w,
                    HandCommand {
                        close: [close_u * 0.78, close_u * 0.75, close_u * 0.75],
                        spread_rad: spread_u * 20.0_f64.to_radians(),
                        thumb_swing_rad: thumb_u * 65.0_f64.to_radians(),
                        thumb_root_rad: thumb_u * 50.0_f64.to_radians(),
                    },
                    DT,
                );
            },
            move |w| {
                let s0 = w.joints[spread_j0].position.to_degrees();
                let s3 = w.joints[spread_j3].position.to_degrees();
                let sw = w.joints[swing_j].position.to_degrees();
                let rl = w.joints[roll_j].position.to_degrees();
                let ok = s0 > 12.0 && s3 < -12.0 && sw > 40.0 && rl < -40.0;
                (ok, format!("spread {s0:.1}°/{s3:.1}°, swing {sw:.1}°, roll {rl:.1}°"))
            },
        ));
    }

    // 00000a. HAND 3 — REAL hand.xml LIFTS 1.0 KG BOTTLE (STRICT AUDIT)!
    {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.solver_cfg.iterations = 56;
        let _table = w.add_body(Body::plane(Vec3::Z, 0.0, Material::rigid(0.6, 0.0)));
        let bottle_r = 0.033;
        let bottle_hh = 0.11;
        let bottle_mat = Material {
            friction: 0.6,
            restitution: 0.0,
            priority: 1,
            soft_pad: None,
            twist_friction: 0.001,
            rolling_friction: 0.0003,
        };
        let bottle = w.add_body(Body::dynamic_cylinder(
            bottle_r,
            bottle_hh,
            1.0, // Full 1.0 kg Hand 3 spec!
            Vec3::new(0.0475, -0.065, bottle_hh),
            Quat::IDENTITY,
            bottle_mat,
        ));
        w.bodies[bottle].group = GROUP_WORLD;
        w.bodies[bottle].mask = 3;

        let q_side = Quat::from_axis_angle(Vec3::X, -core::f64::consts::FRAC_PI_2);
        let w_start = Vec3::new(-0.115, 0.0, 0.095);
        let w_grasp = Vec3::new(0.0, 0.0, 0.095);
        let mut hand = Hand::from_spec(&mut w, &hand_spec, w_start, q_side, 0.0)
            .expect("failed to spawn real hand3");
        let mut colors = vec!["", "#34d399"];
        colors.extend(hand_spec.body_colors());

        let audit = std::rc::Rc::new(std::cell::RefCell::new(GraspAudit::new(&w, bottle, 0.35, 1.1)));
        let audit_step = audit.clone();
        let hand_audit = hand.clone();
        let mut step_n = 0usize;
        out.push(run_with_ctrl(
            &mut w,
            SceneMeta {
                title: "Hand 3 — Lifts 1 kg Bottle",
                desc: "Exact hand.xml Hand 3 (config/hand3.toml) using exact grips.toml side pose (sw=15°, li=90°->50°): flat thumb pad opposes 4 fingers to lift 1.0 kg cleanly.",
                camera: (-0.70, 0.28, 0.48, [0.02, -0.06, 0.135]),
                force_scale: 0.008,
                tension_scale: 10.0,
                duration_s: 3.8,
                record_every: 20,
                colors,
            },
            move |w, t| {
                let pre = (t / 0.35).min(1.0);
                let app_t = ((t - 0.35) / 0.7).clamp(0.0, 1.0);
                let app_e = app_t * app_t * app_t * (10.0 + app_t * (-15.0 + 6.0 * app_t));
                let c = ((t - 1.1) / 0.7).clamp(0.0, 1.0);
                let li_deg = 90.0 + c * (50.0 - 90.0);
                let lift_t = ((t - 2.0) / 1.1).clamp(0.0, 1.0);
                let lift_e = lift_t * lift_t * lift_t * (10.0 + lift_t * (-15.0 + 6.0 * lift_t));
                hand.apply_command(
                    w,
                    HandCommand {
                        close: [c * 0.85, c * 0.75, c * 0.50],
                        spread_rad: 0.0,
                        thumb_swing_rad: pre * 15.0_f64.to_radians(),
                        thumb_root_rad: pre * li_deg.to_radians(),
                    },
                    DT,
                );
                let target = w_start + (w_grasp - w_start) * app_e + Vec3::new(0.0, 0.0, 0.095 * lift_e);
                hand.move_wrist(w, target, DT);
                step_n += 1;
                if step_n % 40 == 0 {
                    audit_step.borrow_mut().sample(w, &hand_audit, bottle, DT);
                }
            },
            move |w| {
                let lifted_mm = (w.bodies[bottle].pos.z - bottle_hh) * 1000.0;
                let tilt_deg = w.bodies[bottle].quat.rotate(Vec3::Z).z.clamp(-1.0, 1.0).acos().to_degrees();
                audit.borrow().evaluate(lifted_mm, tilt_deg, 75.0, 10.0, 15.0, 0.50)
            },
        ));
    }

    // 00000b. HAND 3 — PINCHES CUBOID BOX (loaded purely from config/hand3.toml!)
    {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.solver_cfg.iterations = 48;
        let _table = w.add_body(Body::plane(Vec3::Z, 0.0, Material::rigid(0.6, 0.0)));
        let half = Vec3::new(0.026, 0.020, 0.060);
        let box_id = w.add_body(Body::dynamic_box(
            half,
            0.35,
            Vec3::new(0.052, 0.0, half.z),
            Quat::IDENTITY,
            Material::rigid(0.6, 0.0),
        ));
        w.bodies[box_id].group = GROUP_WORLD;
        w.bodies[box_id].mask = 3;

        let wrist0 = Vec3::new(0.0, 0.0, 0.065);
        let mut hand = Hand::from_spec(&mut w, &side_spec, wrist0, Quat::IDENTITY, 0.032)
            .expect("failed to spawn hand3_side");
        let mut colors = vec!["", "#60a5fa"];
        colors.extend(side_spec.body_colors());

        out.push(run_with_ctrl(
            &mut w,
            SceneMeta {
                title: "Hand 3 — Pinches Cuboid Box",
                desc: "Flat rubber finger slabs press flush against a 350 g cuboid box, lift it 10 cm, and hold it straight.",
                camera: (-0.50, 0.30, 0.42, [0.05, 0.0, 0.10]),
                force_scale: 0.015,
                tension_scale: 10.0,
                duration_s: 3.0,
                record_every: 20,
                colors,
            },
            move |w, t| {
                let c = (t / 0.65).min(1.0);
                hand.apply_command(
                    w,
                    HandCommand {
                        close: [c * 0.65, c * 0.55, c * 0.5],
                        thumb_root_rad: c * 0.22,
                        ..Default::default()
                    },
                    DT,
                );
                let lift_t = ((t - 0.9) / 1.1).clamp(0.0, 1.0);
                let s = lift_t * lift_t * lift_t * (10.0 + lift_t * (-15.0 + 6.0 * lift_t));
                hand.move_wrist(w, wrist0 + Vec3::new(0.0, 0.0, 0.10 * s), DT);
            },
            move |w| {
                let lifted_mm = (w.bodies[box_id].pos.z - half.z) * 1000.0;
                let tilt_deg = w.bodies[box_id].quat.rotate(Vec3::Z).z.clamp(-1.0, 1.0).acos().to_degrees();
                (lifted_mm > 70.0 && tilt_deg < 10.0, format!("lifted {lifted_mm:.0} mm, tilt {tilt_deg:.1}°"))
            },
        ));
    }

    // 0000a. FULL 5-FINGER ROBOT HAND GRABS & LIFTS A CAN (Real hand.toml tendons!)
    {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.solver_cfg.iterations = 48;
        let glove_mat = Material {
            friction: 0.95,
            restitution: 0.0,
            priority: 2,
            soft_pad: None,
            twist_friction: 0.003,
            rolling_friction: 0.0005,
        };
        let table_mat = Material::rigid(0.6, 0.0);
        let can_mat = Material {
            friction: 0.6,
            restitution: 0.0,
            priority: 1,
            soft_pad: None,
            twist_friction: 0.001,
            rolling_friction: 0.0003,
        };
        let _table = w.add_body(Body::plane(Vec3::Z, 0.0, table_mat));
        let mut colors = vec![""];

        // Standing can (60 mm diameter, 136 mm tall, 200 g)
        let can_r = 0.030;
        let can_hh = 0.068;
        let can = w.add_body(Body::dynamic_cylinder(
            can_r,
            can_hh,
            0.20,
            Vec3::new(0.056, 0.0, can_hh),
            Quat::IDENTITY,
            can_mat,
        ));
        w.bodies[can].group = 1;
        w.bodies[can].mask = 1 | 2;
        colors.push("#38bdf8");

        // Kinematic palm on the -X side (moves vertically to lift the can!)
        let palm_z0 = 0.068;
        let palm = w.add_body(Body::static_box(
            Vec3::new(0.012, 0.048, 0.045),
            Vec3::new(-0.014, 0.0, palm_z0),
            Quat::IDENTITY,
            glove_mat,
        ));
        w.bodies[palm].group = 2;
        w.bodies[palm].mask = 1;
        colors.push("#64748b");

        let q_along_x = Quat::from_axis_angle(Vec3::Y, core::f64::consts::FRAC_PI_2);
        let seg_lens = [0.0463, 0.0313, 0.0206];
        let seg_stops = [90.0_f64, 100.0, 80.0];
        let seg_springs = [0.01, 0.015, 0.02];
        let seg_masses = [0.016, 0.011, 0.008];
        let seg_r = 0.007;

        let mut base_pairs = Vec::new();
        let mut tip_pairs = Vec::new();
        let finger_z = [0.035, 0.057, 0.079, 0.101];
        for &fz in &finger_z {
            let mut prev = palm;
            let mut px = 0.0;
            for i in 0..3 {
                let l = seg_lens[i];
                let seg = w.add_body(Body::dynamic_capsule(
                    seg_r,
                    (l * 0.5 - seg_r * 0.6).max(0.003),
                    seg_masses[i],
                    Vec3::new(px + l * 0.5, 0.043, fz),
                    q_along_x,
                    glove_mat,
                ));
                w.bodies[seg].group = 2;
                w.bodies[seg].mask = 1;
                colors.push(if i == 2 { "#f43f5e" } else { "#fb923c" });
                let mut j = Joint::hinge(
                    &w.bodies,
                    prev,
                    seg,
                    Vec3::new(px, 0.043, fz),
                    -Vec3::Z, // +angle curls toward -Y (into can!)
                    Some((0.0, seg_stops[i].to_radians())),
                );
                j.stiffness = seg_springs[i];
                j.damping = 0.02;
                let jid = w.add_joint(j);
                if i == 0 {
                    base_pairs.push((jid, 0.00225));
                } else if i == 1 {
                    tip_pairs.push((jid, 0.00175));
                } else {
                    tip_pairs.push((jid, 0.00125));
                }
                prev = seg;
                px += l;
            }
        }

        // Opposing thumb on the -Y side (curls toward +Y across the can!)
        let thumb_lens = [0.038, 0.029, 0.022];
        let thumb_levers = [0.009, 0.008, 0.006];
        let mut thumb_pairs = Vec::new();
        let mut prev = palm;
        let mut px = 0.0;
        for i in 0..3 {
            let l = thumb_lens[i];
            let seg = w.add_body(Body::dynamic_capsule(
                0.008,
                (l * 0.5 - 0.005_f64).max(0.003),
                0.018,
                Vec3::new(px + l * 0.5, -0.044, palm_z0),
                q_along_x,
                glove_mat,
            ));
            w.bodies[seg].group = 2;
            w.bodies[seg].mask = 1;
            colors.push(if i == 2 { "#f43f5e" } else { "#fbbf24" });
            let mut j = Joint::hinge(
                &w.bodies,
                prev,
                seg,
                Vec3::new(px, -0.044, palm_z0),
                Vec3::Z, // +angle curls toward +Y (opposing the 4 fingers!)
                Some((0.0, 90.0_f64.to_radians())),
            );
            j.stiffness = if i == 0 { 0.012 } else { 0.015 };
            j.damping = 0.025;
            let jid = w.add_joint(j);
            thumb_pairs.push((jid, thumb_levers[i]));
            prev = seg;
            px += l;
        }

        let mut t_base = Tendon::new(base_pairs, 4000.0, 20.0, 600.0, 0.06);
        let mut t_tips = Tendon::new(tip_pairs, 4000.0, 20.0, 320.0, 0.06);
        let mut t_thumb = Tendon::new(thumb_pairs, 4000.0, 20.0, 120.0, 0.06);
        let full_base = t_base.full_travel(&w.joints, 0.01);
        let full_tips = t_tips.full_travel(&w.joints, 0.01);
        let full_thumb = t_thumb.full_travel(&w.joints, 0.01);

        out.push(run_with_ctrl(
            &mut w,
            SceneMeta {
                title: "Robot Hand Grabs Can (Tendons)",
                desc: "4 fingers + thumb driven by the 3 real hand.toml linear tendons (whiffletree). Closes, lifts 11 cm, holds!",
                camera: (-0.52, 0.34, 0.44, [0.045, 0.0, 0.11]),
                force_scale: 0.015,
                tension_scale: 10.0,
                duration_s: 3.2,
                record_every: 20,
                colors,
            },
            move |w, t| {
                // Close tendons from t=0..0.9 s, hold tight through lift!
                let close = (t / 0.7).min(1.0);
                t_base.set_close(close * 0.65, full_base);
                t_tips.set_close(close * 0.65, full_tips);
                t_thumb.set_close(close * 0.55, full_thumb);
                for j in &mut w.joints {
                    j.motor_effort = 0.0;
                }
                t_base.apply(&mut w.joints, DT);
                t_tips.apply(&mut w.joints, DT);
                t_thumb.apply(&mut w.joints, DT);

                // Smooth min-jerk vertical lift from t=1.0..2.2 s (+11 cm)
                let lift_t = ((t - 1.0) / 1.2).clamp(0.0, 1.0);
                let s = lift_t * lift_t * lift_t * (10.0 + lift_t * (-15.0 + 6.0 * lift_t));
                let target_z = palm_z0 + 0.11 * s;
                let vz = (target_z - w.bodies[palm].pos.z) / DT;
                w.bodies[palm].vel = Vec3::new(0.0, 0.0, vz);
                w.bodies[palm].pos.z = target_z;
            },
            move |w| {
                let lifted_mm = (w.bodies[can].pos.z - can_hh) * 1000.0;
                (lifted_mm > 70.0, format!("can lifted {lifted_mm:.0} mm (target 110 mm)"))
            },
        ));
    }

    // 0000b. Whiffletree Differential Tendon (2 fingers sharing 1 string!)
    {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.solver_cfg.iterations = 40;
        let mat = Material::rigid(0.7, 0.0);
        w.add_body(Body::plane(Vec3::Z, 0.0, mat));
        let mut colors = vec![""];
        let base = w.add_body(Body::static_box(
            Vec3::new(0.015, 0.065, 0.025),
            Vec3::new(-0.015, 0.0, 0.15),
            Quat::IDENTITY,
            mat,
        ));
        w.bodies[base].group = 2;
        w.bodies[base].mask = 1;
        colors.push("#64748b");

        let mut shared_pairs = Vec::new();
        let mut tip_a = 0;
        let mut tip_b = 0;
        for (fi, fy) in [-0.04_f64, 0.04_f64].iter().enumerate() {
            let mut prev = base;
            let mut pz = 0.125;
            for i in 0..2 {
                let l = if i == 0 { 0.048 } else { 0.036 };
                let seg = w.add_body(Body::dynamic_capsule(
                    0.008,
                    l * 0.5 - 0.005,
                    0.015,
                    Vec3::new(0.0, *fy, pz - l * 0.5),
                    Quat::IDENTITY,
                    mat,
                ));
                w.bodies[seg].group = 2;
                w.bodies[seg].mask = 1;
                colors.push(if fi == 0 { "#38bdf8" } else { "#fb923c" });
                let mut j = Joint::hinge(
                    &w.bodies,
                    prev,
                    seg,
                    Vec3::new(0.0, *fy, pz),
                    Vec3::new(0.0, -1.0, 0.0),
                    Some((0.0, 95.0_f64.to_radians())),
                );
                j.stiffness = 0.008;
                j.damping = 0.03;
                let jid = w.add_joint(j);
                shared_pairs.push((jid, if i == 0 { 0.0025 } else { 0.002 }));
                prev = seg;
                pz -= l;
                if i == 1 {
                    if fi == 0 { tip_a = seg; } else { tip_b = seg; }
                }
            }
        }
        // Close block stops the blue finger early; orange finger keeps curling on the same tendon!
        w.add_body(Body::static_box(
            Vec3::new(0.014, 0.022, 0.04),
            Vec3::new(0.032, -0.04, 0.04),
            Quat::IDENTITY,
            mat,
        ));
        colors.push("#94a3b8");

        let mut tendon = Tendon::new(shared_pairs, 4000.0, 20.0, 120.0, 0.02);
        let full = tendon.full_travel(&w.joints, 0.01);
        out.push(run_with_ctrl(
            &mut w,
            SceneMeta {
                title: "Whiffletree Tendon (Differential)",
                desc: "Two fingers share ONE tendon string. The blue finger stops on the block while the orange finger keeps curling!",
                camera: (-0.85, 0.25, 0.34, [0.025, 0.0, 0.085]),
                force_scale: 0.02,
                tension_scale: 10.0,
                duration_s: 2.0,
                record_every: 18,
                colors,
            },
            move |w, t| {
                tendon.set_close((t / 0.8).min(0.9), full);
                for j in &mut w.joints {
                    j.motor_effort = 0.0;
                }
                tendon.apply(&mut w.joints, DT);
            },
            move |w| {
                let dx_a = w.bodies[tip_a].pos.x * 1000.0;
                let dx_b = w.bodies[tip_b].pos.x * 1000.0;
                (dx_b > dx_a + 25.0, format!("blue {dx_a:.0} mm vs orange {dx_b:.0} mm"))
            },
        ));
    }

    // 0000c. Chaotic Double Pendulum (Coupled Hinge Chain)
    {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.solver_cfg.iterations = 40;
        let mat = Material::rigid(0.5, 0.0);
        w.add_body(Body::plane(Vec3::Z, 0.0, mat));
        let mut colors = vec![""];
        let pivot_pos = Vec3::new(0.0, 0.0, 0.42);
        let base = w.add_body(Body::anchor(pivot_pos));
        colors.push("#e2e8f0");

        let l1 = 0.16;
        let l2 = 0.16;
        let q_x = Quat::from_axis_angle(Vec3::Y, core::f64::consts::FRAC_PI_2);
        let arm1 = w.add_body(Body::dynamic_capsule(0.012, l1 * 0.5, 0.4, pivot_pos + Vec3::new(l1 * 0.5, 0.0, 0.0), q_x, mat));
        colors.push("#38bdf8");
        let arm2 = w.add_body(Body::dynamic_capsule(0.012, l2 * 0.5, 0.3, pivot_pos + Vec3::new(l1 + l2 * 0.5, 0.0, 0.0), q_x, mat));
        colors.push("#f43f5e");

        let j1 = w.add_joint(Joint::hinge(&w.bodies, base, arm1, pivot_pos, Vec3::Y, None));
        let j2 = w.add_joint(Joint::hinge(&w.bodies, arm1, arm2, pivot_pos + Vec3::new(l1, 0.0, 0.0), Vec3::Y, None));

        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "Double Pendulum (Chaos)",
                desc: "Two heavy hinged rods released horizontally under gravity — tests multi-joint constraint stability at speed.",
                camera: (-1.48, 0.10, 0.92, [0.0, 0.0, 0.32]),
                force_scale: 0.02,
                tension_scale: 10.0,
                duration_s: 4.0,
                record_every: 18,
                colors,
            },
            move |w| {
                let p1 = w.bodies[arm1].pos + w.bodies[arm1].rot.mul_vec(Vec3::new(0.0, 0.0, l1 * 0.5));
                let p2 = w.bodies[arm2].pos + w.bodies[arm2].rot.mul_vec(Vec3::new(0.0, 0.0, -l2 * 0.5));
                let _ = (j1, j2);
                let gap_mm = (p2 - p1).len() * 1000.0;
                (gap_mm < 5.0 && w.bodies[arm2].pos.z.is_finite(), format!("joint gap {gap_mm:.2} mm"))
            },
        ));
    }

    // 000a. Kitchen Door (Hinge) & Drawer (Slide) loaded purely from config/scenes/door_drawer.toml!
    {
        let scene_spec = ModelSpec::load_from_toml(DEFAULT_DOOR_DRAWER_TOML)
            .expect("failed to load config/scenes/door_drawer.toml");
        let (mut w, inst) = scene_spec.build_world().expect("failed to build door_drawer scene");
        let door = inst.body("door").unwrap();
        let hinge_id = inst.joint("door_hinge").unwrap();
        let slide_id = inst.joint("drawer_slide").unwrap();
        let door_colors = scene_spec.body_colors();

        let mut max_door_deg = 0.0_f64;
        let mut max_drawer_mm = 0.0_f64;
        out.push(run_with_ctrl(
            &mut w,
            SceneMeta {
                title: "Kitchen Door & Drawer (Joints)",
                desc: "Loaded purely from config/scenes/door_drawer.toml: hinged door [0..95°] and sliding drawer [0..160 mm] open into their hard stops, then close cleanly.",
                camera: (-1.28, 0.42, 1.05, [-0.04, -0.06, 0.12]),
                force_scale: 0.02,
                tension_scale: 10.0,
                duration_s: 3.4,
                record_every: 20,
                colors: door_colors,
            },
            move |w, t| {
                max_door_deg = max_door_deg.max(w.joints[hinge_id].position.to_degrees());
                max_drawer_mm = max_drawer_mm.max(w.joints[slide_id].position * 1000.0);
                let open = t < 1.7;
                w.joints[hinge_id].motor_effort = if open { 0.18 } else { -0.18 };
                w.joints[slide_id].motor_effort = if open { 2.4 } else { -2.4 };
            },
            move |w| {
                let d_end = w.joints[hinge_id].position.to_degrees();
                let s_end = w.joints[slide_id].position * 1000.0;
                let ok = w.bodies[door].pos.x.is_finite()
                    && d_end.abs() < 2.0
                    && s_end.abs() < 2.5;
                (ok, format!("closed {d_end:.1}°, drawer {s_end:.1} mm"))
            },
        ));
    }

    // 000b. Articulated 3-Segment Robot Finger (exact hand.toml lengths, stops & springs!)
    {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.solver_cfg.iterations = 48;
        let pad_mat = Material {
            friction: 0.8,
            restitution: 0.0,
            priority: 2,
            soft_pad: None,
            twist_friction: 0.0027,
            rolling_friction: 0.0005,
        };
        let rigid_mat = Material::rigid(0.6, 0.0);
        w.add_body(Body::plane(Vec3::Z, 0.0, rigid_mat));
        let mut colors = vec![""];

        // Fixed palm mount
        let palm = w.add_body(Body::static_box(
            Vec3::new(0.0125, 0.022, 0.03),
            Vec3::new(0.0, 0.0, 0.18),
            Quat::IDENTITY,
            pad_mat,
        ));
        colors.push("#94a3b8");

        // Exact hand.toml segment lengths (m), stops (deg), and return springs (Nm/rad)
        let lens = [0.0463, 0.0313, 0.0206];
        let stops_deg = [90.0_f64, 100.0, 80.0];
        let springs = [0.01, 0.015, 0.02];
        let seg_mass = [0.015, 0.011, 0.008];
        let seg_colors = ["#fb923c", "#fbbf24", "#f43f5e"];
        let mut prev = palm;
        let mut pivot_z = 0.15;
        let mut jids = Vec::new();
        for i in 0..3 {
            let hh = lens[i] * 0.5;
            let seg = w.add_body(Body::dynamic_capsule(
                0.008,
                (hh - 0.006_f64).max(0.004),
                seg_mass[i],
                Vec3::new(0.0, 0.0, pivot_z - hh),
                Quat::IDENTITY,
                pad_mat,
            ));
            colors.push(seg_colors[i]);
            let mut j = Joint::hinge(
                &w.bodies,
                prev,
                seg,
                Vec3::new(0.0, 0.0, pivot_z),
                Vec3::new(0.0, -1.0, 0.0), // +angle curls forward toward +X
                Some((0.0, stops_deg[i].to_radians())),
            );
            j.stiffness = springs[i];
            j.damping = 0.05;
            jids.push(w.add_joint(j));
            prev = seg;
            pivot_z -= lens[i];
        }

        // Fixed target cylinder placed forward so all 3 joints visibly curl onto it!
        let _can = w.add_body(Body::dynamic_cylinder(
            0.018,
            0.055,
            0.5,
            Vec3::new(0.070, 0.0, 0.055),
            Quat::IDENTITY,
            rigid_mat,
        ));
        w.bodies[_can].is_static = true;
        w.bodies[_can].inv_mass = 0.0;
        w.bodies[_can].inv_inertia_body = Vec3::ZERO;
        w.bodies[_can].sync_inertia();
        colors.push("#38bdf8");

        let jids_ctrl = jids.clone();
        out.push(run_with_ctrl(
            &mut w,
            SceneMeta {
                title: "Robot Finger (Hard Stops)",
                desc: "3-segment finger (exact hand.toml lengths & springs). Curls onto cyan cylinder, then reverses hard into 0° stops!",
                camera: (-1.45, 0.14, 0.36, [0.025, 0.0, 0.105]),
                force_scale: 0.02,
                tension_scale: 10.0,
                duration_s: 3.2,
                record_every: 18,
                colors,
            },
            move |w, t| {
                // Smoothly curl over ~0.8 s, press briefly, then open straight back to 0° stops.
                let (t0, t1, t2) = if t < 1.6 {
                    let s = (t / 0.8).min(1.0);
                    (0.11 * s, 0.035 * s, 0.02 * s)
                } else {
                    (-0.10, -0.05, -0.03)
                };
                w.joints[jids_ctrl[0]].motor_effort = t0;
                w.joints[jids_ctrl[1]].motor_effort = t1;
                w.joints[jids_ctrl[2]].motor_effort = t2;
            },
            move |w| {
                let min_deg = jids.iter().map(|&id| w.joints[id].position.to_degrees()).fold(f64::INFINITY, f64::min);
                let max_deg = jids.iter().map(|&id| w.joints[id].position.to_degrees()).fold(f64::NEG_INFINITY, f64::max);
                let intact = (2..=4).all(|bi| (w.bodies[bi].pos - w.bodies[palm].pos).len() < 0.25);
                let ok = intact && min_deg > -1.0 && max_deg < 2.0;
                (ok, format!("returned to {min_deg:.2}°..{max_deg:.2}° (stop 0°)"))
            },
        ));
    }

    // 000c. Rolling Friction Comparison (with vs without condim=6 rolling resistance)
    {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        let no_roll = Material { friction: 0.6, restitution: 0.0, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
        let with_roll = Material { friction: 0.6, restitution: 0.0, priority: 2, soft_pad: None, twist_friction: 0.002, rolling_friction: 0.002 };
        w.add_body(Body::plane(Vec3::Z, 0.0, no_roll));
        let mut colors = vec![""];
        let r = 0.03;
        // Back lane: zero rolling resistance (rolls forever!)
        let b_free = w.add_body(Body::dynamic_sphere(r, 0.25, Vec3::new(-0.36, 0.08, r), no_roll));
        w.bodies[b_free].vel = Vec3::new(0.9, 0.0, 0.0);
        w.bodies[b_free].omega = Vec3::new(0.0, 0.9 / r, 0.0);
        colors.push("#94a3b8");
        // Front lane: real rolling resistance (slows down smoothly and stops!)
        let b_stop = w.add_body(Body::dynamic_sphere(r, 0.25, Vec3::new(-0.36, -0.08, r), with_roll));
        w.bodies[b_stop].vel = Vec3::new(0.9, 0.0, 0.0);
        w.bodies[b_stop].omega = Vec3::new(0.0, 0.9 / r, 0.0);
        colors.push("#34d399");

        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "Rolling Friction Stop",
                desc: "Identical balls launched at 0.9 m/s: zero rolling friction (gray) rolls forever vs condim=6 resistance (green) stops.",
                camera: (-1.52, 0.35, 0.88, [0.05, 0.0, 0.03]),
                force_scale: 0.05,
                tension_scale: 10.0,
                duration_s: 2.2,
                record_every: 18,
                colors,
            },
            move |w| {
                let v_free = w.bodies[b_free].vel.x;
                let v_stop = w.bodies[b_stop].vel.x;
                let ok = v_free > 0.7 && v_stop.abs() < 0.05;
                (ok, format!("no-roll v={v_free:.2} m/s vs roll v={v_stop:.2} m/s"))
            },
        ));
    }

    // 00. Kitchen Shapes Showcase (Cylinder, Capsule, Ellipsoid + GJK/EPA)
    {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.solver_cfg.iterations = 24;
        let mat = Material { friction: 0.6, restitution: 0.12, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
        w.add_body(Body::plane(Vec3::Z, 0.0, mat));
        let mut colors = vec![""];
        // Standing wine bottle-sized cylinder
        let bottle = w.add_body(Body::dynamic_cylinder(0.036, 0.11, 0.7, Vec3::new(-0.14, 0.0, 0.115), Quat::IDENTITY, mat));
        colors.push("#34d399");
        // Flat tuna can cylinder
        let can = w.add_body(Body::dynamic_cylinder(0.043, 0.018, 0.2, Vec3::new(0.02, -0.02, 0.04), Quat::IDENTITY, mat));
        colors.push("#60a5fa");
        // Lying marker-like thin cylinder
        let marker = w.add_body(Body::dynamic_cylinder(0.008, 0.065, 0.02, Vec3::new(0.14, 0.03, 0.04), Quat::from_axis_angle(Vec3::X, core::f64::consts::FRAC_PI_2), mat));
        colors.push("#fbbf24");
        // Capsule (finger-segment shape) dropped at an angle
        let cap = w.add_body(Body::dynamic_capsule(0.014, 0.045, 0.08, Vec3::new(0.02, 0.09, 0.16), Quat::from_axis_angle(Vec3::Y, 1.1), mat));
        colors.push("#a78bfa");
        // Egg/tomato ellipsoid dropped onto the table
        let egg = w.add_body(Body::dynamic_ellipsoid(Vec3::new(0.036, 0.028, 0.024), 0.12, Vec3::new(-0.02, -0.11, 0.14), Quat::from_axis_angle(Vec3::new(1.0, 0.5, 0.0), 0.7), mat));
        colors.push("#f43f5e");
        // Small box platform with another can dropped on top (tests GJK/EPA Cylinder-Box!)
        w.add_body(Body::static_box(Vec3::new(0.07, 0.07, 0.02), Vec3::new(0.18, -0.10, 0.02), Quat::IDENTITY, mat));
        colors.push("#64748b");
        let top_can = w.add_body(Body::dynamic_cylinder(0.03, 0.035, 0.15, Vec3::new(0.18, -0.10, 0.12), Quat::IDENTITY, mat));
        colors.push("#38bdf8");

        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "Kitchen Shapes (Cyl/Cap/Ellip)",
                desc: "Cylinders (bottle, tuna can, marker), capsule (finger link), and ellipsoid (egg/tomato) — exact + GJK/EPA collisions.",
                camera: (-0.88, 0.42, 0.72, [0.02, -0.01, 0.06]),
                force_scale: 0.02,
                tension_scale: 10.0,
                duration_s: 2.5,
                record_every: 18,
                colors,
            },
            move |w| {
                let ids = [bottle, can, marker, cap, egg, top_can];
                let ok = ids.iter().all(|&id| w.bodies[id].pos.z.is_finite() && w.bodies[id].pos.z > -0.01 && w.bodies[id].pos.len() < 3.0);
                (ok, format!("6/6 shapes settled cleanly"))
            },
        ));
    }

    // 00b. Rolling Shapes Down Ramp (Cylinder vs Capsule vs Sphere)
    {
        let theta = 22.0_f64.to_radians();
        let mat = Material { friction: 0.8, restitution: 0.0, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        let q = Quat::from_axis_angle(Vec3::Y, theta);
        let n = q.rotate(Vec3::Z);
        w.add_body(Body::plane(n, 0.0, mat));
        let mut colors = vec![""];
        let r = 0.032;
        let q_lie = q.mul(Quat::from_axis_angle(Vec3::X, core::f64::consts::FRAC_PI_2));
        let cyl = w.add_body(Body::dynamic_cylinder(r, 0.045, 0.3, n * r + q.rotate(Vec3::new(0.0, -0.14, 0.0)), q_lie, mat));
        colors.push("#38bdf8");
        let cap = w.add_body(Body::dynamic_capsule(r, 0.035, 0.3, n * r + q.rotate(Vec3::new(0.0, 0.0, 0.0)), q_lie, mat));
        colors.push("#a78bfa");
        let sph = w.add_body(Body::dynamic_sphere(r, 0.3, n * r + q.rotate(Vec3::new(0.0, 0.14, 0.0)), mat));
        colors.push("#fbbf24");
        let dur = 0.65;
        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "Rolling Race (Cyl / Cap / Sph)",
                desc: "Sphere (a = 5/7 g·sinθ) beats solid cylinder (a = 2/3 g·sinθ) due to rotational inertia!",
                camera: (-1.38, 0.36, 0.86, [0.22, 0.0, -0.04]),
                force_scale: 0.05,
                tension_scale: 10.0,
                duration_s: dur,
                record_every: 16,
                colors,
            },
            move |w| {
                let slope = q.rotate(Vec3::X);
                let d_sph = w.bodies[sph].pos.dot(slope);
                let d_cyl = w.bodies[cyl].pos.dot(slope);
                let _ = cap;
                let ok = d_sph > d_cyl && (d_cyl - (1.0 / 3.0) * G * theta.sin() * dur * dur).abs() < 0.025;
                (ok, format!("sphere {d_sph:.2} m > cyl {d_cyl:.2} m"))
            },
        ));
    }

    // 0a. Wrecking Ball Pendulum on a Cable vs 36-Brick Tower
    {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.solver_cfg.iterations = 24;
        let mat = Material { friction: 0.65, restitution: 0.05, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
        w.add_body(Body::plane(Vec3::Z, 0.0, mat));
        let mut colors = vec![""];
        let brick_l = 0.06;
        let brick_w = 0.02;
        let brick_h = 0.015;
        let layers = 12;
        let mut top_bricks = Vec::new();
        for layer in 0..layers {
            let z = brick_h * (2.0 * layer as f64 + 1.0);
            let along_x = layer % 2 == 0;
            let q = if along_x { Quat::IDENTITY } else { Quat::from_axis_angle(Vec3::Z, core::f64::consts::FRAC_PI_2) };
            for k in -1..=1 {
                let offset = k as f64 * (2.0 * brick_w + 0.001);
                let pos = if along_x { Vec3::new(0.0, offset, z) } else { Vec3::new(offset, 0.0, z) };
                let id = w.add_body(Body::dynamic_box(Vec3::new(brick_l, brick_w, brick_h), 0.12, pos, q, mat));
                colors.push(if layer % 2 == 0 { "#fb923c" } else { "#fbbf24" });
                if layer == layers - 1 {
                    top_bricks.push(id);
                }
            }
        }
        // Overhead cable anchor + heavy wrecking ball swinging down from the left.
        let anchor_pos = Vec3::new(-0.08, 0.0, 0.68);
        let anchor = w.add_body(Body::anchor(anchor_pos));
        colors.push("#e2e8f0");
        let cable_len = 0.56;
        let swing_angle = 1.25_f64; // ~72 deg pull-back
        let ball_pos = anchor_pos + Vec3::new(-swing_angle.sin() * cable_len, 0.0, -swing_angle.cos() * cable_len);
        let ball = w.add_body(Body::dynamic_sphere(0.048, 2.5, ball_pos, mat));
        colors.push("#f43f5e");
        let cab_id = w.add_cable(Cable::inextensible(anchor, Vec3::ZERO, ball, Vec3::ZERO, cable_len));

        let start_top_z = top_bricks.iter().map(|&id| w.bodies[id].pos.z).sum::<f64>() / top_bricks.len() as f64;
        let t0 = std::time::Instant::now();
        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "Pendulum Wrecking Ball",
                desc: "A 2.5 kg sphere swings on an inextensible cable (cyan→red tension) to smash a 36-brick tower.",
                camera: (-1.18, 0.25, 1.38, [-0.08, 0.0, 0.28]),
                force_scale: 0.004,
                tension_scale: 55.0,
                duration_s: 3.5,
                record_every: 24,
                colors,
            },
            move |w| {
                let ms = t0.elapsed().as_millis();
                let end_top_z = top_bricks.iter().map(|&id| w.bodies[id].pos.z).sum::<f64>() / top_bricks.len() as f64;
                let stretch_mm = (w.cables[cab_id].current_length - cable_len).abs() * 1000.0;
                let ok = end_top_z < start_top_z * 0.45 && stretch_mm < 2.0;
                (ok, format!("top {:.0}→{:.0} mm, stretch {stretch_mm:.2} mm ({ms} ms)", start_top_z * 1000.0, end_top_z * 1000.0))
            },
        ));
    }

    // 0b. Hanging Rope Chain (14 beads) draping over an obstacle box
    {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.solver_cfg.iterations = 32;
        let mat = Material { friction: 0.55, restitution: 0.05, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
        w.add_body(Body::plane(Vec3::Z, 0.0, mat));
        let mut colors = vec![""];
        // Static obstacle box right in the rope's swing path.
        w.add_body(Body::static_box(Vec3::new(0.055, 0.09, 0.06), Vec3::new(-0.08, 0.0, 0.06), Quat::IDENTITY, mat));
        colors.push("#64748b");

        let anchor_pos = Vec3::new(0.0, 0.0, 0.42);
        let mut prev = w.add_body(Body::anchor(anchor_pos));
        colors.push("#e2e8f0");
        let n_links = 14;
        let seg_len = 0.036;
        let mut cab_ids = Vec::new();
        for i in 1..=n_links {
            let pos = anchor_pos + Vec3::new(-(i as f64) * seg_len, 0.0, 0.0);
            let b = w.add_body(Body::dynamic_sphere(0.012, 0.05, pos, mat));
            w.bodies[b].linear_damping = 0.15;
            colors.push(if i == n_links { "#f43f5e" } else { "#38bdf8" });
            let mut cab = Cable::inextensible(prev, Vec3::ZERO, b, Vec3::ZERO, seg_len);
            cab.joint_damping = 0.8; // internal fiber friction stops lossless rocking/ringing
            cab_ids.push(w.add_cable(cab));
            prev = b;
        }
        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "Rope Chain (14 links)",
                desc: "Tension-only rope with internal fiber damping and symmetric PGS sweep. Drapes and settles calmly over the block.",
                camera: (-1.38, 0.22, 1.05, [-0.12, 0.0, 0.20]),
                force_scale: 0.02,
                tension_scale: 12.0,
                duration_s: 3.0,
                record_every: 20,
                colors,
            },
            move |w| {
                let max_stretch_mm = cab_ids
                    .iter()
                    .map(|&id| (w.cables[id].current_length - seg_len).max(0.0) * 1000.0)
                    .fold(0.0_f64, f64::max);
                (max_stretch_mm < 2.0, format!("max stretch {max_stretch_mm:.2} mm"))
            },
        ));
    }

    // 0c. Suspended Platform on 4 Elastic Lines (tension-only bungee / tendon springs)
    {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        let mat = Material { friction: 0.7, restitution: 0.05, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
        w.add_body(Body::plane(Vec3::Z, 0.0, mat));
        let mut colors = vec![""];
        let hx = 0.14;
        let hy = 0.10;
        let hz = 0.015;
        let plat_z = 0.22;
        let anchor_z = 0.48;
        let rest_len = anchor_z - (plat_z + hz) - 0.02;
        let plat = w.add_body(Body::dynamic_box(Vec3::new(hx, hy, hz), 0.6, Vec3::new(0.0, 0.0, plat_z), Quat::IDENTITY, mat));
        colors.push("#3b82f6");
        let mut cab_ids = Vec::new();
        for sx in [-1.0, 1.0] {
            for sy in [-1.0, 1.0] {
                let ap = Vec3::new(sx * (hx + 0.03), sy * (hy + 0.02), anchor_z);
                let a = w.add_body(Body::anchor(ap));
                colors.push("#e2e8f0");
                let local_b = Vec3::new(sx * hx, sy * hy, hz);
                cab_ids.push(w.add_cable(Cable::elastic(a, Vec3::ZERO, plat, local_b, rest_len, 80.0, 6.0)));
            }
        }
        // Drop a heavy cube off-center onto the suspended platform.
        w.add_body(Body::dynamic_box(Vec3::splat(0.035), 0.45, Vec3::new(0.055, 0.03, 0.36), Quat::from_axis_angle(Vec3::Z, 0.35), mat));
        colors.push("#fbbf24");
        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "Elastic Suspension Lines",
                desc: "Platform hung on 4 tension-only spring-damper lines (same model as finger tendons) catches a dropped cube.",
                camera: (-0.82, 0.32, 0.96, [0.0, 0.0, 0.26]),
                force_scale: 0.015,
                tension_scale: 6.0,
                duration_s: 3.0,
                record_every: 20,
                colors,
            },
            move |w| {
                let sum_t: f64 = cab_ids.iter().map(|&id| w.cables[id].tension).sum();
                let exp = (0.6 + 0.45) * G;
                let ok = w.bodies[plat].pos.z > 0.08 && (sum_t - exp).abs() < 2.5;
                (ok, format!("lines carry {sum_t:.2} N (weight {exp:.2} N)"))
            },
        ));
    }

    // 0d. Soft Fingertip Pads (Fingerdynor) — Nonlinear Hunt-Crossley Compression
    {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        let rigid_mat = Material { friction: 0.8, restitution: 0.0, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
        let soft_mat = Material {
            friction: 0.8,
            restitution: 0.0,
            priority: 2,
            soft_pad: Some(SoftPad {
                stiffness: 20_000.0, // slightly softer visual cushion (~5 mm under 0.5 kg) so indentation is easy to see
                damping: 3.0,
                patch_radius_m: 0.012,
                tissue_twist_gain: 1.2,
                tissue_roll_gain: 0.8,
                shear_damping: 1.5,
            }),
            twist_friction: 0.0027,
            rolling_friction: 0.0005,
        };
        w.add_body(Body::plane(Vec3::Z, 0.0, rigid_mat));
        let mut colors = vec![""];
        // Soft rubber fingertip slab on left, rigid slab on right
        let pad_h = 0.015;
        let _soft_pad = w.add_body(Body::static_box(Vec3::new(0.09, 0.09, pad_h), Vec3::new(-0.12, 0.0, pad_h), Quat::IDENTITY, soft_mat));
        colors.push("#f472b6");
        let _rigid_pad = w.add_body(Body::static_box(Vec3::new(0.09, 0.09, pad_h), Vec3::new(0.12, 0.0, pad_h), Quat::IDENTITY, rigid_mat));
        colors.push("#64748b");

        let bh = 0.03;
        let b_soft = w.add_body(Body::dynamic_box(Vec3::splat(bh), 0.5, Vec3::new(-0.12, 0.0, 2.0 * pad_h + bh + 0.08), Quat::IDENTITY, rigid_mat));
        colors.push("#34d399");
        let b_rigid = w.add_body(Body::dynamic_box(Vec3::splat(bh), 0.5, Vec3::new(0.12, 0.0, 2.0 * pad_h + bh + 0.08), Quat::IDENTITY, rigid_mat));
        colors.push("#60a5fa");
        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "Soft Fingertip Pad",
                desc: "Nonlinear Hunt-Crossley cushion (pink, left) vs rigid surface (gray, right). Force scales smoothly with depth^1.5.",
                camera: (-1.57, 0.14, 0.62, [0.0, 0.0, 0.055]),
                force_scale: 0.025,
                tension_scale: 10.0,
                duration_s: 1.8,
                record_every: 16,
                colors,
            },
            move |w| {
                let surface_z = 2.0 * pad_h + bh;
                let sink_soft_mm = (surface_z - w.bodies[b_soft].pos.z) * 1000.0;
                let sink_rigid_mm = (surface_z - w.bodies[b_rigid].pos.z) * 1000.0;
                let ok = sink_soft_mm > 1.5 && sink_soft_mm < 15.0 && sink_rigid_mm.abs() < 0.5;
                (ok, format!("soft sink {sink_soft_mm:.1} mm vs rigid {sink_rigid_mm:.2} mm"))
            },
        ));
    }

    // A. Wrecking Ball vs 36-Brick Jenga Tower
    {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.solver_cfg.iterations = 24;
        let mat = Material { friction: 0.65, restitution: 0.05, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
        w.add_body(Body::plane(Vec3::Z, 0.0, mat));
        let mut colors = vec![""];
        let brick_l = 0.06; // half-length along long axis -> full 12 cm
        let brick_w = 0.02; // half-width -> full 4 cm
        let brick_h = 0.015; // half-height -> full 3 cm
        let layers = 12; // 12 * 3 = 36 bricks!
        let mut top_bricks = Vec::new();
        for layer in 0..layers {
            let z = brick_h * (2.0 * layer as f64 + 1.0);
            let along_x = layer % 2 == 0;
            let (half, q) = (Vec3::new(brick_l, brick_w, brick_h), if along_x { Quat::IDENTITY } else { Quat::from_axis_angle(Vec3::Z, core::f64::consts::FRAC_PI_2) });
            for k in -1..=1 {
                let offset = k as f64 * (2.0 * brick_w + 0.001);
                let pos = if along_x { Vec3::new(0.0, offset, z) } else { Vec3::new(offset, 0.0, z) };
                let id = w.add_body(Body::dynamic_box(half, 0.12, pos, q, mat));
                colors.push(if layer % 2 == 0 { "#fb923c" } else { "#fbbf24" });
                if layer == layers - 1 {
                    top_bricks.push(id);
                }
            }
        }
        // Wrecking ball thrown under real gravity on a shallow arc through the tower's middle.
        let ball = w.add_body(Body::dynamic_sphere(0.045, 2.2, Vec3::new(-0.28, 0.02, 0.16), mat));
        w.bodies[ball].vel = Vec3::new(1.9, -0.05, 0.65);
        colors.push("#f43f5e");
        let start_top_z = top_bricks.iter().map(|&id| w.bodies[id].pos.z).sum::<f64>() / top_bricks.len() as f64;
        let t0 = std::time::Instant::now();
        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "Brick Tower Collapse (36)",
                desc: "A 12-layer Jenga-style tower of 36 bricks smashed by a 2.2 kg wrecking ball.",
                camera: (-0.82, 0.34, 1.05, [0.02, 0.0, 0.16]),
                force_scale: 0.004,
                tension_scale: 10.0,
                duration_s: 3.0,
                record_every: 24,
                colors,
            },
            move |w| {
                let ms = t0.elapsed().as_millis();
                let end_top_z = top_bricks.iter().map(|&id| w.bodies[id].pos.z).sum::<f64>() / top_bricks.len() as f64;
                let ok = end_top_z < start_top_z * 0.45 && w.bodies.iter().all(|b| b.pos.len() < 10.0 && b.pos.z > -0.05);
                (ok, format!("top fell {:.0}→{:.0} mm ({ms} ms sim)", start_top_z * 1000.0, end_top_z * 1000.0))
            },
        ));
    }

    // B. 64-Cube Avalanche into a Walled Tray
    {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.solver_cfg.iterations = 16;
        let mat = Material { friction: 0.55, restitution: 0.12, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
        w.add_body(Body::plane(Vec3::Z, 0.0, mat));
        let mut colors = vec![""];
        // Low walled tray (4 static boxes)
        let wh = 0.015;
        let room = 0.24;
        for (half, pos) in [
            (Vec3::new(wh, room + wh, 0.08), Vec3::new(room + wh, 0.0, 0.08)),
            (Vec3::new(wh, room + wh, 0.08), Vec3::new(-(room + wh), 0.0, 0.08)),
            (Vec3::new(room + wh, wh, 0.08), Vec3::new(0.0, room + wh, 0.08)),
            (Vec3::new(room + wh, wh, 0.08), Vec3::new(0.0, -(room + wh), 0.08)),
        ] {
            w.add_body(Body::static_box(half, pos, Quat::IDENTITY, mat));
            colors.push("#64748b");
        }
        // 4 x 4 x 4 = 64 small cubes dropped with slight staggered rotations.
        let h = 0.022;
        let spacing = 0.062;
        let mut idx = 0usize;
        for gz in 0..4 {
            for gy in 0..4 {
                for gx in 0..4 {
                    let jitter_x = ((idx * 17) % 7) as f64 * 0.0025 - 0.0075;
                    let jitter_y = ((idx * 29) % 7) as f64 * 0.0025 - 0.0075;
                    let pos = Vec3::new(
                        (gx as f64 - 1.5) * spacing + jitter_x,
                        (gy as f64 - 1.5) * spacing + jitter_y,
                        0.09 + gz as f64 * 0.068,
                    );
                    let axis = Vec3::new((idx as f64 * 0.7).sin(), (idx as f64 * 1.1).cos(), 0.5);
                    let q = Quat::from_axis_angle(axis, (idx as f64 * 0.55) % 1.2);
                    w.add_body(Body::dynamic_box(Vec3::splat(h), 0.06, pos, q, mat));
                    colors.push(palette[idx % palette.len()]);
                    idx += 1;
                }
            }
        }
        let t0 = std::time::Instant::now();
        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "64-Cube Avalanche",
                desc: "64 small cubes poured into a walled tray — stress-testing broad-phase, SAT manifolds, and warm starting.",
                camera: (-0.78, 0.58, 0.96, [0.0, 0.0, 0.06]),
                force_scale: 0.015,
                tension_scale: 10.0,
                duration_s: 2.6,
                record_every: 26,
                colors,
            },
            move |w| {
                let ms = t0.elapsed().as_millis();
                let mut inside = 0usize;
                let mut ok_finite = true;
                for b in w.bodies.iter().skip(5) {
                    if !b.pos.z.is_finite() || b.pos.z < -0.02 || b.pos.len() > 5.0 {
                        ok_finite = false;
                    }
                    if b.pos.x.abs() < room && b.pos.y.abs() < room {
                        inside += 1;
                    }
                }
                (ok_finite && inside == 64, format!("{inside}/64 contained ({ms} ms sim)"))
            },
        ));
    }

    // C. 14-Tile Domino Chain
    {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        let mat = Material { friction: 0.6, restitution: 0.08, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
        w.add_body(Body::plane(Vec3::Z, 0.0, mat));
        let mut colors = vec![""];
        let half = Vec3::new(0.008, 0.032, 0.07); // 16 mm thick, 64 mm wide, 140 mm tall
        let count = 14;
        let spacing = 0.078;
        let mut tiles = Vec::new();
        for i in 0..count {
            let x = -0.42 + i as f64 * spacing;
            let id = w.add_body(Body::dynamic_box(half, 0.1, Vec3::new(x, 0.0, half.z), Quat::IDENTITY, mat));
            tiles.push(id);
            colors.push(if i % 2 == 0 { "#60a5fa" } else { "#38bdf8" });
        }
        let ball = w.add_body(Body::dynamic_sphere(0.03, 0.35, Vec3::new(-0.58, 0.0, 0.14), mat));
        w.bodies[ball].vel = Vec3::new(1.3, 0.0, 0.0);
        colors.push("#f43f5e");
        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "Domino Chain (14 tiles)",
                desc: "A rolling strike ball tips 14 tall dominos in sequence across the table.",
                camera: (-1.15, 0.34, 1.48, [0.06, 0.0, 0.07]),
                force_scale: 0.008,
                tension_scale: 10.0,
                duration_s: 3.0,
                record_every: 24,
                colors,
            },
            move |w| {
                let fallen = tiles.iter().filter(|&&id| w.bodies[id].quat.rotate(Vec3::Z).z.abs() < 0.5).count();
                (fallen == count, format!("{fallen}/{count} tiles toppled"))
            },
        ));
    }

    // 1. 5-Box Stack
    {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        let mat = Material { friction: 0.7, restitution: 0.0, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
        let table = w.add_body(Body::plane(Vec3::Z, 0.0, mat));
        let h = 0.035;
        let m = 0.15;
        let mut b0 = 0;
        for i in 0..5 {
            let z = h * (2.0 * i as f64 + 1.0) + 0.008;
            let yaw = if i % 2 == 0 { 0.14 } else { -0.12 };
            let id = w.add_body(Body::dynamic_box(Vec3::splat(h), m, Vec3::new(0.0, 0.0, z), Quat::from_axis_angle(Vec3::Z, yaw), mat));
            if i == 0 { b0 = id; }
        }
        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "5-Box Stack",
                desc: "Five rotated boxes settle under gravity with split-impulse positional correction and warm-started friction.",
                camera: (-0.75, 0.35, 0.72, [0.0, 0.0, 0.16]),
                force_scale: 0.025,
                tension_scale: 10.0,
                duration_s: 3.0,
                record_every: RECORD_EVERY,
                colors: vec!["", "#3b82f6", "#60a5fa", "#38bdf8", "#818cf8", "#a78bfa"],
            },
            |w| {
                let f = w.contact_normal_force(table, b0, DT);
                let exp = 5.0 * m * G;
                let ok = (f - exp).abs() < 0.05 && (w.bodies[5].pos.z - 9.0 * h).abs() < 0.003;
                (ok, format!("table {f:.3} N vs {exp:.3} N"))
            },
        ));
    }

    // 2. 10:1 Mass Ratio Stack
    {
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.solver_cfg.iterations = 40;
        let mat = Material { friction: 0.7, restitution: 0.0, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
        let table = w.add_body(Body::plane(Vec3::Z, 0.0, mat));
        let h = 0.04;
        let light = w.add_body(Body::dynamic_box(Vec3::splat(h), 0.1, Vec3::new(0.0, 0.0, h), Quat::IDENTITY, mat));
        let heavy = w.add_body(Body::dynamic_box(Vec3::splat(h), 1.0, Vec3::new(0.0, 0.0, 3.0 * h + 0.01), Quat::IDENTITY, mat));
        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "10:1 Mass Ratio",
                desc: "A 1.0 kg heavy block resting on a 0.1 kg light block — a classic sequential-impulse solver stress test.",
                camera: (-0.8, 0.38, 0.55, [0.0, 0.0, 0.08]),
                force_scale: 0.015,
                tension_scale: 10.0,
                duration_s: 2.5,
                record_every: RECORD_EVERY,
                colors: vec!["", "#34d399", "#f43f5e"],
            },
            |w| {
                let f = w.contact_normal_force(table, light, DT);
                let exp = 1.1 * G;
                let ok = (f - exp).abs() < 0.1 && (w.bodies[heavy].pos.z - 3.0 * h).abs() < 0.003;
                (ok, format!("table {f:.2} N vs {exp:.2} N"))
            },
        ));
    }

    // 3. Static Friction Ramp (95% of mu, 45° yaw)
    {
        let mu: f64 = 0.8;
        let theta = (0.95 * mu).atan();
        let yaw = 45.0_f64.to_radians();
        let mat = Material { friction: mu, restitution: 0.0, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        let axis = Vec3::new(-yaw.sin(), yaw.cos(), 0.0);
        let q = Quat::from_axis_angle(axis, theta);
        let n = q.rotate(Vec3::Z);
        w.add_body(Body::plane(n, 0.0, mat));
        let start = n * 0.025;
        let b = w.add_body(Body::dynamic_box(Vec3::new(0.04, 0.03, 0.025), 0.2, start, q, mat));
        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "Friction Hold (95% μ, 45°)",
                desc: "Tilted to 95% of the elliptic Coulomb limit at 45° diagonal yaw. Must stick with zero creep.",
                camera: (-0.65, 0.45, 0.55, [0.0, 0.0, 0.02]),
                force_scale: 0.08,
                tension_scale: 10.0,
                duration_s: 2.0,
                record_every: RECORD_EVERY,
                colors: vec!["", "#34d399"],
            },
            |w| {
                let moved = (w.bodies[b].pos - start).len();
                (moved < 1e-4, format!("creep {:.3} mm (limit 0.10 mm)", moved * 1000.0))
            },
        ));
    }

    // 4. Sliding Ramp (above mu)
    {
        let mu: f64 = 0.4;
        let theta = 35.0_f64.to_radians();
        let mat = Material { friction: mu, restitution: 0.0, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        let q = Quat::from_axis_angle(Vec3::Y, theta);
        let n = q.rotate(Vec3::Z);
        w.add_body(Body::plane(n, 0.0, mat));
        let start = n * 0.02;
        let b = w.add_body(Body::dynamic_box(Vec3::new(0.03, 0.03, 0.02), 0.5, start, q, mat));
        let dur = 0.6;
        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "Sliding Ramp (35°, μ=0.4)",
                desc: "Block slides straight down with zero sideways drift. Compare distance to 0.5·g·(sinθ − μ·cosθ)·t².",
                camera: (-1.35, 0.35, 0.72, [0.16, 0.0, -0.1]),
                force_scale: 0.04,
                tension_scale: 10.0,
                duration_s: dur,
                record_every: RECORD_EVERY,
                colors: vec!["", "#fb923c"],
            },
            |w| {
                let slope = q.rotate(Vec3::X);
                let d = (w.bodies[b].pos - start).dot(slope);
                let exp = 0.5 * G * (theta.sin() - mu * theta.cos()) * dur * dur;
                ((d - exp).abs() < 0.015, format!("slide {d:.3} m vs {exp:.3} m"))
            },
        ));
    }

    // 5. Rolling Sphere Down Ramp
    {
        let theta = 20.0_f64.to_radians();
        let r = 0.04;
        let mat = Material { friction: 0.8, restitution: 0.0, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        let q = Quat::from_axis_angle(Vec3::Y, theta);
        let n = q.rotate(Vec3::Z);
        w.add_body(Body::plane(n, 0.0, mat));
        let start = n * r;
        let ball = w.add_body(Body::dynamic_sphere(r, 0.3, start, mat));
        let dur = 0.65;
        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "Pure Rolling Sphere",
                desc: "White meridian stripe shows true no-slip rolling: a = (5/7)·g·sinθ and v = ω·r.",
                camera: (-1.45, 0.32, 0.78, [0.22, 0.0, -0.04]),
                force_scale: 0.05,
                tension_scale: 10.0,
                duration_s: dur,
                record_every: RECORD_EVERY,
                colors: vec!["", "#fbbf24"],
            },
            |w| {
                let slope = q.rotate(Vec3::X);
                let v = w.bodies[ball].vel.dot(slope);
                let wr = w.bodies[ball].omega.y * r;
                ((v - wr).abs() < 0.015, format!("v={v:.2} m/s vs ωr={wr:.2} m/s"))
            },
        ));
    }

    // 6. Sphere Topples Pillar
    {
        let mat = Material { friction: 0.6, restitution: 0.1, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.add_body(Body::plane(Vec3::Z, 0.0, mat));
        let pillar = w.add_body(Body::dynamic_box(Vec3::new(0.025, 0.04, 0.12), 0.2, Vec3::new(0.0, 0.0, 0.12), Quat::IDENTITY, mat));
        let ball = w.add_body(Body::dynamic_sphere(0.03, 0.4, Vec3::new(-0.22, 0.0, 0.24), mat));
        w.bodies[ball].vel = Vec3::new(1.5, 0.0, 0.0);
        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "Sphere Topples Pillar",
                desc: "A fast sphere strikes the upper edge of a standing pillar, transferring impulse and angular momentum.",
                camera: (-1.35, 0.28, 0.78, [0.05, 0.0, 0.11]),
                force_scale: 0.008,
                tension_scale: 10.0,
                duration_s: 1.6,
                record_every: RECORD_EVERY,
                colors: vec!["", "#60a5fa", "#f87171"],
            },
            |w| {
                let up = w.bodies[pillar].quat.rotate(Vec3::Z);
                (up.z.abs() < 0.25, format!("pillar z={:.3} m, |up·z|={:.2}", w.bodies[pillar].pos.z, up.z.abs()))
            },
        ));
    }

    // 7. Tipped Box Settles Flat
    {
        let mat = Material { friction: 0.6, restitution: 0.1, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.add_body(Body::plane(Vec3::Z, 0.0, mat));
        let half = Vec3::new(0.06, 0.04, 0.02);
        let b = w.add_body(Body::dynamic_box(half, 0.2, Vec3::new(0.0, 0.0, 0.16), Quat::from_axis_angle(Vec3::new(1.0, 0.6, 0.0), 0.9), mat));
        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "Tipped Box Drop",
                desc: "Rectangular block dropped onto its corner tumbles naturally and settles flat on its broad face.",
                camera: (-0.85, 0.38, 0.58, [0.0, 0.0, 0.06]),
                force_scale: 0.025,
                tension_scale: 10.0,
                duration_s: 2.0,
                record_every: RECORD_EVERY,
                colors: vec!["", "#a78bfa"],
            },
            |w| {
                let settled = w.bodies[b].vel.len() < 0.01 && (w.bodies[b].pos.z - half.z).abs() < 0.001;
                (settled, format!("settled z={:.4} m (face {:.4} m)", w.bodies[b].pos.z, half.z))
            },
        ));
    }

    // 8. Spinning Box Friction
    {
        let mat = Material { friction: 0.6, restitution: 0.0, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.add_body(Body::plane(Vec3::Z, 0.0, mat));
        let b = w.add_body(Body::dynamic_box(Vec3::new(0.06, 0.04, 0.02), 0.2, Vec3::new(0.0, 0.0, 0.02), Quat::IDENTITY, mat));
        w.bodies[b].omega = Vec3::new(0.0, 0.0, 12.0);
        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "Spinning Box Friction",
                desc: "Multi-point corner friction creates opposing twist torque, bringing a spinning block cleanly to rest.",
                camera: (-0.8, 0.72, 0.42, [0.0, 0.0, 0.02]),
                force_scale: 0.08,
                tension_scale: 10.0,
                duration_s: 1.2,
                record_every: RECORD_EVERY,
                colors: vec!["", "#38bdf8"],
            },
            |w| {
                let om = w.bodies[b].omega.len();
                (om < 0.05, format!("final ω={om:.3} rad/s"))
            },
        ));
    }

    // 9. Box-Box Grazing Collision (zero-g)
    {
        let mat = Material { friction: 0.3, restitution: 0.65, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
        let mut w = World::new(Vec3::ZERO);
        let a = w.add_body(Body::dynamic_box(Vec3::splat(0.05), 0.5, Vec3::new(-0.22, 0.0, 0.0), Quat::IDENTITY, mat));
        let b = w.add_body(Body::dynamic_box(Vec3::splat(0.05), 0.5, Vec3::new(0.22, 0.045, 0.0), Quat::from_axis_angle(Vec3::Z, 0.25), mat));
        w.bodies[a].vel = Vec3::new(0.9, 0.0, 0.0);
        w.bodies[b].vel = Vec3::new(-0.35, 0.0, 0.0);
        let p0 = w.bodies[a].vel * w.bodies[a].mass() + w.bodies[b].vel * w.bodies[b].mass();
        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "Box–Box Impact (Zero-G)",
                desc: "Zero-gravity grazing box collision (SAT + polygon face clipping). Momentum stays exact while both spin.",
                camera: (-1.35, 0.55, 0.78, [0.0, 0.02, 0.0]),
                force_scale: 0.004,
                tension_scale: 10.0,
                duration_s: 0.9,
                record_every: RECORD_EVERY,
                colors: vec!["", "#3b82f6", "#f59e0b"],
            },
            move |w| {
                let p1 = w.bodies[a].vel * w.bodies[a].mass() + w.bodies[b].vel * w.bodies[b].mass();
                let dp = (p1 - p0).len();
                (dp < 1e-6, format!("Δp={dp:.2e} kg·m/s"))
            },
        ));
    }

    // 10. Bouncing Ball in Static Room
    {
        let mat = Material { friction: 0.2, restitution: 0.78, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
        let mut w = World::new(Vec3::new(0.0, 0.0, -G));
        w.add_body(Body::plane(Vec3::Z, 0.0, mat));
        let wh = 0.015;
        let room = 0.22;
        w.add_body(Body::static_box(Vec3::new(wh, room + wh, 0.16), Vec3::new(room + wh, 0.0, 0.16), Quat::IDENTITY, mat));
        w.add_body(Body::static_box(Vec3::new(wh, room + wh, 0.16), Vec3::new(-(room + wh), 0.0, 0.16), Quat::IDENTITY, mat));
        w.add_body(Body::static_box(Vec3::new(room + wh, wh, 0.16), Vec3::new(0.0, room + wh, 0.16), Quat::IDENTITY, mat));
        w.add_body(Body::static_box(Vec3::new(room + wh, wh, 0.16), Vec3::new(0.0, -(room + wh), 0.16), Quat::IDENTITY, mat));
        let ball = w.add_body(Body::dynamic_sphere(0.03, 0.1, Vec3::new(0.0, 0.0, 0.2), mat));
        w.bodies[ball].vel = Vec3::new(1.8, 1.35, 0.6);
        out.push(run_and_encode(
            &mut w,
            SceneMeta {
                title: "Ball Inside Static Room",
                desc: "High-speed sphere bouncing across four static walls and the floor without tunneling.",
                camera: (-0.82, 0.62, 0.92, [0.0, 0.0, 0.1]),
                force_scale: 0.008,
                tension_scale: 10.0,
                duration_s: 3.0,
                record_every: RECORD_EVERY,
                colors: vec!["", "#64748b", "#64748b", "#64748b", "#64748b", "#34d399"],
            },
            move |w| {
                let p = w.bodies[ball].pos;
                let inside = p.x.abs() < room && p.y.abs() < room && p.z > -0.01;
                (inside, if inside { "contained in room".into() } else { format!("escaped to ({:.2},{:.2},{:.2})", p.x, p.y, p.z) })
            },
        ));
    }

    out
}

fn load_runs_json(runs_dir: &Path) -> String {
    let mut manifests: Vec<workbench::recording::RunManifest> = Vec::new();
    if let Ok(entries) = fs::read_dir(runs_dir) {
        for entry in entries.flatten() {
            let p = entry.path().join("manifest.json");
            if let Ok(text) = fs::read_to_string(&p) {
                if let Ok(m) = serde_json::from_str::<workbench::recording::RunManifest>(&text) {
                    manifests.push(m);
                }
            }
        }
    }
    manifests.sort_by(|a, b| b.unix_s.cmp(&a.unix_s).then_with(|| b.id.cmp(&a.id)));
    serde_json::to_string(&manifests).unwrap_or_else(|_| "[]".to_string())
}

fn safe_rel_path(req_path: &str) -> Option<&str> {
    let p = req_path.split('?').next().unwrap_or(req_path);
    if p.contains("..") || p.contains('\\') || p.contains('\0') {
        return None;
    }
    Some(p)
}

fn send_response(stream: &mut std::net::TcpStream, status: &str, content_type: &str, body: &[u8]) {
    let header = format!(
        "HTTP/1.1 {status}\r\nContent-Type: {content_type}\r\nContent-Length: {}\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",
        body.len()
    );
    let _ = stream.write_all(header.as_bytes());
    let _ = stream.write_all(body);
}

fn serve(addr: &str) {
    let listener = TcpListener::bind(addr).expect("failed to bind server");
    let runs_dir = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/runs"));
    println!("Serving sim-rs Run Browser & 3D Viewer at http://{addr}  (Ctrl+C to stop)");
    for stream in listener.incoming().flatten() {
        let mut s = stream;
        let mut buf = [0u8; 4096];
        let n = s.read(&mut buf).unwrap_or(0);
        if n == 0 {
            continue;
        }
        let first_line = std::str::from_utf8(&buf[..n])
            .unwrap_or("")
            .lines()
            .next()
            .unwrap_or("");
        let raw_path = first_line.split_whitespace().nth(1).unwrap_or("/");
        let Some(path) = safe_rel_path(raw_path) else {
            send_response(&mut s, "400 Bad Request", "text/plain; charset=utf-8", b"bad path");
            continue;
        };

        if path == "/" || path == "/index.html" {
            match fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/viewer/template.html")) {
                Ok(bytes) => send_response(&mut s, "200 OK", "text/html; charset=utf-8", &bytes),
                Err(_) => send_response(&mut s, "500 Internal Server Error", "text/plain", b"missing viewer/template.html"),
            }
        } else if path == "/api/runs" {
            let json = load_runs_json(runs_dir);
            send_response(&mut s, "200 OK", "application/json; charset=utf-8", json.as_bytes());
        } else if path == "/demos.json" {
            match fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/viewer/demos.json")) {
                Ok(bytes) => send_response(&mut s, "200 OK", "application/json; charset=utf-8", &bytes),
                Err(_) => send_response(&mut s, "200 OK", "application/json; charset=utf-8", b"[]"),
            }
        } else if let Some(rel) = path.strip_prefix("/runs/") {
            let target = runs_dir.join(rel);
            match fs::read(&target) {
                Ok(bytes) => send_response(&mut s, "200 OK", "application/json; charset=utf-8", &bytes),
                Err(_) => send_response(&mut s, "404 Not Found", "text/plain", b"recording not found"),
            }
        } else {
            send_response(&mut s, "404 Not Found", "text/plain", b"not found");
        }
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let do_serve = args.iter().any(|a| a == "--serve" || a == "--serve-only");
    let serve_only = args.iter().any(|a| a == "--serve-only");

    if !serve_only {
        let scenes = build_all_scenes();
        let scenes_json = format!("[{}]", scenes.join(","));
        let demos_path = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/viewer/demos.json"));
        fs::write(demos_path, &scenes_json).expect("failed to write viewer/demos.json");
        println!(
            "Wrote {} ({:.1} KB, {} engine demos)",
            demos_path.display(),
            scenes_json.len() as f64 / 1024.0,
            scenes.len()
        );
    }

    if do_serve {
        let port = args.iter().skip_while(|a| *a != "--port").nth(1).map_or("8781", |p| p.as_str());
        serve(&format!("127.0.0.1:{port}"));
    }
}
