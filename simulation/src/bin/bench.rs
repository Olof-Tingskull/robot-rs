//! Apples-to-apples stress benchmark vs MuJoCo 3.3.2 (single core, dt = 1 ms).

use std::time::Instant;

use sim_rs::{Body, Material, Quat, Vec3, World};

const DT: f64 = 0.001;
const G: f64 = 9.81;

fn run_stack() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    let mat = Material { friction: 0.6, restitution: 0.0, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
    let table = w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let b1 = w.add_body(Body::dynamic_box(Vec3::splat(0.04), 0.2, Vec3::new(0.0, 0.0, 0.04), Quat::IDENTITY, mat));
    let b2 = w.add_body(Body::dynamic_box(Vec3::splat(0.03), 0.1, Vec3::new(0.0, 0.0, 0.11), Quat::IDENTITY, mat));
    let steps = 100_000;
    let t0 = Instant::now();
    for _ in 0..steps {
        w.step(DT);
    }
    let ms = t0.elapsed().as_secs_f64() * 1000.0;
    let fn_n = w.contact_normal_force(table, b1, DT);
    let err_mm = (w.bodies[b2].pos.z - 0.11).abs() * 1000.0;
    println!("stack_2box   : {steps:6} steps | {ms:7.1} ms | {:8.0} steps/s | top_err={err_mm:.4} mm | Fn={fn_n:.4} N", steps as f64 / (ms / 1000.0));
}

fn run_tower() {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.solver_cfg.iterations = 24;
    let mat = Material { friction: 0.65, restitution: 0.05, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
    w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let (brick_l, brick_w, brick_h) = (0.06, 0.02, 0.015);
    let layers = 12;
    for layer in 0..layers {
        let z = brick_h * (2.0 * layer as f64 + 1.0);
        let along_x = layer % 2 == 0;
        let q = if along_x { Quat::IDENTITY } else { Quat::from_axis_angle(Vec3::Z, core::f64::consts::FRAC_PI_2) };
        for k in -1..=1 {
            let offset = k as f64 * (2.0 * brick_w + 0.001);
            let pos = if along_x { Vec3::new(0.0, offset, z) } else { Vec3::new(offset, 0.0, z) };
            w.add_body(Body::dynamic_box(Vec3::new(brick_l, brick_w, brick_h), 0.12, pos, q, mat));
        }
    }
    let ball = w.add_body(Body::dynamic_sphere(0.045, 2.2, Vec3::new(-0.28, 0.02, 0.16), mat));
    w.bodies[ball].vel = Vec3::new(1.9, -0.05, 0.65);
    let steps = 3_000;
    let t0 = Instant::now();
    for _ in 0..steps {
        w.step(DT);
    }
    let ms = t0.elapsed().as_secs_f64() * 1000.0;
    let max_pen = w.debug_contacts(DT).iter().map(|c| c.penetration).fold(0.0_f64, f64::max) * 1000.0;
    println!("tower_36brick: {steps:6} steps | {ms:7.1} ms | {:8.0} steps/s | max_pen={max_pen:.3} mm | ncon={}", steps as f64 / (ms / 1000.0), w.solver.constraints.len());
}

fn run_avalanche(name: &str, gx_n: usize, gy_n: usize, gz_n: usize, steps: usize) {
    let mut w = World::new(Vec3::new(0.0, 0.0, -G));
    w.solver_cfg.iterations = 16;
    let mat = Material { friction: 0.55, restitution: 0.12, priority: 1, soft_pad: None, twist_friction: 0.0, rolling_friction: 0.0 };
    w.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let wh = 0.015;
    let room = 0.24;
    for (half, pos) in [
        (Vec3::new(wh, room + wh, 0.12), Vec3::new(room + wh, 0.0, 0.12)),
        (Vec3::new(wh, room + wh, 0.12), Vec3::new(-(room + wh), 0.0, 0.12)),
        (Vec3::new(room + wh, wh, 0.12), Vec3::new(0.0, room + wh, 0.12)),
        (Vec3::new(room + wh, wh, 0.12), Vec3::new(0.0, -(room + wh), 0.12)),
    ] {
        w.add_body(Body::static_box(half, pos, Quat::IDENTITY, mat));
    }
    let h = 0.022;
    let spacing = 0.062;
    let mut idx = 0usize;
    for gz in 0..gz_n {
        for gy in 0..gy_n {
            for gx in 0..gx_n {
                let jitter_x = ((idx * 17) % 7) as f64 * 0.0025 - 0.0075;
                let jitter_y = ((idx * 29) % 7) as f64 * 0.0025 - 0.0075;
                let pos = Vec3::new(
                    (gx as f64 - (gx_n as f64 - 1.0) * 0.5) * spacing + jitter_x,
                    (gy as f64 - (gy_n as f64 - 1.0) * 0.5) * spacing + jitter_y,
                    0.09 + gz as f64 * 0.068,
                );
                let axis = Vec3::new((idx as f64 * 0.7).sin(), (idx as f64 * 1.1).cos(), 0.5);
                let q = Quat::from_axis_angle(axis, (idx as f64 * 0.55) % 1.2);
                w.add_body(Body::dynamic_box(Vec3::splat(h), 0.06, pos, q, mat));
                idx += 1;
            }
        }
    }
    let t0 = Instant::now();
    for _ in 0..steps {
        w.step(DT);
    }
    let ms = t0.elapsed().as_secs_f64() * 1000.0;
    let max_pen = w.debug_contacts(DT).iter().map(|c| c.penetration).fold(0.0_f64, f64::max) * 1000.0;
    println!("{name:13}: {steps:6} steps | {ms:7.1} ms | {:8.0} steps/s | max_pen={max_pen:.3} mm | ncon={}", steps as f64 / (ms / 1000.0), w.solver.constraints.len());
}

fn main() {
    println!("=== sim-rs (release, single-core, f64, dt=1ms) ===");
    run_stack();
    run_tower();
    run_avalanche("cubes_64", 4, 4, 4, 2_600);
    run_avalanche("cubes_128", 4, 4, 8, 2_000);
}
