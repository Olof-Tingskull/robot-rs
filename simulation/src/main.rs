//! Quick physical sanity run and throughput benchmark for Step 1 of `sim-rs`.

use std::time::Instant;

use sim_rs::{Body, Material, Quat, Vec3, World};

fn main() {
    let dt = 0.001; // 1 ms step (matches MuJoCo setup in robot)

    // 1. Box resting on table + second box stacked on top
    let mut world = World::new(Vec3::new(0.0, 0.0, -9.81));
    let mat = Material {
        friction: 0.6,
        restitution: 0.0,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.0,
        rolling_friction: 0.0,
    };
    let table = world.add_body(Body::plane(Vec3::Z, 0.0, mat));
    let b1 = world.add_body(Body::dynamic_box(
        Vec3::splat(0.04),
        0.2,
        Vec3::new(0.0, 0.0, 0.04),
        Quat::IDENTITY,
        mat,
    ));
    let b2 = world.add_body(Body::dynamic_box(
        Vec3::splat(0.03),
        0.1,
        Vec3::new(0.0, 0.0, 0.11),
        Quat::IDENTITY,
        mat,
    ));

    let steps = 100_000;
    let start = Instant::now();
    for _ in 0..steps {
        world.step(dt);
    }
    let elapsed = start.elapsed();
    let total_m = world.bodies[b1].mass() + world.bodies[b2].mass();
    let expected_fn = total_m * 9.81;
    let actual_fn = world.contact_normal_force(table, b1, dt);

    println!(
        "Stack benchmark: {} steps ({:.1} s sim) in {:.2} ms ({:.0} steps/s, {:.0}x real-time)",
        steps,
        steps as f64 * dt,
        elapsed.as_secs_f64() * 1000.0,
        steps as f64 / elapsed.as_secs_f64(),
        (steps as f64 * dt) / elapsed.as_secs_f64()
    );
    println!(
        "  box1 z={:.6} m (expect 0.040000), box2 z={:.6} m (expect 0.110000)",
        world.bodies[b1].pos.z, world.bodies[b2].pos.z
    );
    println!(
        "  table normal force={:.4} N (expect {:.4} N)",
        actual_fn, expected_fn
    );
}
