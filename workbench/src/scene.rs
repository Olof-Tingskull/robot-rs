//! What is put into the simulated world for a run: the things by shape and size, and the table with an edge.

use math::{Quat, Real, Vec3};
use robot::{ThingShape, ThingSpec};
use sim_rs::{Body, BodyId, Material, World};

use crate::bridge::GROUP_WORLD;

pub const DEFAULT_THINGS_TOML: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/config/things.toml");

/// Spawns this object resting cleanly on `z = 0` centered at `(x, y)`.
pub fn spawn_thing(thing: &ThingSpec, world: &mut World, x: Real, y: Real) -> BodyId {
    let mass = (thing.weight_g / 1000.0).max(0.001);
    let half = thing.resting_half_extents();
    let pos = Vec3::new(x, y, half.z);
    let roll_m = match thing.shape {
        ThingShape::Cylinder if !thing.standing => thing.rolling * half.z,
        ThingShape::Sphere => thing.rolling * half.z,
        _ => 0.0,
    };
    let mat = Material {
        friction: thing.friction,
        restitution: 0.0,
        priority: 1,
        soft_pad: None,
        twist_friction: 0.001,
        rolling_friction: roll_m,
    };
    let body = match thing.shape {
        ThingShape::Cylinder => {
            let r = thing.size_mm[0] * 0.0005;
            let hh = thing.size_mm[1] * 0.0005;
            let q = if thing.standing {
                Quat::IDENTITY
            } else {
                Quat::from_axis_angle(Vec3::X, core::f64::consts::FRAC_PI_2)
            };
            Body::dynamic_cylinder(r, hh, mass, pos, q, mat)
        }
        ThingShape::Cuboid => Body::dynamic_box(half, mass, pos, Quat::IDENTITY, mat),
        ThingShape::Sphere => {
            if (half.x - half.y).abs() < 1e-6 && (half.y - half.z).abs() < 1e-6 {
                Body::dynamic_sphere(half.x, mass, pos, mat)
            } else {
                Body::dynamic_ellipsoid(half, mass, pos, Quat::IDENTITY, mat)
            }
        }
    };
    let id = world.add_body(body);
    world.bodies[id].group = GROUP_WORLD;
    world.bodies[id].mask = 3;
    id
}

/// Finite tabletop box constants: top at `z = 0.0`, front edge at `x = 0.0`.
pub const EDGE_TABLE_HALF: Vec3 = Vec3::new(0.22, 0.36, 0.02);
pub const EDGE_TABLE_POS: Vec3 = Vec3::new(-0.22, 0.0, -0.02);

/// Spawns the finite tabletop as `body 0` so object stays `body 1` and hand indices stay identical.
pub fn spawn_edge_tabletop(world: &mut World) -> BodyId {
    let mut table = Body::static_box(
        EDGE_TABLE_HALF,
        EDGE_TABLE_POS,
        Quat::IDENTITY,
        Material::rigid(0.45, 0.0),
    );
    table.group = GROUP_WORLD;
    table.mask = u32::MAX;
    world.add_body(table)
}
