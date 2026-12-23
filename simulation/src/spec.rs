//! Declarative TOML-driven model and scene builder for `sim-rs` (`serde` + `toml`).
//!
//! Nothing about a specific robot, hand, door, or scene is hardcoded here:
//! bodies, materials, soft pads, joints, tendons, servos, polynomial couplings,
//! and cables are all described in TOML and spawned directly into a `World`.

use std::collections::BTreeMap;
use std::fs;
use std::path::Path;

use serde::Deserialize;

use crate::body::{Body, BodyId, Material, Shape, SoftPad};
use crate::joint::{Joint, JointId, JointKind};
use crate::math::{Quat, Real, Vec3};
use crate::rope::Cable;
use crate::tendon::{PositionServo, Tendon};
use crate::world::World;

#[derive(Clone, Copy, Debug)]
pub struct WorldSpec {
    pub gravity: Vec3,
    pub dt: Real,
    pub iterations: usize,
    pub position_iterations: usize,
    pub slop: Real,
    pub warm_start: bool,
}

impl Default for WorldSpec {
    fn default() -> Self {
        Self {
            gravity: Vec3::new(0.0, 0.0, -9.81),
            dt: 0.001,
            iterations: 48,
            position_iterations: 8,
            slop: 0.0001,
            warm_start: true,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyKind {
    Static,
    Dynamic,
    Anchor,
    Carrier,
}

#[derive(Clone, Debug)]
pub struct BodySpec {
    pub name: String,
    pub kind: BodyKind,
    pub shape: Shape,
    pub pos: Vec3,
    pub quat: Quat,
    pub mass: Real,
    pub inertia: Real,
    pub material: String,
    pub group: u32,
    pub mask: u32,
    pub gravity_scale: Option<Real>,
    pub linear_damping: Real,
    pub angular_damping: Real,
    pub vel: Vec3,
    pub omega: Vec3,
    /// Optional symmetric Y-opening support for grippers/hands.
    pub shift_y_sign: Real,
    pub stretch_y_min: bool,
    pub color: String,
    /// The body this shape is a part of.
    pub part_of: Option<String>,
}

#[derive(Clone, Debug)]
pub struct JointSpec {
    pub name: String,
    pub kind: JointKind,
    pub parent: String,
    pub child: String,
    pub anchor: Vec3,
    pub axis: Vec3,
    pub limits: Option<(Real, Real)>,
    pub stiffness: Real,
    pub spring_ref: Real,
    pub damping: Real,
    pub collide_connected: bool,
    pub motor_effort: Real,
    pub shift_y_sign: Real,
}

#[derive(Clone, Debug)]
pub struct TendonSpec {
    pub name: String,
    /// `(joint_name, lever_arm_m)` pairs.
    pub joints: Vec<(String, Real)>,
    pub stiffness: Real,
    pub damping: Real,
    pub max_force: Real,
    pub max_speed: Real,
    pub overdrive: Real,
}

#[derive(Clone, Debug)]
pub struct ServoSpec {
    pub name: String,
    pub joint: String,
    pub kp: Real,
    pub kd: Real,
    pub max_torque: Real,
    pub limits: Option<(Real, Real)>,
}

#[derive(Clone, Debug)]
pub struct CouplingSpec {
    pub name: String,
    pub driver: String,
    pub follower_servo: String,
    /// Polynomial coefficients `[c0, c1, c2, ...]` for `sum(c_k * q^k)`.
    pub poly: Vec<Real>,
    pub limits: Option<(Real, Real)>,
}

#[derive(Clone, Debug)]
pub struct CableSpec {
    pub name: String,
    pub a: String,
    pub b: String,
    pub local_a: Vec3,
    pub local_b: Vec3,
    pub rest_length: Real,
    pub joint_damping: Real,
    pub elastic: Option<(Real, Real)>,
}

/// Complete declarative specification of a robot, mechanism, or whole scene.
#[derive(Clone, Debug)]
pub struct ModelSpec {
    pub name: String,
    pub world: WorldSpec,
    pub materials: BTreeMap<String, Material>,
    pub bodies: Vec<BodySpec>,
    pub joints: Vec<JointSpec>,
    pub tendons: Vec<TendonSpec>,
    pub servos: Vec<ServoSpec>,
    pub couplings: Vec<CouplingSpec>,
    pub cables: Vec<CableSpec>,
}

#[derive(Clone, Debug)]
pub struct TendonRuntime {
    pub name: String,
    pub tendon: Tendon,
    pub full_travel: Real,
    /// The hardest its motor can pull (N), also when it is told to pull less.
    pub strongest: Real,
}

#[derive(Clone, Debug)]
pub struct ServoRuntime {
    pub name: String,
    pub servo: PositionServo,
    pub limits: Option<(Real, Real)>,
}

#[derive(Clone, Debug)]
pub struct CouplingRuntime {
    pub name: String,
    pub driver: JointId,
    pub follower_servo_idx: usize,
    pub poly: Vec<Real>,
    pub limits: Option<(Real, Real)>,
}

/// Live spawned instance of a `ModelSpec` inside a `World`.
#[derive(Clone, Debug)]
pub struct ModelInstance {
    pub body_map: BTreeMap<String, BodyId>,
    pub body_ids: Vec<BodyId>,
    pub colliding_body_ids: Vec<BodyId>,
    pub joint_map: BTreeMap<String, JointId>,
    pub joint_ids: Vec<JointId>,
    pub joint_names: Vec<String>,
    pub tendons: Vec<TendonRuntime>,
    pub servos: Vec<ServoRuntime>,
    pub couplings: Vec<CouplingRuntime>,
    pub cable_ids: Vec<usize>,
}

/// Generic sensor snapshot read from any spawned `ModelInstance`.
#[derive(Clone, Debug)]
pub struct ModelSensors {
    pub joint_pos: Vec<Real>,
    pub joint_vel: Vec<Real>,
    pub tendon_force_n: Vec<Real>,
    pub tendon_len_m: Vec<Real>,
}

// ---- Raw serde DTOs for crisp TOML parsing ----

#[derive(Deserialize)]
struct RawModelFile {
    #[serde(default)]
    model: RawModelMeta,
    #[serde(default)]
    world: RawWorld,
    #[serde(default)]
    material: BTreeMap<String, RawMaterial>,
    #[serde(default)]
    body: Vec<RawBody>,
    #[serde(default)]
    joint: Vec<RawJoint>,
    #[serde(default)]
    tendon: Vec<RawTendon>,
    #[serde(default)]
    servo: Vec<RawServo>,
    #[serde(default)]
    coupling: Vec<RawCoupling>,
    #[serde(default)]
    cable: Vec<RawCable>,
}

#[derive(Default, Deserialize)]
struct RawModelMeta {
    name: Option<String>,
}

#[derive(Default, Deserialize)]
struct RawWorld {
    gravity: Option<[Real; 3]>,
    dt: Option<Real>,
    iterations: Option<usize>,
    position_iterations: Option<usize>,
    slop: Option<Real>,
    warm_start: Option<bool>,
}

#[derive(Default, Deserialize)]
struct RawSoftPad {
    stiffness: Real,
    damping: Real,
    #[serde(default = "default_patch_r")]
    patch_radius_m: Real,
    #[serde(default)]
    tissue_twist_gain: Real,
    #[serde(default)]
    tissue_roll_gain: Real,
    #[serde(default)]
    shear_damping: Real,
}

fn default_patch_r() -> Real {
    0.010
}

#[derive(Default, Deserialize)]
struct RawMaterial {
    friction: Option<Real>,
    restitution: Option<Real>,
    priority: Option<i32>,
    twist_friction: Option<Real>,
    rolling_friction: Option<Real>,
    soft_pad: Option<RawSoftPad>,
}

#[derive(Deserialize)]
struct RawBody {
    name: String,
    kind: Option<String>,
    shape: Option<String>,
    normal: Option<[Real; 3]>,
    offset: Option<Real>,
    radius: Option<Real>,
    half_height: Option<Real>,
    half: Option<[Real; 3]>,
    size: Option<[Real; 3]>,
    radii: Option<[Real; 3]>,
    pos: Option<[Real; 3]>,
    quat: Option<[Real; 4]>,
    axis_angle_deg: Option<[Real; 4]>,
    mass: Option<Real>,
    inertia: Option<Real>,
    material: Option<String>,
    group: Option<u32>,
    mask: Option<u32>,
    gravity_scale: Option<Real>,
    linear_damping: Option<Real>,
    angular_damping: Option<Real>,
    vel: Option<[Real; 3]>,
    omega: Option<[Real; 3]>,
    shift_y_sign: Option<Real>,
    stretch_y_min: Option<bool>,
    color: Option<String>,
    part_of: Option<String>,
}

#[derive(Deserialize)]
struct RawJoint {
    name: String,
    kind: Option<String>,
    parent: String,
    child: String,
    anchor: Option<[Real; 3]>,
    axis: Option<[Real; 3]>,
    limits: Option<[Real; 2]>,
    limits_deg: Option<[Real; 2]>,
    stiffness: Option<Real>,
    spring_ref: Option<Real>,
    spring_ref_deg: Option<Real>,
    damping: Option<Real>,
    collide_connected: Option<bool>,
    motor_effort: Option<Real>,
    shift_y_sign: Option<Real>,
}

#[derive(Deserialize)]
struct RawTendonJoint {
    name: String,
    arm: Real,
}

#[derive(Deserialize)]
struct RawTendon {
    name: String,
    joints: Vec<RawTendonJoint>,
    stiffness: Real,
    damping: Option<Real>,
    max_force: Real,
    max_speed: Option<Real>,
    overdrive: Option<Real>,
}

#[derive(Deserialize)]
struct RawServo {
    name: String,
    joint: String,
    kp: Real,
    kd: Option<Real>,
    max_torque: Real,
    limits: Option<[Real; 2]>,
    limits_deg: Option<[Real; 2]>,
}

#[derive(Deserialize)]
struct RawCoupling {
    name: String,
    driver: String,
    servo: String,
    poly: Vec<Real>,
    limits: Option<[Real; 2]>,
    limits_deg: Option<[Real; 2]>,
}

#[derive(Deserialize)]
struct RawElastic {
    stiffness: Real,
    damping: Option<Real>,
}

#[derive(Deserialize)]
struct RawCable {
    name: String,
    a: String,
    b: String,
    local_a: Option<[Real; 3]>,
    local_b: Option<[Real; 3]>,
    rest_length: Real,
    joint_damping: Option<Real>,
    elastic: Option<RawElastic>,
}

#[inline]
fn v3(a: [Real; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

#[inline]
fn resolve_limits(limits: Option<[Real; 2]>, limits_deg: Option<[Real; 2]>) -> Option<(Real, Real)> {
    if let Some([lo, hi]) = limits_deg {
        Some((lo.to_radians(), hi.to_radians()))
    } else {
        limits.map(|[lo, hi]| (lo, hi))
    }
}

impl ModelSpec {
    /// Loads a `ModelSpec` from a TOML file using `serde` + `toml`.
    pub fn load_from_toml(path: impl AsRef<Path>) -> Result<Self, String> {
        let p = path.as_ref();
        let text = fs::read_to_string(p)
            .map_err(|e| format!("failed to read {}: {e}", p.display()))?;
        Self::from_toml_str(&text).map_err(|e| format!("{}: {e}", p.display()))
    }

    /// Parses a `ModelSpec` from a TOML string.
    pub fn from_toml_str(text: &str) -> Result<Self, String> {
        let raw: RawModelFile = toml::from_str(text).map_err(|e| e.to_string())?;

        let mut world = WorldSpec::default();
        if let Some(g) = raw.world.gravity {
            world.gravity = v3(g);
        }
        if let Some(v) = raw.world.dt {
            world.dt = v;
        }
        if let Some(v) = raw.world.iterations {
            world.iterations = v;
        }
        if let Some(v) = raw.world.position_iterations {
            world.position_iterations = v;
        }
        if let Some(v) = raw.world.slop {
            world.slop = v;
        }
        if let Some(v) = raw.world.warm_start {
            world.warm_start = v;
        }

        let mut materials = BTreeMap::new();
        materials.insert("default".into(), Material::default());
        for (mname, rm) in raw.material {
            let mut m = Material::default();
            if let Some(v) = rm.friction { m.friction = v; }
            if let Some(v) = rm.restitution { m.restitution = v; }
            if let Some(v) = rm.priority { m.priority = v; }
            if let Some(v) = rm.twist_friction { m.twist_friction = v; }
            if let Some(v) = rm.rolling_friction { m.rolling_friction = v; }
            if let Some(sp) = rm.soft_pad {
                m.soft_pad = Some(SoftPad {
                    stiffness: sp.stiffness,
                    damping: sp.damping,
                    patch_radius_m: sp.patch_radius_m,
                    tissue_twist_gain: sp.tissue_twist_gain,
                    tissue_roll_gain: sp.tissue_roll_gain,
                    shear_damping: sp.shear_damping,
                });
            }
            materials.insert(mname, m);
        }

        let mut bodies = Vec::with_capacity(raw.body.len());
        for rb in raw.body {
            let kind = match rb.kind.as_deref().unwrap_or("dynamic") {
                "static" => BodyKind::Static,
                "dynamic" => BodyKind::Dynamic,
                "anchor" => BodyKind::Anchor,
                "carrier" => BodyKind::Carrier,
                other => return Err(format!("body '{}': unknown kind '{other}'", rb.name)),
            };
            let shape_name = rb.shape.as_deref().unwrap_or(match kind {
                BodyKind::Anchor | BodyKind::Carrier => "point",
                _ => "box",
            });
            let shape = match shape_name {
                "point" => Shape::Point,
                "plane" => Shape::Plane {
                    normal: rb.normal.map(v3).unwrap_or(Vec3::Z).normalized_or(Vec3::Z),
                    offset: rb.offset.unwrap_or(0.0),
                },
                "sphere" => Shape::Sphere {
                    radius: rb.radius.ok_or_else(|| format!("body '{}': sphere requires 'radius'", rb.name))?,
                },
                "box" => {
                    let half = if let Some(h) = rb.half {
                        v3(h)
                    } else if let Some(s) = rb.size {
                        v3(s) * 0.5
                    } else {
                        return Err(format!("body '{}': box requires 'half' or 'size'", rb.name));
                    };
                    Shape::Box { half }
                }
                "capsule" => Shape::Capsule {
                    radius: rb.radius.ok_or_else(|| format!("body '{}': capsule requires 'radius'", rb.name))?,
                    half_height: rb.half_height.ok_or_else(|| format!("body '{}': capsule requires 'half_height'", rb.name))?,
                },
                "cylinder" => Shape::Cylinder {
                    radius: rb.radius.ok_or_else(|| format!("body '{}': cylinder requires 'radius'", rb.name))?,
                    half_height: rb.half_height.ok_or_else(|| format!("body '{}': cylinder requires 'half_height'", rb.name))?,
                },
                "ellipsoid" => Shape::Ellipsoid {
                    radii: rb.radii.map(v3).ok_or_else(|| format!("body '{}': ellipsoid requires 'radii'", rb.name))?,
                },
                other => return Err(format!("body '{}': unknown shape '{other}'", rb.name)),
            };
            let quat = if let Some([w, x, y, z]) = rb.quat {
                Quat::new(w, x, y, z).normalized()
            } else if let Some([x, y, z, deg]) = rb.axis_angle_deg {
                Quat::from_axis_angle(Vec3::new(x, y, z).normalized_or(Vec3::Z), deg.to_radians())
            } else {
                Quat::IDENTITY
            };
            let default_gm = if matches!(kind, BodyKind::Anchor | BodyKind::Carrier) {
                (0, 0)
            } else {
                (1, u32::MAX)
            };
            bodies.push(BodySpec {
                name: rb.name,
                kind,
                shape,
                pos: rb.pos.map(v3).unwrap_or(Vec3::ZERO),
                quat,
                mass: rb.mass.unwrap_or(0.1),
                inertia: rb.inertia.unwrap_or(0.00005),
                material: rb.material.unwrap_or_else(|| "default".into()),
                group: rb.group.unwrap_or(default_gm.0),
                mask: rb.mask.unwrap_or(default_gm.1),
                gravity_scale: rb.gravity_scale,
                linear_damping: rb.linear_damping.unwrap_or(0.0),
                angular_damping: rb.angular_damping.unwrap_or(0.0),
                vel: rb.vel.map(v3).unwrap_or(Vec3::ZERO),
                omega: rb.omega.map(v3).unwrap_or(Vec3::ZERO),
                shift_y_sign: rb.shift_y_sign.unwrap_or(0.0),
                stretch_y_min: rb.stretch_y_min.unwrap_or(false),
                color: rb.color.unwrap_or_else(|| "#60a5fa".into()),
                part_of: rb.part_of,
            });
        }

        let mut joints = Vec::with_capacity(raw.joint.len());
        for rj in raw.joint {
            let kind = match rj.kind.as_deref().unwrap_or("hinge") {
                "hinge" => JointKind::Hinge,
                "slide" => JointKind::Slide,
                "weld" => JointKind::Weld,
                other => return Err(format!("joint '{}': unknown kind '{other}'", rj.name)),
            };
            let spring_ref = rj
                .spring_ref_deg
                .map(f64::to_radians)
                .or(rj.spring_ref)
                .unwrap_or(0.0);
            joints.push(JointSpec {
                name: rj.name,
                kind,
                parent: rj.parent,
                child: rj.child,
                anchor: rj.anchor.map(v3).unwrap_or(Vec3::ZERO),
                axis: rj.axis.map(v3).unwrap_or(Vec3::Z),
                limits: resolve_limits(rj.limits, rj.limits_deg),
                stiffness: rj.stiffness.unwrap_or(0.0),
                spring_ref,
                damping: rj.damping.unwrap_or(0.0),
                collide_connected: rj.collide_connected.unwrap_or(false),
                motor_effort: rj.motor_effort.unwrap_or(0.0),
                shift_y_sign: rj.shift_y_sign.unwrap_or(0.0),
            });
        }

        let tendons = raw
            .tendon
            .into_iter()
            .map(|rt| TendonSpec {
                name: rt.name,
                joints: rt.joints.into_iter().map(|j| (j.name, j.arm)).collect(),
                stiffness: rt.stiffness,
                damping: rt.damping.unwrap_or(0.0),
                max_force: rt.max_force,
                max_speed: rt.max_speed.unwrap_or(1.0),
                overdrive: rt.overdrive.unwrap_or(0.0),
            })
            .collect();

        let servos = raw
            .servo
            .into_iter()
            .map(|rs| ServoSpec {
                name: rs.name,
                joint: rs.joint,
                kp: rs.kp,
                kd: rs.kd.unwrap_or(0.0),
                max_torque: rs.max_torque,
                limits: resolve_limits(rs.limits, rs.limits_deg),
            })
            .collect();

        let couplings = raw
            .coupling
            .into_iter()
            .map(|rc| CouplingSpec {
                name: rc.name,
                driver: rc.driver,
                follower_servo: rc.servo,
                poly: rc.poly,
                limits: resolve_limits(rc.limits, rc.limits_deg),
            })
            .collect();

        let cables = raw
            .cable
            .into_iter()
            .map(|rc| CableSpec {
                name: rc.name,
                a: rc.a,
                b: rc.b,
                local_a: rc.local_a.map(v3).unwrap_or(Vec3::ZERO),
                local_b: rc.local_b.map(v3).unwrap_or(Vec3::ZERO),
                rest_length: rc.rest_length,
                joint_damping: rc.joint_damping.unwrap_or(0.0),
                elastic: rc.elastic.map(|e| (e.stiffness, e.damping.unwrap_or(0.0))),
            })
            .collect();

        Ok(Self {
            name: raw.model.name.unwrap_or_else(|| "model".into()),
            world,
            materials,
            bodies,
            joints,
            tendons,
            servos,
            couplings,
            cables,
        })
    }

    /// Creates a configured `World` and spawns this entire specification at the origin.
    pub fn build_world(&self) -> Result<(World, ModelInstance), String> {
        let mut w = World::new(self.world.gravity);
        w.solver_cfg.iterations = self.world.iterations;
        w.solver_cfg.position_iterations = self.world.position_iterations;
        w.solver_cfg.slop = self.world.slop;
        w.solver_cfg.warm_start = self.world.warm_start;
        let inst = self.spawn(&mut w, Vec3::ZERO, Quat::IDENTITY)?;
        Ok((w, inst))
    }

    /// Spawns this specification into `world` mounted at `(root_pos, root_quat)`.
    pub fn spawn(
        &self,
        world: &mut World,
        root_pos: Vec3,
        root_quat: Quat,
    ) -> Result<ModelInstance, String> {
        self.spawn_with_gap(world, root_pos, root_quat, 0.0)
    }

    /// Spawns this specification into `world`, applying an optional symmetric `gap_half_y`
    /// to any bodies/joints tagged with `shift_y_sign` or `stretch_y_min` (e.g. opening a gripper).
    pub fn spawn_with_gap(
        &self,
        world: &mut World,
        root_pos: Vec3,
        root_quat: Quat,
        gap_half_y: Real,
    ) -> Result<ModelInstance, String> {
        let rq = root_quat.normalized();
        let to_world_pos = |local: Vec3| root_pos + rq.rotate(local);
        let to_world_dir = |local: Vec3| rq.rotate(local).normalized_or(Vec3::Z);
        let to_world_quat = |local: Quat| rq.mul(local).normalized();

        let mut body_map = BTreeMap::new();
        let mut body_ids = Vec::with_capacity(self.bodies.len());
        let mut colliding_body_ids = Vec::new();

        for bs in &self.bodies {
            let mat = *self
                .materials
                .get(&bs.material)
                .ok_or_else(|| format!("body '{}': unknown material '{}'", bs.name, bs.material))?;
            let mut local_pos = bs.pos;
            local_pos.y += bs.shift_y_sign * gap_half_y;
            let pos = if matches!(bs.shape, Shape::Plane { .. }) {
                bs.pos
            } else {
                to_world_pos(local_pos)
            };
            let quat = to_world_quat(bs.quat);

            let mut shape = bs.shape;
            if bs.stretch_y_min {
                if let Shape::Box { ref mut half } = shape {
                    half.y = gap_half_y.max(half.y);
                }
            }

            let mut body = match bs.kind {
                BodyKind::Anchor => Body::anchor(pos),
                BodyKind::Carrier => Body::carrier(pos, quat, bs.mass, bs.inertia),
                BodyKind::Static => match shape {
                    // The floor goes along with the room it is in.
                    Shape::Plane { normal, offset } => {
                        let normal = to_world_dir(normal);
                        Body::plane(normal, offset + normal.dot(root_pos), mat)
                    }
                    Shape::Box { half } => Body::static_box(half, pos, quat, mat),
                    _ => Body::still(shape, pos, quat, mat),
                },
                BodyKind::Dynamic => match shape {
                    Shape::Sphere { radius } => {
                        let mut b = Body::dynamic_sphere(radius, bs.mass, pos, mat);
                        b.quat = quat;
                        b
                    }
                    Shape::Box { half } => Body::dynamic_box(half, bs.mass, pos, quat, mat),
                    Shape::Capsule { radius, half_height } => {
                        Body::dynamic_capsule(radius, half_height, bs.mass, pos, quat, mat)
                    }
                    Shape::Cylinder { radius, half_height } => {
                        Body::dynamic_cylinder(radius, half_height, bs.mass, pos, quat, mat)
                    }
                    Shape::Ellipsoid { radii } => {
                        Body::dynamic_ellipsoid(radii, bs.mass, pos, quat, mat)
                    }
                    other => {
                        return Err(format!(
                            "body '{}': unsupported dynamic shape {:?}",
                            bs.name, other
                        ))
                    }
                },
            };

            body.group = bs.group;
            body.mask = bs.mask;
            if let Some(gs) = bs.gravity_scale {
                body.gravity_scale = gs;
            }
            body.linear_damping = bs.linear_damping;
            body.angular_damping = bs.angular_damping;
            body.vel = rq.rotate(bs.vel);
            body.omega = rq.rotate(bs.omega);

            if let Some(whole) = &bs.part_of {
                let whole = *body_map.get(whole).ok_or_else(|| format!("body '{}': no body '{whole}' before it", bs.name))?;
                body.is_static = true; // it does not move by itself
                body.fasten(whole, &world.bodies[whole]);
            }
            let id = world.add_body(body);
            if bs.kind != BodyKind::Carrier && bs.kind != BodyKind::Anchor {
                colliding_body_ids.push(id);
            }
            body_map.insert(bs.name.clone(), id);
            body_ids.push(id);
        }

        let mut joint_map = BTreeMap::new();
        let mut joint_ids = Vec::with_capacity(self.joints.len());
        let mut joint_names = Vec::with_capacity(self.joints.len());

        for js in &self.joints {
            let a = *body_map
                .get(&js.parent)
                .ok_or_else(|| format!("joint '{}': unknown parent '{}'", js.name, js.parent))?;
            let b = *body_map
                .get(&js.child)
                .ok_or_else(|| format!("joint '{}': unknown child '{}'", js.name, js.child))?;
            let mut local_anchor = js.anchor;
            local_anchor.y += js.shift_y_sign * gap_half_y;
            let anchor = to_world_pos(local_anchor);
            let axis = to_world_dir(js.axis);
            let mut j = match js.kind {
                JointKind::Hinge => Joint::hinge(&world.bodies, a, b, anchor, axis, js.limits),
                JointKind::Slide => Joint::slide(&world.bodies, a, b, anchor, axis, js.limits),
                JointKind::Weld => Joint::weld(&world.bodies, a, b, anchor),
            };
            j.stiffness = js.stiffness;
            j.spring_ref = js.spring_ref;
            j.damping = js.damping;
            j.collide_connected = js.collide_connected;
            j.motor_effort = js.motor_effort;
            let jid = world.add_joint(j);
            joint_map.insert(js.name.clone(), jid);
            joint_ids.push(jid);
            joint_names.push(js.name.clone());
        }

        let mut tendons = Vec::with_capacity(self.tendons.len());
        for ts in &self.tendons {
            let mut pairs = Vec::with_capacity(ts.joints.len());
            for (jname, arm) in &ts.joints {
                let jid = *joint_map
                    .get(jname)
                    .ok_or_else(|| format!("tendon '{}': unknown joint '{}'", ts.name, jname))?;
                pairs.push((jid, *arm));
            }
            let t = Tendon::new(pairs, ts.stiffness, ts.damping, ts.max_force, ts.max_speed);
            let full_travel = t.full_travel(&world.joints, ts.overdrive);
            tendons.push(TendonRuntime {
                name: ts.name.clone(),
                tendon: t,
                full_travel,
                strongest: ts.max_force,
            });
        }

        let mut servo_idx_map = BTreeMap::new();
        let mut servos = Vec::with_capacity(self.servos.len());
        for ss in &self.servos {
            let jid = *joint_map
                .get(&ss.joint)
                .ok_or_else(|| format!("servo '{}': unknown joint '{}'", ss.name, ss.joint))?;
            let idx = servos.len();
            servo_idx_map.insert(ss.name.clone(), idx);
            servos.push(ServoRuntime {
                name: ss.name.clone(),
                servo: PositionServo {
                    joint: jid,
                    kp: ss.kp,
                    kd: ss.kd,
                    max_torque: ss.max_torque,
                    target: 0.0,
                },
                limits: ss.limits,
            });
        }

        let mut couplings = Vec::with_capacity(self.couplings.len());
        for cs in &self.couplings {
            let driver = *joint_map
                .get(&cs.driver)
                .ok_or_else(|| format!("coupling '{}': unknown driver '{}'", cs.name, cs.driver))?;
            let follower_servo_idx = *servo_idx_map.get(&cs.follower_servo).ok_or_else(|| {
                format!(
                    "coupling '{}': unknown follower servo '{}'",
                    cs.name, cs.follower_servo
                )
            })?;
            couplings.push(CouplingRuntime {
                name: cs.name.clone(),
                driver,
                follower_servo_idx,
                poly: cs.poly.clone(),
                limits: cs.limits,
            });
        }

        let mut cable_ids = Vec::with_capacity(self.cables.len());
        for cs in &self.cables {
            let a = *body_map
                .get(&cs.a)
                .ok_or_else(|| format!("cable '{}': unknown body a '{}'", cs.name, cs.a))?;
            let b = *body_map
                .get(&cs.b)
                .ok_or_else(|| format!("cable '{}': unknown body b '{}'", cs.name, cs.b))?;
            let mut cab = match cs.elastic {
                Some((k, c)) => Cable::elastic(a, cs.local_a, b, cs.local_b, cs.rest_length, k, c),
                None => Cable::inextensible(a, cs.local_a, b, cs.local_b, cs.rest_length),
            };
            cab.joint_damping = cs.joint_damping;
            cable_ids.push(world.add_cable(cab));
        }

        Ok(ModelInstance {
            body_map,
            body_ids,
            colliding_body_ids,
            joint_map,
            joint_ids,
            joint_names,
            tendons,
            servos,
            couplings,
            cable_ids,
        })
    }

    /// Returns the color palette for every body in spawn order (for viewers).
    pub fn body_colors(&self) -> Vec<&str> {
        self.bodies.iter().map(|b| b.color.as_str()).collect()
    }
}

impl ModelInstance {
    pub fn body(&self, name: &str) -> Option<BodyId> {
        self.body_map.get(name).copied()
    }

    pub fn joint(&self, name: &str) -> Option<JointId> {
        self.joint_map.get(name).copied()
    }

    pub fn set_tendon_close(&mut self, name: &str, close: Real) {
        if let Some(tr) = self.tendons.iter_mut().find(|t| t.name == name) {
            tr.tendon.set_close(close, tr.full_travel);
        }
    }

    pub fn set_servo_target(&mut self, name: &str, target: Real) {
        if let Some(sr) = self.servos.iter_mut().find(|s| s.name == name) {
            let t = if let Some((lo, hi)) = sr.limits {
                target.clamp(lo, hi)
            } else {
                target
            };
            sr.servo.target = t;
        }
    }

    /// Applies one control tick: clears `motor_effort` on this model's joints,
    /// steps all tendons, updates polynomial couplings, and applies all position servos.
    pub fn apply_controls(&mut self, world: &mut World, dt: Real) {
        for &jid in &self.joint_ids {
            world.joints[jid].motor_effort = 0.0;
        }
        for tr in &mut self.tendons {
            tr.tendon.apply(&mut world.joints, dt);
        }
        for c in &self.couplings {
            let q = world.joints[c.driver].position;
            let mut val = 0.0;
            let mut qpow = 1.0;
            for &coef in &c.poly {
                val += coef * qpow;
                qpow *= q;
            }
            if let Some((lo, hi)) = c.limits {
                val = val.clamp(lo, hi);
            }
            let sr = &mut self.servos[c.follower_servo_idx];
            sr.servo.target = if let Some((lo, hi)) = sr.limits {
                val.clamp(lo, hi)
            } else {
                val
            };
        }
        for sr in &self.servos {
            sr.servo.apply(&mut world.joints);
        }
    }

    /// Smoothly moves a kinematic body toward `target_pos` over `dt`.
    pub fn move_body(&self, world: &mut World, name: &str, target_pos: Vec3, dt: Real) {
        if let Some(&id) = self.body_map.get(name) {
            let b = &mut world.bodies[id];
            b.vel = (target_pos - b.pos) * (1.0 / dt);
            b.pos = target_pos;
        }
    }

    /// Smoothly moves and rotates a kinematic body toward `(target_pos, target_quat)` over `dt`.
    pub fn move_body_pose(
        &self,
        world: &mut World,
        name: &str,
        target_pos: Vec3,
        target_quat: Quat,
        dt: Real,
    ) {
        if let Some(&id) = self.body_map.get(name) {
            let b = &mut world.bodies[id];
            let inv_dt = 1.0 / dt;
            b.vel = (target_pos - b.pos) * inv_dt;
            let mut dq = target_quat.mul(b.quat.conj()).normalized();
            if dq.w < 0.0 {
                dq = Quat::new(-dq.w, -dq.x, -dq.y, -dq.z);
            }
            let sin_h = (dq.x * dq.x + dq.y * dq.y + dq.z * dq.z).sqrt();
            let omega = if sin_h > 1e-8 {
                let angle = 2.0 * sin_h.atan2(dq.w);
                Vec3::new(dq.x / sin_h, dq.y / sin_h, dq.z / sin_h) * (angle * inv_dt)
            } else {
                Vec3::ZERO
            };
            b.omega = omega;
            b.pos = target_pos;
            b.quat = target_quat.normalized();
            b.rot = b.quat.to_mat3();
        }
    }

    /// Total normal contact force exerted by this model's bodies on `target` (N).
    pub fn contact_force_on(&self, world: &World, target: BodyId, dt: Real) -> Real {
        let inv_dt = 1.0 / dt;
        world
            .solver
            .constraints
            .iter()
            .filter(|c| {
                (c.a == target && self.colliding_body_ids.contains(&c.b))
                    || (c.b == target && self.colliding_body_ids.contains(&c.a))
            })
            .map(|c| c.jn * inv_dt)
            .sum()
    }

    pub fn read_sensors(&self, world: &World) -> ModelSensors {
        ModelSensors {
            joint_pos: self.joint_ids.iter().map(|&id| world.joints[id].position).collect(),
            joint_vel: self.joint_ids.iter().map(|&id| world.joints[id].velocity).collect(),
            tendon_force_n: self.tendons.iter().map(|t| t.tendon.tension).collect(),
            tendon_len_m: self.tendons.iter().map(|t| t.tendon.length).collect(),
        }
    }
}
