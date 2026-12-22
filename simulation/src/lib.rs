//! The simulation: a small, deterministic physics engine. It knows nothing about hands, grips or robots.
//!
//! Start with [`api`]: everything the outside may do to a running world, and everything it may read.
//! - Bodies, fixed or free (`Point`, `Plane`, `Sphere`, `Box`, `Capsule`, `Cylinder`, `Ellipsoid`)
//! - Joints (`Hinge`, `Slide`) with hard end stops; tendons, position servos, couplings, ropes
//! - Contacts with friction, twist and roll resistance, and soft pads
//! - Whole models and scenes read from TOML (`spec`)

pub mod api;
pub mod body;
pub mod collide;
pub mod gjk;
pub mod joint;
pub mod rope;
pub mod solver;
pub mod spec;
pub mod tendon;
pub mod world;

pub use math;

pub use api::{BodyState, Contact, JointState};
pub use body::{Body, BodyId, Material, Shape, SoftPad};
pub use collide::{ContactPoint, Manifold};
pub use joint::{Joint, JointId, JointKind};
pub use math::{Mat3, Quat, Real, Vec3};
pub use rope::{Cable, CableId};
pub use solver::SolverConfig;
pub use spec::{BodyKind, ModelInstance, ModelSensors, ModelSpec, WorldSpec};
pub use tendon::{PositionServo, Tendon};
pub use world::{ContactSnapshot, World};

pub const DEFAULT_DOOR_DRAWER_TOML: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/config/scenes/door_drawer.toml");
