//! The robot: how it plans a grip and closes by feel. Everything here would also be on a real robot.
//!
//! It never asks the simulation anything: this crate does not depend on it, so it cannot.
//! Measurements and [`Feel`] come in, a [`HandCommand`] and a place for the wrist go out.

pub mod edge;
pub mod grip;
pub mod hand;
pub mod memory;
pub mod thing;

pub use edge::{EDGE_TABLE_X, EdgeController, EdgePhase, EdgePlan, plan_edge};
pub use grip::{
    ApproachKind, ClosingMode, GraspPlan, GripConfig, Instinct, LevelsCfg, Phase, plan_above, plan_for, plan_side,
};
pub use hand::{Feel, HandCommand};
pub use memory::{DEFAULT_RECIPES_JSON, GripRecipe, RecipeDb};
pub use thing::{ThingShape, ThingSpec};

pub const DEFAULT_HAND_TOML: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/config/hand3.toml");
pub const DEFAULT_HAND_SIDE_TOML: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/config/hand3_side.toml");
pub const DEFAULT_GRIP_TOML: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/config/grip.toml");
