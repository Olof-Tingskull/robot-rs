//! The workbench: where the robot is tried in the simulation. Sets up a run, judges it, records it and shows it.
//! Nothing here would be on a real robot.

pub mod audit;
pub mod bridge;
pub mod grade;
pub mod ik;
pub mod probe;
pub mod recording;
pub mod render;
pub mod scene;

pub use audit::{GraspAudit, obb_overlap};
pub use bridge::{GROUP_HAND, GROUP_WORLD, Hand, HandSensors, read_feel};
pub use grade::{Grade, SettleTracker, TrialResult};
pub use ik::{IkSolution, solve_contact_ik};
pub use probe::{LiftPrediction, predict_lift};
pub use robot::*;
pub use scene::{DEFAULT_THINGS_TOML, EDGE_TABLE_HALF, EDGE_TABLE_POS, spawn_edge_tabletop, spawn_thing};
pub use sim_rs::*;
