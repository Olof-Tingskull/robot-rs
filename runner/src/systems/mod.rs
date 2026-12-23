//! The systems: everything that gets its turn every step. One file or folder each, and one name each in the files in `runner/systems`.

pub mod hardware;
pub mod instincts;
pub mod physics;
pub mod robot;

use std::path::PathBuf;

use serde_json::Value;

use crate::{Runner, Scene, State, Systems, setup};

pub trait System: Send {
    fn update(&mut self, state: &mut State, dt: f64);

    /// What it is, and all that it is made of. Every system must say it: when that changes, it is a new version.
    fn version(&self) -> Version;

    /// What there is to say of it when the run is over, if anything.
    fn told(&self, _: &State) -> Option<Value> {
        None
    }

    /// What it wants written down in the run, if anything.
    fn note(&self) -> Option<Value> {
        None
    }
}

/// `record` gives each new `made_of` under a name the next number: 1, 2, 3 ...
#[derive(Clone)]
pub struct Version {
    pub name: String,
    pub made_of: String,
}

impl Version {
    pub fn of(name: &str, files: &[(&str, &str)]) -> Self {
        Self { name: name.into(), made_of: files.iter().map(|(_, text)| *text).collect() }
    }
}

/// Files as they were when this program was built: what it runs, even if they have been changed since.
#[macro_export]
macro_rules! built_from {
    ($($file:literal),* $(,)?) => { &[$(($file, include_str!(concat!(env!("CARGO_MANIFEST_DIR"), "/../", $file)))),*] };
}

fn hardware(systems: &Systems) -> Result<PathBuf, String> {
    Ok(setup::part_file(systems.hardware.as_ref().ok_or("it has to be said what the robot is made of: hardware")?))
}

/// What the arm knows of itself.
pub fn arm_of(systems: &Systems, scene: &Scene) -> Result<::robot::arm::Arm, String> {
    let file = hardware(systems)?;
    let arm = ::robot::arm::Arm::load(&systems.robot_text()?).map_err(|e| format!("{}: {e}", file.display()))?;
    let place = scene.kitchen()?;
    if place.axis_angle_deg[3] != 0.0 {
        return Err("the arm cannot hang in a kitchen that is turned".into());
    }
    Ok(arm.moved(place.at()))
}

fn motors_of(systems: &Systems, runner: &Runner) -> Result<Option<hardware::motors::Motors>, String> {
    let Some(robot) = runner.state.parts.iter().find(|part| part.is_robot) else { return Ok(None) };
    let ropes: Vec<String> = (1..=robot.model.cable_ids.len()).map(|n| format!("rope_{n}")).collect();
    let motors: Vec<String> = robot.model.servos.iter().map(|motor| motor.name.clone()).collect();
    hardware::motors::Motors::load(&systems.name, &motors, &ropes)
}

/// From a name in a file to the system itself.
pub fn build(name: &str, scene: &Scene, systems: &Systems, runner: &Runner) -> Result<Box<dyn System>, String> {
    match name {
        "physics" => Ok(Box::new(physics::Physics)),
        "robot" => Ok(Box::new(robot::Robot::new(scene, systems, runner)?)),
        "instincts" => {
            let arm = runner.state.arm.is_some().then(|| arm_of(systems, scene)).transpose()?;
            Ok(Box::new(instincts::Instincts { arm: arm.map(instincts::arm::Steady::new) }))
        }
        "hardware" => Ok(Box::new(hardware::Hardware::new(scene, systems, runner)?)),
        other => Err(format!("there is no system called '{other}'")),
    }
}
