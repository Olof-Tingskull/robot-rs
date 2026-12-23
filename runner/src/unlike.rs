//! A world that is not just as it is thought to be: things heavier or lighter, surfaces more slippery or less, skin softer or harder.
//! A run's setting, `physics=rough` (`runner/physics.toml`). The robot goes on thinking what the files say.

use std::collections::BTreeMap;

use serde::Deserialize;
use sim_rs::Vec3;

use crate::settings::{Luck, words};
use crate::{State, setup};

const FILE: &str = "runner/physics.toml";

#[derive(Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
struct Off {
    weight: f64,
    friction: f64,
    skin: f64,
}

/// What the robot thinks of a body: its weight (kg), and how rough it is.
#[derive(Clone, Copy)]
pub struct Thought {
    pub kg: f64,
    pub friction: f64,
}

/// Every body gets its own lot. What was thought of it is kept in `state.thought`.
pub fn make(state: &mut State, name: &str) -> Result<(), String> {
    let mut said = words(name).filter(|word| word.kind.is_some());
    let Some(word) = said.next() else { return Ok(()) };
    if let Some(kind) = word.kind.filter(|kind| *kind != "physics") {
        return Err(format!("there is no setting called '{kind}'"));
    }
    let levels: BTreeMap<String, Off> = toml::from_str(&setup::text(&setup::part_file(FILE))?).map_err(|e| format!("{FILE}: {e}"))?;
    let off = levels.get(word.is).ok_or(format!("physics cannot be '{}'", word.is))?;
    let robot: Vec<_> = state.parts.iter().filter(|part| part.is_robot).flat_map(|part| part.model.body_ids.clone()).collect();
    let mut luck = Luck(word.lot.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    for id in state.bodies.values() {
        let body = &mut state.world.bodies[*id];
        let (weight, friction, skin) = (1.0 + luck.about(off.weight), 1.0 + luck.about(off.friction), 1.0 + luck.about(off.skin));
        state.thought.insert(*id, Thought { kg: 1.0 / body.inv_mass, friction: body.material.friction });
        body.material.friction *= friction;
        if let Some(pad) = &mut body.material.soft_pad {
            pad.stiffness *= skin;
        }
        // What the robot itself weighs is known: it can be put on scales.
        if !body.is_static && !robot.contains(id) {
            body.inv_mass /= weight;
            body.inv_inertia_body = Vec3::new(body.inv_inertia_body.x / weight, body.inv_inertia_body.y / weight, body.inv_inertia_body.z / weight);
            body.sync_inertia();
        }
    }
    Ok(())
}

impl State {
    /// What the robot thinks a body weighs (kg). Nothing if it cannot be lifted.
    pub fn thought_kg(&self, id: sim_rs::BodyId) -> Option<f64> {
        let body = &self.world.bodies[id];
        (body.inv_mass > 0.0).then(|| self.thought.get(&id).map_or(1.0 / body.inv_mass, |thought| thought.kg))
    }

    pub fn thought_friction(&self, id: sim_rs::BodyId) -> f64 {
        self.thought.get(&id).map_or(self.world.bodies[id].material.friction, |thought| thought.friction)
    }
}
