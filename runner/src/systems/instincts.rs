//! The robot's instincts: what it does by itself, all the time, without being told each time. A function switches one on or off;
//! then it goes on by itself while the functions do other things.
//!
//! An instinct may look at everything, and can do nothing but order the hand. To add one: a case in `Instinct`, and what it
//! does in `step`. It is then a new version of the instincts, and touches every thing the robot can do.

use serde::{Deserialize, Serialize};
use sim_rs::World;

use super::hand::Orders;
use super::{System, Version};
use crate::{Part, State, built_from};

pub struct Instincts;

/// How often they act (s).
const EVERY_S: f64 = 0.02;
/// SIM: once a thing is held it is not tightened again until less than this share of the press is felt. On its way the press
/// wavers, and tightening at every dip ends in pressing far too hard.
const SLACK: f64 = 0.3;

/// Those that are on.
#[derive(Clone, Default)]
pub struct Active(Vec<On>);

#[derive(Clone)]
struct On {
    instinct: Instinct,
    /// For so many steps.
    steps: usize,
    /// It has felt all it wants to feel.
    content: bool,
}

#[derive(Clone, Serialize, Deserialize)]
#[serde(tag = "do", rename_all = "lowercase", deny_unknown_fields)]
pub enum Instinct {
    /// Keeps a thing pressed: whenever the bodies whose names begin with `by` feel less than so many newtons of it, it tightens.
    /// It never loosens.
    Hold { thing: String, by: String, newtons: f64, tighten: Vec<Tighten> },
}

/// Something that is tightened, by so much a second, and at most to `until`.
#[derive(Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Tighten {
    /// "pull": how hard a string may pull (N). "wind": how far a string is wound in (0 to 1). "turn": a motor's angle (radians).
    pub what: What,
    pub name: String,
    pub a_second: f64,
    pub until: f64,
}

#[derive(Clone, Copy, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum What {
    Pull,
    Wind,
    Turn,
}

impl System for Instincts {
    fn update(&mut self, state: &mut State, dt: f64) {
        let mut on = std::mem::take(&mut state.instincts);
        let every = (EVERY_S / dt).round().max(1.0) as usize;
        for one in &mut on.0 {
            if one.steps % every == 0 {
                one.step(&state.world, &state.parts, &state.bodies, &mut state.orders, dt);
            }
            one.steps += 1;
        }
        state.instincts = on;
    }

    fn version(&self) -> Version {
        Version::of("instincts", built_from!["runner/src/systems/instincts.rs"])
    }
}

impl Active {
    /// Switches it on, in place of any that keeps the same thing.
    pub fn on(&mut self, instinct: Instinct) {
        let Instinct::Hold { thing: new, .. } = &instinct;
        self.0.retain(|On { instinct: Instinct::Hold { thing, .. }, .. }| thing != new);
        self.0.push(On { instinct, steps: 0, content: false });
    }

    pub fn off(&mut self) {
        self.0.clear();
    }
}

impl On {
    fn step(&mut self, world: &World, parts: &[Part], bodies: &crate::Names, orders: &mut Orders, dt: f64) {
        match &self.instinct {
            Instinct::Hold { thing, by, newtons, tighten } => {
                let felt = crate::press(world, bodies, by, thing, dt);
                self.content = felt >= newtons * if self.content { SLACK } else { 1.0 };
                if self.content {
                    return;
                }
                for Tighten { what, name, a_second, until } in tighten {
                    let more = |now: f64| {
                        let next = now + a_second * EVERY_S;
                        if *a_second > 0.0 { next.min(*until).max(now) } else { next.max(*until).min(now) }
                    };
                    let (share, pull) = orders.string(name);
                    // The names were looked up when it was switched on.
                    let _ = match what {
                        What::Pull => orders.wind(parts, name, share, more(pull)),
                        What::Wind => orders.wind(parts, name, more(share), pull),
                        What::Turn => orders.turn(parts, name, more(orders.motor(name))),
                    };
                }
            }
        }
    }
}
