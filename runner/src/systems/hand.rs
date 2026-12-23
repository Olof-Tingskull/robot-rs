//! The robot's hand as a system: its strings, its motors, and the palm that is carried from outside. It does as it is ordered,
//! step after step, and what is ordered stays until it is ordered otherwise.
//!
//! Like the scene it is what the robot has to make do with: nothing changes it while the world lives. Here is also the place
//! for a hand that is built a little wrong: strings that pull too little, motors that miss.

use std::collections::{BTreeMap, BTreeSet};

use sim_rs::{BodyId, ModelInstance, Quat, Vec3, World};

use super::motors::Motors;
use super::{System, Version};
use crate::{Part, State};

pub struct Hand {
    pub motors: Option<Motors>,
    pub version: Version,
}

/// All that the hand is told. The only way to it.
#[derive(Clone, Default)]
pub struct Orders {
    /// How far each string is to be wound in (0 open, 1 closed), and how hard it may pull (N).
    strings: BTreeMap<String, (f64, f64)>,
    /// The strings that are to pull just so hard, however far they must be drawn out past where the joints stop.
    pulled: BTreeSet<String>,
    /// The angle each motor holds its joint at.
    motors: BTreeMap<String, f64>,
    /// Where the bodies that are carried from outside go: where to, how turned, how fast (m/s and rad/s).
    going: BTreeMap<BodyId, (Vec3, Quat, f64, f64)>,
}

impl System for Hand {
    fn update(&mut self, state: &mut State, dt: f64) {
        let State { world, parts, orders, arm, .. } = state;
        for Part { model, .. } in parts {
            for string in &mut model.tendons {
                if let Some(&(share, newtons)) = orders.strings.get(&string.name) {
                    string.tendon.max_force = newtons.clamp(0.0, string.strongest) * self.motors.as_ref().map_or(1.0, Motors::pulls);
                    string.tendon.set_close(share, string.full_travel);
                    if orders.pulled.contains(&string.name) {
                        string.tendon.goal += string.tendon.max_force / string.tendon.stiffness;
                    }
                }
            }
            for (motor, &radians) in &orders.motors {
                model.set_servo_target(motor, radians + self.motors.as_ref().map_or(0.0, |real| real.misses(motor)));
            }
            // On an arm all the motors get their turn at once, there.
            if arm.is_none() {
                model.apply_controls(world, dt);
            }
        }
        for (&body, &(to, turn, m_s, rad_s)) in &orders.going {
            move_body(world, body, to, turn, m_s, rad_s, dt);
        }
    }

    fn version(&self) -> Version {
        self.version.clone()
    }
}

impl Orders {
    pub fn wind(&mut self, parts: &[Part], string: &str, share: f64, newtons: f64) -> Result<(), String> {
        let has = |m: &ModelInstance| m.tendons.iter().any(|s| s.name == string);
        known(parts, has, "string", string)?;
        self.strings.insert(string.into(), (share.clamp(0.0, 1.0), newtons.max(0.0)));
        self.pulled.remove(string);
        Ok(())
    }

    /// Wound in only, a string pulls no harder than its stretch lets it (some 40 N at the joints' stops). This is all its motor gives.
    pub fn pull(&mut self, parts: &[Part], string: &str, newtons: f64) -> Result<(), String> {
        self.wind(parts, string, if newtons > 0.0 { 1.0 } else { 0.0 }, newtons)?;
        if newtons > 0.0 {
            self.pulled.insert(string.into());
        }
        Ok(())
    }

    pub fn turn(&mut self, parts: &[Part], motor: &str, radians: f64) -> Result<(), String> {
        let has = |m: &ModelInstance| m.servos.iter().any(|s| s.name == motor);
        known(parts, has, "motor", motor)?;
        if let Some(led) = parts.iter().find_map(|part| led_by(&part.model, motor)) {
            return Err(format!("'{motor}' cannot be turned by itself: in this hand it follows '{led}'"));
        }
        self.motors.insert(motor.into(), radians);
        Ok(())
    }

    pub fn go(&mut self, body: BodyId, to: Vec3, turn: Quat, m_s: f64, rad_s: f64) {
        self.going.insert(body, (to, turn, m_s, rad_s));
    }

    /// What a string was told: how far, and how hard.
    pub fn string(&self, name: &str) -> (f64, f64) {
        self.strings.get(name).copied().unwrap_or_default()
    }

    pub fn motor(&self, name: &str) -> f64 {
        self.motors.get(name).copied().unwrap_or_default()
    }
}

/// The joint that a motor follows, if it is built to follow one.
fn led_by<'m>(model: &'m ModelInstance, motor: &str) -> Option<&'m str> {
    let coupling = model.couplings.iter().find(|c| c.name == motor)?;
    let nth = model.joint_ids.iter().position(|id| *id == coupling.driver)?;
    model.joint_names.get(nth).map(String::as_str)
}

fn known(parts: &[Part], has: impl Fn(&ModelInstance) -> bool, kind: &str, name: &str) -> Result<(), String> {
    if parts.iter().any(|part| has(&part.model)) { Ok(()) } else { Err(format!("there is no {kind} '{name}'")) }
}

/// One step on the way, never faster than asked.
fn move_body(world: &mut World, id: usize, to: Vec3, turn: Quat, m_s: f64, rad_s: f64, dt: f64) {
    let is = world.body_state(id);
    let way = to - is.pos;
    let vel = way * (1.0 / dt).min(m_s / way.len().max(1e-12));

    let mut left = turn.mul(is.quat.conj()).normalized();
    if left.w < 0.0 {
        left = Quat { w: -left.w, x: -left.x, y: -left.y, z: -left.z };
    }
    let axis = Vec3::new(left.x, left.y, left.z);
    let angle = 2.0 * axis.len().atan2(left.w);
    let omega = axis.normalized_or(Vec3::Z) * (angle / dt).min(rad_s);

    let body = &mut world.bodies[id];
    body.vel = vel;
    body.omega = omega;
    body.pos = is.pos + vel * dt;
    body.quat = Quat::from_axis_angle(omega.normalized_or(Vec3::Z), omega.len() * dt).mul(is.quat).normalized();
    body.rot = body.quat.to_mat3();
}
