//! The interface to a running simulation: what the outside may do to it, and what it may read.
//!
//! | Do | |
//! |---|---|
//! | [`World::set_joint_effort`] | turn a hinge or push a slide with a motor |
//! | [`World::push_body`] | push a body at a point |
//! | [`World::step`] | let time pass |
//!
//! | Read | |
//! |---|---|
//! | [`World::joint_state`] | where a joint is, how fast it moves, its motor's effort |
//! | [`World::body_state`] | where a body is, how it is turned, how fast it moves |
//! | [`World::contacts_on`] | everything that presses on a body, where and how hard |
//!
//! A model read from TOML (a hand, a door) has its motors by name on top of this:
//! `ModelInstance::set_tendon_close`, `set_servo_target`, `apply_controls`, `move_body_pose`, `read_sensors`.

use crate::body::{BodyId, Shape};
use crate::joint::JointId;
use crate::math::{Mat3, Quat, Real, Vec3};
use crate::world::World;

/// Where a body is and how it moves (world frame).
#[derive(Clone, Copy, Debug)]
pub struct BodyState {
    pub pos: Vec3,
    pub quat: Quat,
    /// The same turn as `quat`, as a matrix.
    pub rot: Mat3,
    /// Velocity (m/s).
    pub vel: Vec3,
    /// Turning speed (rad/s).
    pub omega: Vec3,
}

/// Where a joint is and how it moves: rad and N·m for a hinge, m and N for a slide.
#[derive(Clone, Copy, Debug)]
pub struct JointState {
    pub position: Real,
    pub velocity: Real,
    pub effort: Real,
}

/// One point where something presses on a body, during the last step (world frame).
#[derive(Clone, Copy, Debug)]
pub struct Contact {
    /// The body that presses.
    pub other: BodyId,
    pub point: Vec3,
    /// The direction it presses in, into the body asked about.
    pub normal: Vec3,
    /// How hard it presses along `normal` (N).
    pub normal_n: Real,
    /// The friction force on the body asked about (N).
    pub friction_f: Vec3,
    /// The friction coefficient between the two.
    pub friction: Real,
}

impl Contact {
    /// The whole force on the body asked about (N).
    pub fn force(&self) -> Vec3 {
        self.normal * self.normal_n + self.friction_f
    }
}

impl World {
    /// A motor's effort on a joint (N·m on a hinge, N on a slide). It stays until it is set again.
    ///
    /// The joints of a model with motors of its own are set afresh by `ModelInstance::apply_controls`: call this after it.
    pub fn set_joint_effort(&mut self, joint: JointId, effort: Real) {
        self.joints[joint].motor_effort = effort;
    }

    /// Pushes a body with `force` (N) at `point`, for the next step only.
    pub fn push_body(&mut self, body: BodyId, force: Vec3, point: Vec3) {
        self.bodies[body].apply_force_at_point(force, point);
    }

    pub fn joint_state(&self, joint: JointId) -> JointState {
        let j = &self.joints[joint];
        JointState { position: j.position, velocity: j.velocity, effort: j.motor_effort }
    }

    pub fn body_state(&self, body: BodyId) -> BodyState {
        let b = &self.bodies[body];
        BodyState { pos: b.pos, quat: b.quat, rot: b.rot, vel: b.vel, omega: b.omega }
    }

    pub fn shape(&self, body: BodyId) -> Shape {
        self.bodies[body].shape
    }

    /// Everything that touched `body` during the last step, which was `dt` long.
    pub fn contacts_on(&self, body: BodyId, dt: Real) -> impl Iterator<Item = Contact> + '_ {
        let inv_dt = 1.0 / dt;
        self.solver.constraints.iter().filter_map(move |c| {
            // The solver's normal points from its body `a` to its body `b`.
            let (other, sign, point) = if c.a == body {
                (c.b, -1.0, self.bodies[c.a].pos + c.ra)
            } else if c.b == body {
                (c.a, 1.0, self.bodies[c.b].pos + c.rb)
            } else {
                return None;
            };
            Some(Contact {
                other,
                point,
                normal: c.normal * sign,
                normal_n: c.jn * inv_dt,
                friction_f: (c.t1 * c.jt1 + c.t2 * c.jt2) * inv_dt * sign,
                friction: c.friction,
            })
        })
    }
}
