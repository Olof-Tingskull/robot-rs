//! Articulated joints (`Hinge` / revolute and `Slide` / prismatic) with:
//! - hard unilateral end stops `[min, max]` (solved directly in PGS + split-impulse, zero soft sag!)
//! - passive return springs (`stiffness`, `spring_ref`) and viscous joint damping
//! - direct motor torque/force input (ready for PD servos and linear multi-joint tendons)
//! - warm-started constraint impulses for rock-solid doors, drawers, and robot fingers

use crate::body::{Body, BodyId};
use crate::math::{Quat, Real, Vec3};

/// Index into `World::joints`.
pub type JointId = usize;

/// Kind of 1-DOF articulated joint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointKind {
    /// Revolute hinge around `local_axis_a` (doors, robot fingers, elbows).
    Hinge,
    /// Prismatic rail along `local_axis_a` (drawers, linear actuators).
    Slide,
    /// Nothing moves: the two are held together as they were.
    Weld,
}

/// Joint connecting `body_a` (parent) and `body_b` (child).
#[derive(Clone, Copy, Debug)]
pub struct Joint {
    pub kind: JointKind,
    pub a: BodyId,
    pub b: BodyId,
    /// Pivot/rail anchor in body `a`'s local frame.
    pub local_anchor_a: Vec3,
    /// Pivot/rail anchor in body `b`'s local frame.
    pub local_anchor_b: Vec3,
    /// Joint axis in body `a`'s local frame (unit length).
    pub local_axis_a: Vec3,
    /// Joint axis in body `b`'s local frame (unit length).
    pub local_axis_b: Vec3,
    /// Reference vector perpendicular to `local_axis_a` (for hinge angle measurement).
    pub local_ref_a: Vec3,
    /// Reference vector perpendicular to `local_axis_b` (aligned with `local_ref_a` at q = 0).
    pub local_ref_b: Vec3,
    /// Relative target orientation `q_a^-1 * q_b` at q = 0 (used by `Slide` to lock rotation).
    pub rel_quat0: Quat,

    /// Hard unilateral end stops `(min, max)` — radians for `Hinge`, metres for `Slide`.
    pub limits: Option<(Real, Real)>,
    /// Return spring stiffness (N·m/rad or N/m).
    pub stiffness: Real,
    /// Return spring equilibrium angle/position.
    pub spring_ref: Real,
    /// Viscous damping (N·m·s/rad or N·s/m).
    pub damping: Real,
    /// Applied motor torque (N·m) or force (N) along the joint axis (`+` on B, `-` on A).
    pub motor_effort: Real,

    /// Whether directly connected bodies ignore collisions with each other.
    pub collide_connected: bool,

    /// Lets everything go, as if it were not there (a hand that holds nothing).
    pub off: bool,

    /// Latest measured joint position (rad for `Hinge`, m for `Slide`).
    pub position: Real,
    /// Latest measured joint velocity (rad/s or m/s).
    pub velocity: Real,

    // Warm-start impulse caches for the 5 equality constraints + 1 active limit.
    pub cache_lin: [Real; 3],
    pub cache_ang: [Real; 3],
    pub cache_limit: Real,
}

impl Joint {
    /// Creates a revolute **Hinge** joint from its current world anchor and unit world axis.
    /// The bodies' current relative pose defines `position = 0`.
    pub fn hinge(
        bodies: &[Body],
        a: BodyId,
        b: BodyId,
        world_anchor: Vec3,
        world_axis: Vec3,
        limits: Option<(Real, Real)>,
    ) -> Self {
        let ba = &bodies[a];
        let bb = &bodies[b];
        let axis = world_axis.normalized_or(Vec3::Z);
        let (ref_w, _) = axis.orthonormal_basis();
        Self {
            kind: JointKind::Hinge,
            a,
            b,
            local_anchor_a: ba.rot.mul_transpose_vec(world_anchor - ba.pos),
            local_anchor_b: bb.rot.mul_transpose_vec(world_anchor - bb.pos),
            local_axis_a: ba.rot.mul_transpose_vec(axis).normalized_or(Vec3::Z),
            local_axis_b: bb.rot.mul_transpose_vec(axis).normalized_or(Vec3::Z),
            local_ref_a: ba.rot.mul_transpose_vec(ref_w).normalized_or(Vec3::X),
            local_ref_b: bb.rot.mul_transpose_vec(ref_w).normalized_or(Vec3::X),
            rel_quat0: ba.quat.conj().mul(bb.quat).normalized(),
            limits,
            stiffness: 0.0,
            spring_ref: 0.0,
            damping: 0.0,
            motor_effort: 0.0,
            collide_connected: false,
            off: false,
            position: 0.0,
            velocity: 0.0,
            cache_lin: [0.0; 3],
            cache_ang: [0.0; 3],
            cache_limit: 0.0,
        }
    }

    /// Holds `b` to `a` as it is now, at a point.
    pub fn weld(bodies: &[Body], a: BodyId, b: BodyId, world_anchor: Vec3) -> Self {
        Self { kind: JointKind::Weld, ..Self::hinge(bodies, a, b, world_anchor, Vec3::Z, None) }
    }

    /// How hard it had to hold during the last step, which was `dt` long: the force (N) and the turning force (N·m).
    pub fn load(&self, dt: Real) -> (Real, Real) {
        let size = |j: [Real; 3]| Vec3::new(j[0], j[1], j[2]).len() / dt;
        (size(self.cache_lin), size(self.cache_ang))
    }

    /// The same with its way, as body `a` of a hinge or a weld feels it: which way it is pulled (N) and turned (N·m) by the other.
    pub fn pulls(&self, a: &Body, dt: Real) -> (Vec3, Vec3) {
        let of = |ways: [Vec3; 3], j: [Real; 3]| (ways[0] * j[0] + ways[1] * j[1] + ways[2] * j[2]) * (-1.0 / dt);
        let room = [Vec3::X, Vec3::Y, Vec3::Z];
        let (u, v) = a.rot.mul_vec(self.local_axis_a).normalized_or(Vec3::Z).orthonormal_basis();
        let turns = if self.kind == JointKind::Hinge { [u, v, Vec3::ZERO] } else { room };
        (of(room, self.cache_lin), of(turns, self.cache_ang))
    }

    /// Creates a prismatic **Slide** (rail/drawer) joint along `world_axis`.
    /// The bodies' current relative pose defines `position = 0`.
    pub fn slide(
        bodies: &[Body],
        a: BodyId,
        b: BodyId,
        world_anchor: Vec3,
        world_axis: Vec3,
        limits: Option<(Real, Real)>,
    ) -> Self {
        let ba = &bodies[a];
        let bb = &bodies[b];
        let axis = world_axis.normalized_or(Vec3::X);
        let (ref_w, _) = axis.orthonormal_basis();
        Self {
            kind: JointKind::Slide,
            a,
            b,
            local_anchor_a: ba.rot.mul_transpose_vec(world_anchor - ba.pos),
            local_anchor_b: bb.rot.mul_transpose_vec(world_anchor - bb.pos),
            local_axis_a: ba.rot.mul_transpose_vec(axis).normalized_or(Vec3::X),
            local_axis_b: bb.rot.mul_transpose_vec(axis).normalized_or(Vec3::X),
            local_ref_a: ba.rot.mul_transpose_vec(ref_w).normalized_or(Vec3::Y),
            local_ref_b: bb.rot.mul_transpose_vec(ref_w).normalized_or(Vec3::Y),
            rel_quat0: ba.quat.conj().mul(bb.quat).normalized(),
            limits,
            stiffness: 0.0,
            spring_ref: 0.0,
            damping: 0.0,
            motor_effort: 0.0,
            collide_connected: false,
            off: false,
            position: 0.0,
            velocity: 0.0,
            cache_lin: [0.0; 3],
            cache_ang: [0.0; 3],
            cache_limit: 0.0,
        }
    }

    /// Measures current joint `(position, velocity, world_axis)`.
    #[inline]
    pub fn measure(&self, bodies: &[Body]) -> (Real, Real, Vec3) {
        let ba = &bodies[self.a];
        let bb = &bodies[self.b];
        let axis = ba.rot.mul_vec(self.local_axis_a).normalized_or(Vec3::Z);
        match self.kind {
            JointKind::Hinge => {
                let ra = ba.rot.mul_vec(self.local_ref_a);
                let rb = bb.rot.mul_vec(self.local_ref_b);
                let rb_p = rb - axis * rb.dot(axis);
                let pos = axis.dot(ra.cross(rb_p)).atan2(ra.dot(rb_p));
                // Whole turns are counted: it is the angle nearest the one it had a moment ago.
                let pos = pos + core::f64::consts::TAU * ((self.position - pos) / core::f64::consts::TAU).round();
                let vel = (bb.omega - ba.omega).dot(axis);
                (pos, vel, axis)
            }
            JointKind::Slide => {
                let pa = ba.pos + ba.rot.mul_vec(self.local_anchor_a);
                let pb = bb.pos + bb.rot.mul_vec(self.local_anchor_b);
                let pos = (pb - pa).dot(axis);
                let va = ba.vel + ba.omega.cross(pa - ba.pos);
                let vb = bb.vel + bb.omega.cross(pb - bb.pos);
                let vel = (vb - va).dot(axis);
                (pos, vel, axis)
            }
            JointKind::Weld => (0.0, 0.0, axis),
        }
    }
}
