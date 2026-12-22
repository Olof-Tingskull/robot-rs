//! Unilateral tension-only ropes, cables, and elastic tendon/bungee lines.
//!
//! Two modes share one compact representation:
//! - **Inextensible cable** (`elastic: None`): unilateral constraint `||p_b - p_a|| <= rest_length`,
//!   solved inside PGS with warm starting and split-impulse position stabilization (pulls only,
//!   goes completely slack when compressed, virtually zero stretch).
//! - **Elastic line / tendon** (`elastic: Some((k, c))`): tension-only spring-damper
//!   `F = max(0, k * (len - L) + c * v_rel)` — the exact building block for robot finger tendons.

use crate::body::{Body, BodyId};
use crate::math::{Real, Vec3};

/// Index into `World::cables`.
pub type CableId = usize;

/// Tension-only line connecting two local anchor points on two bodies.
#[derive(Clone, Copy, Debug)]
pub struct Cable {
    pub a: BodyId,
    pub b: BodyId,
    /// Anchor point in body `a`'s local frame.
    pub local_a: Vec3,
    /// Anchor point in body `b`'s local frame.
    pub local_b: Vec3,
    /// Unstretched maximum length (m).
    pub rest_length: Real,
    /// If `Some((stiffness_n_m, damping_ns_m))`, behaves as a tension-only elastic spring-damper;
    /// if `None`, behaves as an inextensible rope/cable constraint solved inside PGS.
    pub elastic: Option<(Real, Real)>,
    /// Internal fiber/joint damping (N·s/m) opposing relative velocity between connected anchors.
    /// Conserves linear momentum (equal & opposite forces) and kills unrealistic rope ringing.
    pub joint_damping: Real,
    /// Last solved tension force magnitude (N, always `>= 0`).
    pub tension: Real,
    /// Last solved world-space distance between anchors (m).
    pub current_length: Real,
    /// Cached impulse for warm-starting inextensible cables (always `<= 0` when pulling).
    pub cached_jn: Real,
}

impl Cable {
    /// Creates an inextensible rope/cable between two body anchors.
    pub fn inextensible(
        a: BodyId,
        local_a: Vec3,
        b: BodyId,
        local_b: Vec3,
        rest_length: Real,
    ) -> Self {
        assert!(rest_length >= 0.0);
        Self {
            a,
            b,
            local_a,
            local_b,
            rest_length,
            elastic: None,
            joint_damping: 0.0,
            tension: 0.0,
            current_length: rest_length,
            cached_jn: 0.0,
        }
    }

    /// Creates a tension-only elastic line/spring (e.g., bungee cord or finger tendon).
    pub fn elastic(
        a: BodyId,
        local_a: Vec3,
        b: BodyId,
        local_b: Vec3,
        rest_length: Real,
        stiffness: Real,
        damping: Real,
    ) -> Self {
        assert!(rest_length >= 0.0 && stiffness >= 0.0 && damping >= 0.0);
        Self {
            a,
            b,
            local_a,
            local_b,
            rest_length,
            elastic: Some((stiffness, damping)),
            joint_damping: 0.0,
            tension: 0.0,
            current_length: rest_length,
            cached_jn: 0.0,
        }
    }

    /// Current world-space anchor positions `(p_a, p_b)`.
    #[inline]
    pub fn world_anchors(&self, bodies: &[Body]) -> (Vec3, Vec3) {
        let ba = &bodies[self.a];
        let bb = &bodies[self.b];
        (
            ba.pos + ba.rot.mul_vec(self.local_a),
            bb.pos + bb.rot.mul_vec(self.local_b),
        )
    }
}
