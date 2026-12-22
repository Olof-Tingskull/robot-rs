//! Reusable geometric & physical grasp auditor (`GraspAudit`).
//!
//! End-state checks like `lift > 70 mm && tilt < 15°` silently pass grasps where:
//! - the **back/fingernail** of the thumb presses the object (`pad_dot < 0`)
//! - links **pass straight through the palm** (hidden by collision bitmasks)
//! - the hand **shoves the object sideways** across the table before lifting
//! - articulated joints **drift apart** under high load
//!
//! Call `GraspAudit::sample(...)` every ~20–40 ms during a grasp run and assert
//! `audit.passed_strict(...)` so broken geometry fails immediately.

use sim_rs::body::{BodyId, Shape};
use crate::bridge::Hand;
use math::{Quat, Real, Vec3};
use sim_rs::world::World;

#[derive(Clone, Debug)]
pub struct GraspAudit {
    pub obj_start: Vec3,
    pub max_shove_m: Real,
    pub max_self_pen_m: Real,
    pub worst_self_pair: String,
    pub max_joint_gap_m: Real,
    pub min_thumb_pad_dot: Real,
    pub thumb_contacts: usize,
    pub min_finger_pad_dot: Real,
    pub finger_contacts: usize,
    pub carry_ref_local: Option<Vec3>,
    pub max_carry_slip_m: Real,
    pub max_carry_tilt_deg: Real,
    pub dropped_in_carry: bool,
    pub pre_open_end_s: Real,
    pub close_start_s: Real,
}

impl GraspAudit {
    pub fn new(world: &World, target: BodyId, pre_open_end_s: Real, close_start_s: Real) -> Self {
        Self {
            obj_start: world.bodies[target].pos,
            max_shove_m: 0.0,
            max_self_pen_m: 0.0,
            worst_self_pair: String::new(),
            max_joint_gap_m: 0.0,
            min_thumb_pad_dot: 1.0,
            thumb_contacts: 0,
            min_finger_pad_dot: 1.0,
            finger_contacts: 0,
            carry_ref_local: None,
            max_carry_slip_m: 0.0,
            max_carry_tilt_deg: 0.0,
            dropped_in_carry: false,
            pre_open_end_s,
            close_start_s,
        }
    }

    /// Tracks in-hand translation slip and object tilt during `Lift / Carry / Lower`.
    pub fn sample_carry(
        &mut self,
        world: &World,
        hand: &Hand,
        target: BodyId,
        tilt_deg: Option<Real>,
        min_lift_m: Real,
    ) {
        let palm = &world.bodies[hand.palm];
        let obj = &world.bodies[target];
        let rel_local = palm.rot.mul_transpose_vec(obj.pos - palm.pos);
        if let Some(ref_pos) = self.carry_ref_local {
            let slip = (rel_local - ref_pos).len();
            self.max_carry_slip_m = self.max_carry_slip_m.max(slip);
            if slip > 0.045 && (obj.pos.z - self.obj_start.z) < min_lift_m * 0.4 {
                self.dropped_in_carry = true;
            }
        } else {
            self.carry_ref_local = Some(rel_local);
        }
        if let Some(deg) = tilt_deg {
            self.max_carry_tilt_deg = self.max_carry_tilt_deg.max(deg);
        }
    }

    /// Samples self-penetration, joint gaps, object shove, and active pad face normals.
    pub fn sample(&mut self, world: &World, hand: &Hand, target: BodyId, dt: Real) {
        let t = world.time;

        // 1. Horizontal object shove before lift.
        if t < self.close_start_s + 0.9 {
            let dp = world.bodies[target].pos - self.obj_start;
            let dxy = (dp.x * dp.x + dp.y * dp.y).sqrt();
            self.max_shove_m = self.max_shove_m.max(dxy);
        }

        // 2. Joint anchor-to-anchor separation across every joint in the hand.
        for (idx, &jid) in hand.joints().iter().enumerate() {
            let j = &world.joints[jid];
            let ba = &world.bodies[j.a];
            let bb = &world.bodies[j.b];
            let pa = ba.pos + ba.rot.mul_vec(j.local_anchor_a);
            let pb = bb.pos + bb.rot.mul_vec(j.local_anchor_b);
            let g = (pb - pa).len();
            if g > self.max_joint_gap_m {
                self.max_joint_gap_m = g;
                if g > 0.002 {
                    self.worst_self_pair = format!(
                        "{}({:.2}mm@{:.2}s)",
                        hand.model.joint_names[idx],
                        g * 1000.0,
                        t
                    );
                }
            }
        }

        // 3. Hand self-penetration (palm vs distal thumb & finger segments) after pre-open.
        //    (`thumb_1` root sits inside the palm box by `hand.xml` design and is excluded.)
        if t >= self.pre_open_end_s {
            let palm = hand.palm;
            if let Shape::Box { half: ph } = world.bodies[palm].shape {
                let p_pos = world.bodies[palm].pos;
                let p_q = world.bodies[palm].quat;
                for name in &[
                    "thumb_2", "thumb_3", "index_2", "index_3", "middle_2", "middle_3",
                    "ring_2", "ring_3", "little_2", "little_3",
                ] {
                    if let Some(id) = hand.model.body(name) {
                        if let Shape::Box { half: bh } = world.bodies[id].shape {
                            let pen = obb_overlap(
                                p_pos,
                                p_q,
                                ph,
                                world.bodies[id].pos,
                                world.bodies[id].quat,
                                bh,
                            );
                            if pen > self.max_self_pen_m {
                                self.max_self_pen_m = pen;
                                self.worst_self_pair = format!("palm-{name}");
                            }
                        }
                    }
                }
            }
        }

        // 4. Inside-pad normal alignment (`local +X`) for every actively pressing slab.
        if t >= self.close_start_s + 0.5 && dt > 0.0 {
            let obj_pos = world.bodies[target].pos;
            for name in &["thumb_1", "thumb_2", "thumb_3"] {
                if let Some(id) = hand.model.body(name) {
                    if body_pressing(world, target, id, dt, 0.2) {
                        let d = world.bodies[id]
                            .quat
                            .rotate(Vec3::X)
                            .dot((obj_pos - world.bodies[id].pos).normalized_or(Vec3::X));
                        self.min_thumb_pad_dot = self.min_thumb_pad_dot.min(d);
                        self.thumb_contacts += 1;
                    }
                }
            }
            for name in &[
                "index_1", "index_2", "index_3", "middle_1", "middle_2", "middle_3",
                "ring_1", "ring_2", "ring_3", "little_1", "little_2", "little_3",
            ] {
                if let Some(id) = hand.model.body(name) {
                    if body_pressing(world, target, id, dt, 0.2) {
                        let d = world.bodies[id]
                            .quat
                            .rotate(Vec3::X)
                            .dot((obj_pos - world.bodies[id].pos).normalized_or(Vec3::X));
                        self.min_finger_pad_dot = self.min_finger_pad_dot.min(d);
                        self.finger_contacts += 1;
                    }
                }
            }
        }
    }

    /// Evaluates strict physical quality and returns `(passed, concise_summary)`.
    pub fn evaluate(
        &self,
        lifted_mm: Real,
        tilt_deg: Real,
        min_lift_mm: Real,
        max_tilt_deg: Real,
        max_shove_mm: Real,
        min_thumb_dot: Real,
    ) -> (bool, String) {
        let shove_mm = self.max_shove_m * 1000.0;
        let pen_mm = self.max_self_pen_m * 1000.0;
        let gap_mm = self.max_joint_gap_m * 1000.0;
        let ok = lifted_mm >= min_lift_mm
            && tilt_deg <= max_tilt_deg
            && shove_mm <= max_shove_mm
            && pen_mm <= 1.0
            && gap_mm <= 2.0
            && self.thumb_contacts > 0
            && self.finger_contacts > 0
            && self.min_thumb_pad_dot >= min_thumb_dot
            && self.min_finger_pad_dot >= 0.45;
        let msg = format!(
            "lift {lifted_mm:.0}mm, tilt {tilt_deg:.1}°, shove {shove_mm:.1}mm, self-pen {pen_mm:.1}mm, gap {gap_mm:.2}mm ({}), pad {:+.2}/{:+.2}",
            self.worst_self_pair, self.min_thumb_pad_dot, self.min_finger_pad_dot
        );
        (ok, msg)
    }
}

fn body_pressing(world: &World, target: BodyId, part: BodyId, dt: Real, min_n: Real) -> bool {
    let inv_dt = 1.0 / dt;
    world.solver.constraints.iter().any(|c| {
        ((c.a == target && c.b == part) || (c.b == target && c.a == part)) && c.jn * inv_dt > min_n
    })
}

/// Exact 15-axis SAT overlap depth between two oriented boxes (0.0 when separated).
pub fn obb_overlap(p_a: Vec3, q_a: Quat, h_a: Vec3, p_b: Vec3, q_b: Quat, h_b: Vec3) -> Real {
    let ax_a = [q_a.rotate(Vec3::X), q_a.rotate(Vec3::Y), q_a.rotate(Vec3::Z)];
    let ax_b = [q_b.rotate(Vec3::X), q_b.rotate(Vec3::Y), q_b.rotate(Vec3::Z)];
    let d = p_b - p_a;
    let mut min_pen = Real::INFINITY;
    let mut test_axis = |ax: Vec3| -> bool {
        let len = ax.len();
        if len < 1e-5 {
            return true;
        }
        let a = ax * (1.0 / len);
        let ra = h_a.x * ax_a[0].dot(a).abs()
            + h_a.y * ax_a[1].dot(a).abs()
            + h_a.z * ax_a[2].dot(a).abs();
        let rb = h_b.x * ax_b[0].dot(a).abs()
            + h_b.y * ax_b[1].dot(a).abs()
            + h_b.z * ax_b[2].dot(a).abs();
        let pen = (ra + rb) - d.dot(a).abs();
        if pen <= 0.0 {
            return false;
        }
        min_pen = min_pen.min(pen);
        true
    };
    for &a in &ax_a {
        if !test_axis(a) {
            return 0.0;
        }
    }
    for &b in &ax_b {
        if !test_axis(b) {
            return 0.0;
        }
    }
    for &a in &ax_a {
        for &b in &ax_b {
            if !test_axis(a.cross(b)) {
                return 0.0;
            }
        }
    }
    min_pen
}
