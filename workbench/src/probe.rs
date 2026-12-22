//! Contact-first physics probe & static lift predictor for AI/MCP-driven grasping.
//!
//! Instead of blindly running a full 6-second simulation when a grip is clearly misaligned,
//! [`predict_lift`] checks directly from the live solver contact forces whether the current
//! grasp can physically support the object's weight without slipping or tipping — and emits
//! concrete, actionable advice for the next iteration.

use serde::Serialize;

use sim_rs::body::BodyId;
use robot::Feel;
use crate::bridge::Hand;
use math::{Real, Vec3};
use sim_rs::world::World;

/// Analytical physics prediction: *"If I tried to lift RIGHT NOW, would it hold?"*
#[derive(Clone, Debug, Serialize)]
pub struct LiftPrediction {
    pub would_lift: bool,
    /// Object weight (N).
    pub weight_n: f64,
    /// Maximum vertical lifting force available from friction + upward normal components (N).
    pub lift_capacity_n: f64,
    /// `lift_capacity_n / weight_n` (`>= 1.5` = safe, `< 1.0` = guaranteed slip).
    pub safety_factor: f64,
    /// Active thumb vs finger normal forces (N).
    pub thumb_n: f64,
    pub finger_n: f64,
    pub palm_n: f64,
    /// Opposing squeeze balance (`0..1`).
    pub balance: f64,
    /// Worst contact friction utilization (`1.0` = slipping).
    pub slip_ratio: f64,
    /// Net horizontal shove on the object (N).
    pub net_xy_n: f64,
    /// Net torque around the object's center of mass (N·m).
    pub net_torque_nm: f64,
    /// Object horizontal displacement from start during the probe (mm).
    pub shove_mm: f64,
    /// Thumb & finger inside-pad alignment (`+1.0` = flat inside face, `< 0` = side/back).
    pub thumb_pad_dot: f64,
    pub finger_pad_dot: f64,
    /// Concrete suggestions for the AI/script to adjust on the next iteration.
    pub advice: Vec<String>,
}

/// Evaluates whether the live contact state can statically lift `target` against gravity.
pub fn predict_lift(
    world: &World,
    hand: &Hand,
    target: BodyId,
    feel: &Feel,
    start_pos: Vec3,
    dt: Real,
    gravity_m_s2: Real,
) -> LiftPrediction {
    let obj = &world.bodies[target];
    let weight_n = obj.mass() * gravity_m_s2;
    let inv_dt = if dt > 0.0 { 1.0 / dt } else { 0.0 };

    let mut lift_capacity_n = 0.0_f64;
    let mut thumb_dot_min = 1.0_f64;
    let mut finger_dot_min = 1.0_f64;
    let mut thumb_hits = 0usize;
    let mut finger_hits = 0usize;

    let thumb_ids = [
        hand.model.body("thumb_1").unwrap_or(usize::MAX),
        hand.model.body("thumb_2").unwrap_or(usize::MAX),
        hand.model.body("thumb_3").unwrap_or(usize::MAX),
    ];
    let finger_names = [
        "index_1", "index_2", "index_3", "middle_1", "middle_2", "middle_3",
        "ring_1", "ring_2", "ring_3", "little_1", "little_2", "little_3",
    ];
    let finger_ids: Vec<BodyId> = finger_names
        .iter()
        .filter_map(|n| hand.model.body(n))
        .collect();
    let hand_bodies: Vec<BodyId> = hand.bodies().to_vec();

    for c in &world.solver.constraints {
        let (other, sign_on_obj) = if c.a == target {
            (c.b, -1.0)
        } else if c.b == target {
            (c.a, 1.0)
        } else {
            continue;
        };
        if !hand_bodies.contains(&other) {
            continue;
        }
        let fn_mag = c.jn * inv_dt;
        if fn_mag <= 0.02 {
            continue;
        }
        // Normal force on object adds `nz * fn` directly (negative `nz` actively wedges the
        // object DOWN out of the hand!); tangential friction adds up to `mu * fn * sqrt(1 - nz^2)`.
        let n_on_obj = c.normal * sign_on_obj;
        let nz = n_on_obj.z;
        let horiz = (1.0 - nz * nz).max(0.0).sqrt();
        lift_capacity_n += nz * fn_mag + c.friction * fn_mag * horiz;

        let d = world.bodies[other]
            .quat
            .rotate(Vec3::X)
            .dot((obj.pos - world.bodies[other].pos).normalized_or(Vec3::X));
        if thumb_ids.contains(&other) {
            thumb_dot_min = thumb_dot_min.min(d);
            thumb_hits += 1;
        } else if finger_ids.contains(&other) {
            finger_dot_min = finger_dot_min.min(d);
            finger_hits += 1;
        }
    }

    let f_sum = feel.finger_sum();
    let safety_factor = if weight_n > 1e-6 {
        lift_capacity_n / weight_n
    } else {
        99.0
    };
    let net_f_world = world.bodies[hand.palm].rot.mul_vec(feel.net_force);
    let net_xy_n = net_f_world.x.hypot(net_f_world.y);
    let net_torque_nm = feel.net_torque.len();
    let dp = obj.pos - start_pos;
    let shove_mm = dp.x.hypot(dp.y) * 1000.0;

    let mut advice = Vec::new();
    if thumb_hits == 0 {
        advice.push("no thumb contact — lower thumb_min_lift_deg or move object closer to thumb".into());
    }
    if finger_hits == 0 {
        advice.push("no finger contact — curl fingertips more (above_tip_close) or shift object toward fingers".into());
    }
    if thumb_hits > 0 && thumb_dot_min < 0.35 {
        advice.push(format!("thumb pressing sideways/back (dot {thumb_dot_min:+.2}) — raise thumb_min_lift_deg or adjust pitch"));
    }
    if finger_hits > 0 && finger_dot_min < 0.35 {
        advice.push(format!("fingers pressing sideways/back (dot {finger_dot_min:+.2}) — reduce tip curl or lower wrist_z"));
    }
    if shove_mm > 15.0 {
        advice.push(format!("object shoved {shove_mm:.1} mm during probe — widen approach opening or shift obj_offset_x"));
    }
    if thumb_hits > 0 && finger_hits > 0 && feel.balance < 0.45 {
        let light = if feel.thumb_n < f_sum { "thumb" } else { "fingers" };
        advice.push(format!("imbalanced squeeze ({:.0}%) — {light} is pressing much lighter", feel.balance * 100.0));
    }
    if thumb_hits > 0 && finger_hits > 0 && safety_factor < 1.5 {
        advice.push(format!("lift margin low ({safety_factor:.2}x) — increase squeeze_scale or friction contact area"));
    }
    if net_torque_nm > 0.04 {
        advice.push(format!("high torque ({net_torque_nm:.3} N·m) — center contacts vertically near COM"));
    }

    let would_lift = thumb_hits > 0
        && finger_hits > 0
        && safety_factor >= 1.5
        && thumb_dot_min >= 0.25
        && finger_dot_min >= 0.25
        && shove_mm <= 20.0;

    LiftPrediction {
        would_lift,
        weight_n: (weight_n * 1000.0).round() * 0.001,
        lift_capacity_n: (lift_capacity_n * 100.0).round() * 0.01,
        safety_factor: (safety_factor * 100.0).round() * 0.01,
        thumb_n: (feel.thumb_n * 100.0).round() * 0.01,
        finger_n: (f_sum * 100.0).round() * 0.01,
        palm_n: (feel.palm_n * 100.0).round() * 0.01,
        balance: (feel.balance * 100.0).round() * 0.01,
        slip_ratio: (feel.slip_ratio * 100.0).round() * 0.01,
        net_xy_n: (net_xy_n * 100.0).round() * 0.01,
        net_torque_nm: (net_torque_nm * 10000.0).round() * 0.0001,
        shove_mm: (shove_mm * 10.0).round() * 0.1,
        thumb_pad_dot: (thumb_dot_min * 100.0).round() * 0.01,
        finger_pad_dot: (finger_dot_min * 100.0).round() * 0.01,
        advice,
    }
}
