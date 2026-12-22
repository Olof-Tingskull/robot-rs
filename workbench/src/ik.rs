//! Contact-Target Inverse Kinematics (`IK`) for Hand 3 (`robot/config/hand3.toml`).
//!
//! Think in **contact points**, not joint angles:
//! - Given a desired pinch **width** (mm between thumb pad and finger pads) and **pad height**
//!   above the table (mm), [`solve_contact_ik`] searches the real Hand 3 FK for the hand pose
//!   `(pitch_deg, thumb_lift_deg, fingers_base, fingers_tips)` where:
//!   1. the thumb & finger tips are **at the exact target gap & same height** (`dz ≈ 0`)
//!   2. their **inside flat pads** face straight toward each other (`normal dot ≈ -1.0`)
//!   3. the open hand stays clear above the table (`wrist_z_m`).

use std::sync::OnceLock;

use serde::Serialize;

use sim_rs::body::Shape;
use robot::GraspPlan;
use crate::bridge::Hand;
use robot::HandCommand;
use math::{Quat, Real, Vec3};
use sim_rs::spec::ModelSpec;
use sim_rs::world::World;

#[derive(Clone, Copy, Debug)]
struct FkSample {
    pitch_deg: Real,
    th_sw_deg: Real,
    th_li_deg: Real,
    fb: Real,
    ft: Real,
    th_p: Vec3,
    th_n: Vec3,
    fg_p: Vec3,
    fg_n: Vec3,
    /// Lowest corner of `thumb_3` and `index_3` below wrist (`>= 0`).
    min_drop_m: Real,
}

fn box_lowest_z(pos: Vec3, q: Quat, half: Vec3) -> Real {
    let ax = q.rotate(Vec3::X).z.abs();
    let ay = q.rotate(Vec3::Y).z.abs();
    let az = q.rotate(Vec3::Z).z.abs();
    pos.z - (ax * half.x + ay * half.y + az * half.z)
}

fn eval_fk_full(
    spec: &ModelSpec,
    pitch_deg: Real,
    th_sw_deg: Real,
    th_li_deg: Real,
    fb: Real,
    ft: Real,
) -> FkSample {
    let mut w = World::new(Vec3::ZERO);
    let q = Quat::from_axis_angle(Vec3::Y, pitch_deg.to_radians());
    let mut hand = Hand::from_spec(&mut w, spec, Vec3::ZERO, q, 0.0).unwrap();
    for _ in 0..180 {
        hand.apply_command(
            &mut w,
            HandCommand {
                close: [fb, ft, 0.0],
                spread_rad: 0.0,
                thumb_swing_rad: th_sw_deg.to_radians(),
                thumb_root_rad: th_li_deg.to_radians(),
            },
            0.002,
        );
        w.step(0.002);
    }
    let th3 = hand.model.body("thumb_3").unwrap();
    let idx3 = hand.model.body("index_3").unwrap();
    let th_b = &w.bodies[th3];
    let fg_b = &w.bodies[idx3];
    let th_tip = th_b.pos + th_b.quat.rotate(Vec3::new(0.0, 0.0, -0.012));
    let th_n = th_b.quat.rotate(Vec3::X);
    let fg_tip = fg_b.pos + fg_b.quat.rotate(Vec3::new(0.0, 0.0, -0.012));
    let fg_n = fg_b.quat.rotate(Vec3::X);
    let th_low = match th_b.shape {
        Shape::Box { half } => box_lowest_z(th_b.pos, th_b.quat, half),
        _ => th_b.pos.z,
    };
    let fg_low = match fg_b.shape {
        Shape::Box { half } => box_lowest_z(fg_b.pos, fg_b.quat, half),
        _ => fg_b.pos.z,
    };
    let min_drop_m = (-th_low).max(-fg_low).max(0.0);
    FkSample {
        pitch_deg,
        th_sw_deg,
        th_li_deg,
        fb,
        ft,
        th_p: th_tip,
        th_n,
        fg_p: fg_tip,
        fg_n,
        min_drop_m,
    }
}

fn fk_table(spec: &ModelSpec) -> &'static [FkSample] {
    static CACHE: OnceLock<Vec<FkSample>> = OnceLock::new();
    CACHE.get_or_init(|| {
        let pitches = [86.0, 92.0, 98.0, 104.0];
        let swings = [5.0, 20.0];
        let lifts = [74.0, 82.0, 90.0];
        let bases = [0.32, 0.44, 0.56, 0.68, 0.80];
        let tips = [0.00, 0.14, 0.28, 0.40];
        let mut out = Vec::with_capacity(pitches.len() * swings.len() * lifts.len() * bases.len() * tips.len());
        for &pitch in &pitches {
            for &sw in &swings {
                for &li in &lifts {
                    for &fb in &bases {
                        for &ft in &tips {
                            out.push(eval_fk_full(spec, pitch, sw, li, fb, ft));
                        }
                    }
                }
            }
        }
        out
    })
}

/// Applies COM-centered Contact-Target IK directly onto an `Above` [`GraspPlan`]:
/// aims `thumb_3` and fingertips **level with each other** (`|dz| -> 0`), **face-to-face**
/// (`dot -> -1`), centered on the object's `COM`, with guaranteed table clearance.
pub fn apply_ik_to_above_plan(spec: &ModelSpec, obj_width_m: Real, obj_height_m: Real, plan: &mut GraspPlan) {
    let target_z_m = (obj_height_m * 0.5).clamp(0.010, 0.048);
    let mut best_cost = Real::INFINITY;
    let mut best: Option<&FkSample> = None;
    for s in fk_table(spec) {
        let gap_x = (s.th_p.x - s.fg_p.x) - 0.010;
        if gap_x < 0.005 {
            continue;
        }
        if s.th_n.x > -0.35 || s.fg_n.x < 0.35 {
            continue;
        }
        let dz = (s.th_p.z - s.fg_p.z).abs();
        let opp = s.th_n.dot(s.fg_n);
        let cost = (gap_x - obj_width_m).abs() * 140.0
            + dz * 120.0
            + (opp + 1.0) * 1.1
            + s.th_p.y.abs() * 8.0;
        if cost < best_cost {
            best_cost = cost;
            best = Some(s);
        }
    }
    let Some(s) = best else { return };
    let mid_x = (s.th_p.x + s.fg_p.x) * 0.5;
    let mid_z_rel = (s.th_p.z + s.fg_p.z) * 0.5;
    // Guaranteed clearance under BOTH thumb_3 and fingertips (+3 mm margin above table),
    // and clear the top of tall objects cleanly.
    let min_table_wz = (s.min_drop_m + 0.004).max(obj_height_m + 0.018);
    let wrist_z = (target_z_m - mid_z_rel).max(min_table_wz);
    let dz_w = wrist_z - plan.wrist_grasp.z;
    plan.wrist_grasp.z = wrist_z;
    plan.wrist_start.z += dz_w;
    plan.wrist_quat = Quat::from_axis_angle(Vec3::Y, s.pitch_deg.to_radians());
    plan.obj_pos.x = mid_x;
    plan.obj_pos.y = if obj_width_m >= 0.060 { 0.0 } else { s.th_p.y };
    plan.thumb_swing_rad = s.th_sw_deg.to_radians();
    plan.thumb_start_rad = s.th_li_deg.max(82.0).to_radians();
    plan.thumb_min_rad = s.th_li_deg.min(68.0).to_radians();
    // Descend open enough to clear the object sides without landing on top.
    let open_delta = if obj_width_m >= 0.060 { 0.16 } else { 0.12 };
    plan.above_base_close = (s.fb - open_delta).clamp(0.08, 0.56);
    plan.above_tip_close = s.ft;
}

/// Solved Hand 3 pose that places thumb & fingertips on opposing contact targets.
#[derive(Clone, Debug, Serialize)]
pub struct IkSolution {
    pub target_gap_mm: f64,
    pub target_contact_z_mm: f64,
    pub achieved_gap_mm: f64,
    pub gap_err_mm: f64,
    /// Vertical height difference between thumb tip and fingertip (0 = perfectly level!).
    pub height_mismatch_mm: f64,
    /// `-1.0` = pads face directly opposite each other (ideal pinch!).
    pub pad_opposition_dot: f64,
    // Ready-to-use `sim_tool run` parameters:
    pub pitch_deg: f64,
    pub wrist_z_m: f64,
    pub obj_offset_x_m: f64,
    pub obj_offset_y_m: f64,
    pub thumb_swing_deg: f64,
    pub thumb_lift_deg: f64,
    pub fingers_base: f64,
    pub fingers_tips: f64,
    pub thumb_tip_world: [f64; 3],
    pub finger_tip_world: [f64; 3],
    pub cli_flags: String,
}

/// Evaluates real Hand 3 FK for one `(pitch, th_sw, th_li, fb, ft)` candidate (wrist at origin).
fn eval_fk(
    spec: &ModelSpec,
    pitch_deg: Real,
    th_sw_deg: Real,
    th_li_deg: Real,
    fb: Real,
    ft: Real,
) -> (Vec3, Vec3, Vec3, Vec3) {
    let mut w = World::new(Vec3::ZERO);
    let q = Quat::from_axis_angle(Vec3::Y, pitch_deg.to_radians());
    let mut hand = Hand::from_spec(&mut w, spec, Vec3::ZERO, q, 0.0).unwrap();
    for _ in 0..500 {
        hand.apply_command(
            &mut w,
            HandCommand {
                close: [fb, ft, 0.0],
                spread_rad: 0.0,
                thumb_swing_rad: th_sw_deg.to_radians(),
                thumb_root_rad: th_li_deg.to_radians(),
            },
            0.001,
        );
        w.step(0.001);
    }
    let th3 = hand.model.body("thumb_3").unwrap();
    let idx3 = hand.model.body("index_3").unwrap();
    let th_tip = w.bodies[th3].pos + w.bodies[th3].quat.rotate(Vec3::new(0.0, 0.0, -0.012));
    let th_n = w.bodies[th3].quat.rotate(Vec3::X);
    let fg_tip = w.bodies[idx3].pos + w.bodies[idx3].quat.rotate(Vec3::new(0.0, 0.0, -0.012));
    let fg_n = w.bodies[idx3].quat.rotate(Vec3::X);
    (th_tip, th_n, fg_tip, fg_n)
}

/// Solves Contact-Target IK for an `above` opposing pinch of `target_gap_mm` at `target_contact_z_mm`.
pub fn solve_contact_ik(
    spec: &ModelSpec,
    target_gap_mm: Real,
    target_contact_z_mm: Real,
) -> IkSolution {
    let target_gap_m = target_gap_mm * 0.001;
    let th_sw_deg = 5.0;
    let mut best_cost = Real::INFINITY;
    let mut best = (104.0, 88.0, 0.70, 0.20, Vec3::ZERO, Vec3::ZERO, Vec3::X, -Vec3::X);

    // Search cleanly over real Hand 3 FK space (runs fast in release mode!).
    let pitches = [90.0, 96.0, 102.0, 108.0];
    let lifts = [90.0, 82.0, 74.0];
    let bases = [0.40, 0.55, 0.70, 0.85];
    let tips = [0.00, 0.14, 0.28, 0.42];

    for &pitch in &pitches {
        for &li in &lifts {
            for &fb in &bases {
                for &ft in &tips {
                    let (th_p, th_n, fg_p, fg_n) = eval_fk(spec, pitch, th_sw_deg, li, fb, ft);
                    // Desired: thumb right of fingers along X (`th_p.x > fg_p.x`), same height, opposing normals.
                    let gap_x = (th_p.x - fg_p.x) - 0.010; // subtract both slab half-thicknesses
                    if gap_x < 0.0 {
                        continue;
                    }
                    let dz = (th_p.z - fg_p.z).abs();
                    let opp = th_n.dot(fg_n); // -1.0 is perfect face-to-face
                    // Reject inverted / fingernail orientations!
                    if th_n.x > -0.2 || fg_n.x < 0.2 {
                        continue;
                    }
                    let cost = (gap_x - target_gap_m).abs() * 140.0
                        + dz * 80.0
                        + (opp + 1.0) * 0.8;
                    if cost < best_cost {
                        best_cost = cost;
                        best = (pitch, li, fb, ft, th_p, fg_p, th_n, fg_n);
                    }
                }
            }
        }
    }

    let (pitch_deg, thumb_lift_deg, fingers_base, fingers_tips, th_p, fg_p, th_n, fg_n) = best;
    let achieved_gap_m = ((th_p.x - fg_p.x) - 0.010).max(0.0);
    let mid_x = (th_p.x + fg_p.x) * 0.5;
    let mid_z_rel = (th_p.z + fg_p.z) * 0.5;
    let wrist_z_m = (target_contact_z_mm * 0.001 - mid_z_rel).max(0.088);
    let obj_offset_y_m = th_p.y;
    let th_w = th_p + Vec3::new(0.0, 0.0, wrist_z_m);
    let fg_w = fg_p + Vec3::new(0.0, 0.0, wrist_z_m);
    let opp = th_n.dot(fg_n);

    let r2 = |v: Real| (v * 100.0).round() * 0.01;
    let r4 = |v: Real| (v * 10000.0).round() * 0.0001;
    let open = (fingers_base - 0.12).clamp(0.20, 0.70);
    let cli_flags = format!(
        "--pitch {pitch_deg:.0} --oy {:.3} --ox {:.3} --wz {:.3} --open {:.2} --tip {:.2} --th-min {:.0}",
        obj_offset_y_m,
        mid_x,
        wrist_z_m,
        open,
        fingers_tips,
        thumb_lift_deg.min(72.0),
    );

    IkSolution {
        target_gap_mm: r2(target_gap_mm),
        target_contact_z_mm: r2(target_contact_z_mm),
        achieved_gap_mm: r2(achieved_gap_m * 1000.0),
        gap_err_mm: r2((achieved_gap_m * 1000.0 - target_gap_mm).abs()),
        height_mismatch_mm: r2((th_p.z - fg_p.z).abs() * 1000.0),
        pad_opposition_dot: r2(opp),
        pitch_deg,
        wrist_z_m: r4(wrist_z_m),
        obj_offset_x_m: r4(mid_x),
        obj_offset_y_m: r4(obj_offset_y_m),
        thumb_swing_deg: th_sw_deg,
        thumb_lift_deg,
        fingers_base: r2(fingers_base),
        fingers_tips: r2(fingers_tips),
        thumb_tip_world: [r4(th_w.x), r4(th_w.y), r4(th_w.z)],
        finger_tip_world: [r4(fg_w.x), r4(fg_w.y), r4(fg_w.z)],
        cli_flags,
    }
}
