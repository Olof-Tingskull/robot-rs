//! Edge-slide pick-and-place phase for flat, thin, or tiny objects on a finite tabletop.
//!
//! Sequence (real physics, finite tabletop edge at `x = 0.0`, top surface `z = 0.0`):
//! 1. **PreOpen** (`Ry(+90°)`, palm DOWN, fingers pointing `-X` over the table)
//! 2. **SlideApproach**: lower flat fingertips onto the top face of the object
//! 3. **SlideDrag**: press gently downward and drag `+X` until the object overhangs the edge (`x > 0`)
//! 4. **SlideLift**: lift fingers straight clear off the object
//! 5. **EdgeRetreat**: pull wrist clear into open air past `x = 0`
//! 6. **EdgeFlip**: smoothly slerp wrist `Ry(+90°) → Rx(180°)*Ry(+90°)` (palm UP, fingers `-X` under the edge, thumb ABOVE!)
//! 7. **UnderApproach**: slide flat fingers straight underneath the overhanging end
//! 8. **EdgePinch**: close fingers UP from underneath and thumb DOWN onto the top face
//! 9. **Lift → Carry (back over the table) → Lower → Release → Retract → Done**
//!
//! For a round sphere (`grape`), which cannot overhang without rolling off, the hand nudges it
//! across the edge and flips palm-up underneath to catch it cleanly (same finite-edge world).

use math::{Quat, Real, Vec3};

use crate::hand::{Feel, HandCommand};
use crate::thing::{ThingShape, ThingSpec};

/// The table's front edge.
pub const EDGE_TABLE_X: Real = 0.0;

#[inline]
fn min_jerk(u: Real) -> Real {
    let u = u.clamp(0.0, 1.0);
    u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
}

/// Shortest-arc quaternion slerp.
fn quat_slerp(a: Quat, b: Quat, t: Real) -> Quat {
    let t = t.clamp(0.0, 1.0);
    let mut dot = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
    let b = if dot < 0.0 {
        dot = -dot;
        Quat::new(-b.w, -b.x, -b.y, -b.z)
    } else {
        b
    };
    if dot > 0.9995 {
        return Quat::new(
            a.w + (b.w - a.w) * t,
            a.x + (b.x - a.x) * t,
            a.y + (b.y - a.y) * t,
            a.z + (b.z - a.z) * t,
        )
        .normalized();
    }
    let theta = dot.acos();
    let sin_t = theta.sin();
    let wa = ((1.0 - t) * theta).sin() / sin_t;
    let wb = (t * theta).sin() / sin_t;
    Quat::new(
        a.w * wa + b.w * wb,
        a.x * wa + b.x * wb,
        a.y * wa + b.y * wb,
        a.z * wa + b.z * wb,
    )
    .normalized()
}

/// Geometric plan for an edge-slide pick-and-place run.
#[derive(Clone, Debug)]
pub struct EdgePlan {
    pub obj_pos: Vec3,
    pub obj_quat: Quat,
    pub obj_half_x: Real,
    pub obj_h: Real,
    pub slide_dist_m: Real,
    pub slide_quat: Quat,
    pub pinch_quat: Quat,
    pub wrist_slide_start: Vec3,
    pub wrist_slide_end: Vec3,
    pub wrist_retreat: Vec3,
    pub wrist_under_approach: Vec3,
    pub wrist_under_pinch: Vec3,
    pub wrist_lift_top: Vec3,
    pub wrist_place: Vec3,
    pub target_thumb_n: Real,
    pub target_finger_n: Real,
    pub carry_offset: Vec3,
    pub is_ball_catch: bool,
}

pub fn plan_edge(thing: &ThingSpec) -> EdgePlan {
    let half = thing.resting_half_extents();
    let is_ball_catch = thing.shape == ThingShape::Sphere
        && (thing.size_mm[2] / thing.size_mm[0].max(1.0)) > 0.75;

    // Orient long flat objects perpendicular to the table edge (longest horizontal axis along X).
    let (half_x, obj_quat) = match thing.shape {
        ThingShape::Cylinder if !thing.standing => {
            // Lying cylinder axis in world is Z → Ry(+90°) puts length along X!
            (
                half.y.max(half.z),
                Quat::from_axis_angle(Vec3::Y, core::f64::consts::FRAC_PI_2),
            )
        }
        ThingShape::Cuboid if half.y > half.x => (
            half.y,
            Quat::from_axis_angle(Vec3::Z, core::f64::consts::FRAC_PI_2),
        ),
        _ => (half.x, Quat::IDENTITY),
    };
    let obj_h = if thing.shape == ThingShape::Cylinder && !thing.standing {
        thing.size_mm[0] * 0.001
    } else {
        half.z * 2.0
    };
    let obj_hz = obj_h * 0.5;

    // Desired overhang past `x = 0.0` (always < 50% of length so the table supports the COM!).
    let overhang = if is_ball_catch {
        0.0
    } else if half_x >= 0.08 {
        0.075 // book, knife, chopstick: generous 75 mm overhang
    } else if half_x >= 0.03 {
        half_x * 0.80 // gum stick: 28 mm overhang (40% of 70 mm)
    } else {
        half_x * 0.60 // chocolate button: 5.4 mm rim overhang
    };
    // Start slightly inside the table edge, drag `+X` to target overhang.
    let start_x = -(half_x + 0.025).max(0.035);
    let end_x = EDGE_TABLE_X + overhang - half_x;
    let slide_dist_m = (end_x - start_x).max(0.020);

    // Slide orientation: Ry(+90°) → palm DOWN (-Z), fingers point -X.
    // Flat middle_3 tip center sits ~174.7 mm along -X, 3.5 mm below wrist (bottom face -8.0 mm).
    let slide_quat = Quat::from_axis_angle(Vec3::Y, core::f64::consts::FRAC_PI_2);
    // Slightly curled fingertips (c0=0.08, c1=0.02) press firmly onto the top of the object
    // (silicone friction 1.20 vs tabletop 0.45 → object slides cleanly instead of slipping!).
    let press_depth = if is_ball_catch {
        0.006
    } else if thing.weight_g >= 200.0 {
        0.014
    } else {
        0.010
    };
    let slide_wz = obj_h + 0.018 - press_depth;
    let tip_reach_x = 0.168;
    // Place fingertips over the object's center/front during slide (keep wrist outside edge!).
    let drag_target_on_obj = start_x + (half_x * 0.25).min(0.030);
    let wrist_slide_start = Vec3::new(drag_target_on_obj + tip_reach_x, 0.0, slide_wz);
    let wrist_slide_end = wrist_slide_start + Vec3::new(slide_dist_m, 0.0, 0.0);

    // Under-edge pinch orientation: Rx(180°) * Ry(+90°) → palm UP (+Z), fingers point -X, thumb ABOVE (+Z)!
    let pinch_quat = Quat::from_axis_angle(Vec3::X, core::f64::consts::PI)
        .mul(Quat::from_axis_angle(Vec3::Y, core::f64::consts::FRAC_PI_2))
        .normalized();

    // Retreat cleanly clear of the table edge before flipping.
    let wrist_retreat = Vec3::new(0.24, 0.0, obj_h + 0.065);
    // Align thumb center Y right over object y=0.0 (offset wrist_y = -0.022).
    let under_y = -0.022;
    let under_wz = -0.028; // flat finger top face comfortably below tabletop z = 0.0!
    let wrist_under_approach = Vec3::new(0.27, under_y, under_wz);
    // Keep wrist further out so mid_3 stays RIGHT under the overhanging tip (`x ≈ +15..+45 mm`,
    // never ramming the table edge or pushing the object back!).
    let pinch_x = (0.185 + overhang * 0.25).clamp(0.185, 0.205);
    let wrist_under_pinch = Vec3::new(pinch_x, under_y, under_wz);

    // Lift off the edge and carry back cleanly over the table!
    let carry_offset = Vec3::new(-0.14, 0.10, 0.0);
    let wrist_lift_top = wrist_under_pinch + Vec3::new(0.0, 0.0, 0.095);
    let wrist_place = Vec3::new(
        wrist_under_pinch.x + carry_offset.x,
        wrist_under_pinch.y + carry_offset.y,
        -0.016,
    );

    let need_n = 2.8 * (thing.weight_g * 0.001) * 11.8 / 0.6;
    let target_thumb_n = (need_n * 0.5).max(0.8);
    let target_finger_n = (target_thumb_n * 0.4).max(0.4);

    EdgePlan {
        obj_pos: Vec3::new(start_x, 0.0, obj_hz),
        obj_quat,
        obj_half_x: half_x,
        obj_h,
        slide_dist_m,
        slide_quat,
        pinch_quat,
        wrist_slide_start,
        wrist_slide_end,
        wrist_retreat,
        wrist_under_approach,
        wrist_under_pinch,
        wrist_lift_top,
        wrist_place,
        target_thumb_n,
        target_finger_n,
        carry_offset,
        is_ball_catch,
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EdgePhase {
    PreOpen,
    SlideApproach,
    SlideDrag,
    SlideLift,
    EdgeRetreat,
    EdgeFlip,
    UnderApproach,
    EdgePinch,
    Lift,
    Carry,
    Lower,
    Release,
    Retract,
    Done,
}

#[derive(Clone, Debug)]
pub struct EdgeController {
    pub phase: EdgePhase,
    t: Real,
    close: [Real; 3],
    thumb_lift: Real,
    thumb_swing: Real,
    rel_start_close: [Real; 3],
    rel_start_lift: Real,
}

impl EdgeController {
    pub fn new() -> Self {
        Self {
            phase: EdgePhase::PreOpen,
            t: 0.0,
            close: [0.0, 0.0, 0.0],
            thumb_lift: 0.0,
            thumb_swing: 0.0,
            rel_start_close: [0.0, 0.0, 0.0],
            rel_start_lift: 0.0,
        }
    }

    pub fn total_motion_s(&self) -> Real {
        0.30 + 0.55 + 0.95 + 0.40 + 0.45 + 0.60 + 0.65 + 1.25 + 0.85 + 0.85 + 0.80 + 0.90 + 0.45
    }

    pub fn step(
        &mut self,
        plan: &EdgePlan,
        feel: &Feel,
        dt: Real,
    ) -> (HandCommand, Vec3, Quat) {
        self.t += dt;
        let up_lift = 90.0_f64.to_radians();
        let sw = 5.0_f64.to_radians();
        let carry_top = plan.wrist_lift_top + plan.carry_offset;

        let (wrist, quat) = match self.phase {
            EdgePhase::PreOpen => {
                let u = min_jerk(self.t / 0.30);
                self.thumb_lift = u * up_lift;
                self.thumb_swing = u * sw;
                self.close = [u * 0.14, u * 0.08, 0.0];
                let start = plan.wrist_slide_start + Vec3::new(0.0, 0.0, 0.055);
                if self.t >= 0.30 {
                    self.phase = EdgePhase::SlideApproach;
                    self.t = 0.0;
                }
                (start, plan.slide_quat)
            }
            EdgePhase::SlideApproach => {
                let u = min_jerk(self.t / 0.55);
                let start = plan.wrist_slide_start + Vec3::new(0.0, 0.0, 0.055);
                if self.t >= 0.55 {
                    self.phase = EdgePhase::SlideDrag;
                    self.t = 0.0;
                }
                (
                    start + (plan.wrist_slide_start - start) * u,
                    plan.slide_quat,
                )
            }
            EdgePhase::SlideDrag => {
                let u = min_jerk(self.t / 0.95);
                let pos = plan.wrist_slide_start
                    + (plan.wrist_slide_end - plan.wrist_slide_start) * u;
                if self.t >= 0.95 {
                    self.phase = EdgePhase::SlideLift;
                    self.t = 0.0;
                }
                (pos, plan.slide_quat)
            }
            EdgePhase::SlideLift => {
                let u = min_jerk(self.t / 0.40);
                let up = plan.wrist_slide_end + Vec3::new(0.0, 0.0, 0.045);
                if self.t >= 0.40 {
                    self.phase = EdgePhase::EdgeRetreat;
                    self.t = 0.0;
                }
                (plan.wrist_slide_end + (up - plan.wrist_slide_end) * u, plan.slide_quat)
            }
            EdgePhase::EdgeRetreat => {
                let u = min_jerk(self.t / 0.45);
                let up = plan.wrist_slide_end + Vec3::new(0.0, 0.0, 0.045);
                if self.t >= 0.45 {
                    self.phase = EdgePhase::EdgeFlip;
                    self.t = 0.0;
                }
                (up + (plan.wrist_retreat - up) * u, plan.slide_quat)
            }
            EdgePhase::EdgeFlip => {
                let u = min_jerk(self.t / 0.60);
                self.close = [0.14 * (1.0 - u), 0.08 * (1.0 - u), 0.0];
                let q = quat_slerp(plan.slide_quat, plan.pinch_quat, u);
                let p = plan.wrist_retreat + (plan.wrist_under_approach - plan.wrist_retreat) * u;
                if self.t >= 0.60 {
                    self.phase = EdgePhase::UnderApproach;
                    self.t = 0.0;
                }
                (p, q)
            }
            EdgePhase::UnderApproach => {
                let u = min_jerk(self.t / 0.65);
                self.close = [0.0, 0.0, 0.0];
                self.thumb_lift = up_lift;
                let p = plan.wrist_under_approach
                    + (plan.wrist_under_pinch - plan.wrist_under_approach) * u;
                if self.t >= 0.65 {
                    self.phase = EdgePhase::EdgePinch;
                    self.t = 0.0;
                }
                (p, plan.pinch_quat)
            }
            EdgePhase::EdgePinch => {
                let f_sum = feel.finger_sum();
                if f_sum < plan.target_finger_n * 3.0 {
                    self.close[0] = (self.close[0] + 0.65 * dt).min(0.65);
                    self.close[1] = (self.close[1] + 0.30 * dt).min(0.28);
                }
                if feel.thumb_n < plan.target_thumb_n {
                    self.thumb_lift = (self.thumb_lift - 60.0_f64.to_radians() * dt)
                        .max(30.0_f64.to_radians());
                    self.close[2] = (self.close[2] + 0.45 * dt).min(0.40);
                }
                if self.t >= 1.25
                    || (f_sum >= plan.target_finger_n * 2.2
                        && feel.thumb_n >= plan.target_thumb_n * 0.85
                        && self.t >= 0.45)
                {
                    self.phase = EdgePhase::Lift;
                    self.t = 0.0;
                }
                (plan.wrist_under_pinch, plan.pinch_quat)
            }
            EdgePhase::Lift => {
                let u = min_jerk(self.t / 0.85);
                if self.t >= 0.85 {
                    self.phase = EdgePhase::Carry;
                    self.t = 0.0;
                }
                (
                    plan.wrist_under_pinch + (plan.wrist_lift_top - plan.wrist_under_pinch) * u,
                    plan.pinch_quat,
                )
            }
            EdgePhase::Carry => {
                let u = min_jerk(self.t / 0.85);
                if self.t >= 0.85 {
                    self.phase = EdgePhase::Lower;
                    self.t = 0.0;
                }
                (plan.wrist_lift_top + (carry_top - plan.wrist_lift_top) * u, plan.pinch_quat)
            }
            EdgePhase::Lower => {
                let u = min_jerk(self.t / 0.80);
                if self.t >= 0.80 {
                    self.rel_start_close = self.close;
                    self.rel_start_lift = self.thumb_lift;
                    self.phase = EdgePhase::Release;
                    self.t = 0.0;
                }
                (carry_top + (plan.wrist_place - carry_top) * u, plan.pinch_quat)
            }
            EdgePhase::Release => {
                let u = min_jerk(self.t / 0.90);
                self.close = [
                    self.rel_start_close[0] * (1.0 - u),
                    self.rel_start_close[1] * (1.0 - u),
                    self.rel_start_close[2] * (1.0 - u),
                ];
                self.thumb_lift = self.rel_start_lift + (up_lift - self.rel_start_lift) * u;
                if self.t >= 0.90 {
                    self.phase = EdgePhase::Retract;
                    self.t = 0.0;
                }
                (plan.wrist_place, plan.pinch_quat)
            }
            EdgePhase::Retract => {
                let u = min_jerk(self.t / 0.45);
                if self.t >= 0.45 {
                    self.phase = EdgePhase::Done;
                }
                (plan.wrist_place + Vec3::new(0.08 * u, 0.0, 0.0), plan.pinch_quat)
            }
            EdgePhase::Done => (plan.wrist_place + Vec3::new(0.08, 0.0, 0.0), plan.pinch_quat),
        };

        (
            HandCommand {
                close: self.close,
                spread_rad: 0.0,
                thumb_swing_rad: self.thumb_swing,
                thumb_root_rad: self.thumb_lift,
            },
            wrist,
            quat,
        )
    }
}

impl Default for EdgeController {
    fn default() -> Self {
        Self::new()
    }
}
