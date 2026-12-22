//! Clean two-part pick-and-place grasping controller.
//!
//! 1. **Planner ([`plan_for`])** — runs once at discrete decision moments. Reads only
//!    the object's geometry (`shape`, `size_mm`, `standing`, `weight_g`, `from_side`)
//!    and emits a [`GraspPlan`].
//! 2. **Instinct ([`Instinct`])** — runs every physics tick purely from live touch forces
//!    ([`Feel`]) and the current [`GraspPlan`]. Drives the full task:
//!    `PreOpen → Approach → Close → Lift → Carry → Lower → Release → Retract → Done`.

use std::fs;
use std::path::Path;

use serde::Deserialize;

use math::{Quat, Real, Vec3};

use crate::hand::{Feel, HandCommand};
use crate::thing::{ThingShape, ThingSpec};

#[derive(Clone, Debug, Deserialize)]
pub struct GripConfig {
    pub geometry: GeometryCfg,
    pub above: AboveCfg,
    pub plan: PlanCfg,
    pub timing: TimingCfg,
    pub instinct: InstinctCfg,
    pub levels: LevelsCfg,
}

#[derive(Clone, Debug, Deserialize)]
pub struct GeometryCfg {
    pub palm_face_m: Real,
    pub knuckles_z_m: Real,
    pub finger_r_m: Real,
    pub thumb_r_m: Real,
    pub thumb_clear_m: Real,
    pub edge_y_m: Real,
    pub clearance_m: Real,
    pub gap_m: Real,
    pub standoff_m: Real,
    pub lift_height_m: Real,
    pub carry_y_m: Real,
    pub place_clear_m: Real,
}

#[derive(Clone, Debug, Deserialize)]
pub struct AboveCfg {
    pub pitch_deg: Real,
    pub standoff_z_m: Real,
    pub thumb_inner_x_m: Real,
    pub thumb_tip_drop_m: Real,
    pub thumb_swing_deg: Real,
    pub thumb_start_lift_deg: Real,
    pub thumb_min_lift_deg: Real,
    pub thumb_bend_close: Real,
    pub finger_base_close: Real,
    pub finger_tip_close: Real,
    pub table_margin_m: Real,
}

#[derive(Clone, Debug, Deserialize)]
pub struct PlanCfg {
    pub gravity_m_s2: Real,
    pub accel_m_s2: Real,
    pub friction_guess: Real,
    pub safety: Real,
    pub min_touch_n: Real,
    pub finger_share: Real,
    pub narrow_across_mm: Real,
    pub heavy_thumb_n: Real,
    pub thumb_swing_deg: Real,
    pub thumb_start_lift_deg: Real,
    pub thumb_min_lift_deg: Real,
    pub thumb_bend_close: Real,
    pub wrap_light_n: Real,
    pub wrap_heavy_n: Real,
    pub heavy_mass_g: Real,
}

#[derive(Clone, Debug, Deserialize)]
pub struct TimingCfg {
    pub line_up_m_s: Real,
    pub pre_open_s: Real,
    pub approach_s: Real,
    pub close_max_s: Real,
    pub settle_s: Real,
    pub lift_s: Real,
    pub carry_s: Real,
    pub lower_s: Real,
    pub release_s: Real,
    pub retract_s: Real,
}

#[derive(Clone, Debug, Deserialize)]
pub struct InstinctCfg {
    pub approach_close_per_s: Real,
    pub gain_close_per_ns: Real,
    pub max_close_per_s: Real,
    pub touch_threshold_n: Real,
    pub touch_band_n: Real,
    pub thumb_lower_deg_s: Real,
    pub thumb_gain_deg_per_ns: Real,
    pub thumb_press_max_deg: Real,
}

#[derive(Clone, Debug, Deserialize)]
pub struct LevelsCfg {
    pub min_lift_mm: Real,
    pub max_tilt_deg: Real,
    #[serde(default = "default_carry_tilt")]
    pub max_carry_tilt_deg: Real,
    #[serde(default = "default_carry_slip")]
    pub max_carry_slip_mm: Real,
    pub max_shove_clean_mm: Real,
    pub max_shove_moves_mm: Real,
    pub max_place_clean_mm: Real,
    pub max_place_moves_mm: Real,
    pub min_thumb_dot: Real,
    pub min_finger_dot: Real,
    pub max_self_pen_mm: Real,
    pub max_joint_gap_mm: Real,
}

fn default_carry_tilt() -> Real {
    5.0
}
fn default_carry_slip() -> Real {
    3.0
}

impl GripConfig {
    pub fn load_from_toml(path: impl AsRef<Path>) -> Result<Self, String> {
        let p = path.as_ref();
        let text = fs::read_to_string(p)
            .map_err(|e| format!("failed to read {}: {e}", p.display()))?;
        toml::from_str(&text).map_err(|e| format!("{}: {e}", p.display()))
    }
}

/// Approach direction chosen by the task setup (`things.toml` `from`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ApproachKind {
    Side,
    Above,
}

impl ApproachKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::Side => "side",
            Self::Above => "above",
        }
    }
}

/// Which reactive closing instinct the planner selects from geometry & weight alone.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClosingMode {
    Claw,
    FingersFirst,
    AbovePinch,
}

impl ClosingMode {
    pub fn label(self) -> &'static str {
        match self {
            Self::Claw => "claw",
            Self::FingersFirst => "fingers_1st",
            Self::AbovePinch => "above_pinch",
        }
    }
}

/// Discrete output of the planner (never depends on object name).
#[derive(Clone, Debug)]
pub struct GraspPlan {
    pub approach: ApproachKind,
    pub mode: ClosingMode,
    pub obj_pos: Vec3,
    pub obj_quat: Quat,
    pub wrist_start: Vec3,
    pub wrist_grasp: Vec3,
    pub wrist_quat: Quat,
    pub lift_height_m: Real,
    pub carry_offset: Vec3,
    pub place_clear_m: Real,
    pub thumb_swing_rad: Real,
    pub thumb_start_rad: Real,
    pub thumb_min_rad: Real,
    pub thumb_bend: Real,
    pub target_thumb_n: Real,
    pub target_finger_n: Real,
    pub wrap_tendon_n: Real,
    pub above_base_close: Real,
    pub above_tip_close: Real,
}

/// **PART 1: Planner** — selects `plan_side` or `plan_above` from `thing.from_side`.
pub fn plan_for(thing: &ThingSpec, cfg: &GripConfig) -> GraspPlan {
    if thing.from_side {
        plan_side(thing, cfg)
    } else {
        plan_above(thing, cfg)
    }
}

/// Computes a side pick-and-place plan from measurements alone.
pub fn plan_side(thing: &ThingSpec, cfg: &GripConfig) -> GraspPlan {
    let half = thing.resting_half_extents();
    // For cuboids, orient the narrow horizontal side along Y (between thumb and knuckles).
    let (half_x, half_y, obj_quat) = if thing.shape == ThingShape::Cuboid && half.y > half.x {
        (
            half.y,
            half.x,
            Quat::from_axis_angle(Vec3::Z, core::f64::consts::FRAC_PI_2),
        )
    } else {
        (half.x, half.y, Quat::IDENTITY)
    };
    let across_mm = match thing.shape {
        ThingShape::Cylinder => thing.size_mm[0],
        ThingShape::Cuboid => 2.0 * (thing.size_mm[0] + thing.size_mm[1]) / core::f64::consts::PI,
        ThingShape::Sphere => thing.size_mm[0],
    };

    let g = &cfg.geometry;
    let p = &cfg.plan;
    let obj_x = g.palm_face_m + half_x + g.gap_m;
    let axis_z = (g.knuckles_z_m + g.finger_r_m + half_y - 0.003).min(-(g.thumb_clear_m + half_y));
    let obj_y = axis_z;
    let wrist_z = (g.edge_y_m + g.clearance_m).max(half.z);

    let mu = p.friction_guess.min(thing.friction).max(0.1);
    let need_n = p.safety * (thing.weight_g * 0.001) * (p.gravity_m_s2 + p.accel_m_s2) / mu;
    let target_thumb_n = (need_n * 0.5).max(p.min_touch_n);
    let target_finger_n = (target_thumb_n * p.finger_share).max(p.min_touch_n * 0.5);

    let mode = if across_mm <= p.narrow_across_mm || target_thumb_n > p.heavy_thumb_n {
        ClosingMode::FingersFirst
    } else {
        ClosingMode::Claw
    };
    let wrap_tendon_n = if thing.weight_g >= p.heavy_mass_g {
        p.wrap_heavy_n
    } else {
        p.wrap_light_n
    };

    GraspPlan {
        approach: ApproachKind::Side,
        mode,
        obj_pos: Vec3::new(obj_x, obj_y, half.z),
        obj_quat,
        wrist_start: Vec3::new(-g.standoff_m, 0.0, wrist_z),
        wrist_grasp: Vec3::new(0.0, 0.0, wrist_z),
        wrist_quat: Quat::from_axis_angle(Vec3::X, -core::f64::consts::FRAC_PI_2),
        lift_height_m: g.lift_height_m,
        carry_offset: Vec3::new(0.0, g.carry_y_m, 0.0),
        place_clear_m: g.place_clear_m,
        thumb_swing_rad: p.thumb_swing_deg.to_radians(),
        thumb_start_rad: p.thumb_start_lift_deg.to_radians(),
        thumb_min_rad: p.thumb_min_lift_deg.to_radians(),
        thumb_bend: p.thumb_bend_close,
        target_thumb_n,
        target_finger_n,
        wrap_tendon_n,
        above_base_close: 0.0,
        above_tip_close: 0.0,
    }
}

/// Computes a top-down pick-and-place plan using measured `Ry(104°)` FK alignment:
/// thumb post stays near `li = 90°` facing `-X`, straight fingers sweep horizontally from `-X` toward `+X`.
pub fn plan_above(thing: &ThingSpec, cfg: &GripConfig) -> GraspPlan {
    let half = thing.resting_half_extents();
    let g = &cfg.geometry;
    let a = &cfg.above;
    let p = &cfg.plan;

    // Orient cuboids & ellipsoids so their narrow horizontal side spans X (between thumb and fingers).
    let (span_x, obj_quat) = match thing.shape {
        ThingShape::Cylinder if !thing.standing => (
            half.x,
            Quat::from_axis_angle(Vec3::X, core::f64::consts::FRAC_PI_2),
        ),
        ThingShape::Cylinder => (half.x, Quat::IDENTITY),
        ThingShape::Cuboid if half.x > half.y => (
            half.y,
            Quat::from_axis_angle(Vec3::Z, core::f64::consts::FRAC_PI_2),
        ),
        ThingShape::Sphere if half.x > half.y => (
            half.y,
            Quat::from_axis_angle(Vec3::Z, core::f64::consts::FRAC_PI_2),
        ),
        _ => (half.x, Quat::IDENTITY),
    };

    let obj_h = 2.0 * half.z;
    // Two pure-geometry modes based on object width across X:
    // - Wide (>= 60 mm): vertical thumb post (`li=90°`) + straight finger wall (`ft<=0.12`).
    // - Narrow/medium (< 60 mm): fingertips curl (`ft->0.42`) to meet the thumb post cleanly.
    let obj_width_m = span_x * 2.0;
    let is_wide = obj_width_m >= 0.060;
    // Flat/low objects (`<= 46 mm`) use a level `90°` wrist so fingertips stay down near the table;
    // tall/round objects keep `pitch_deg` (`104°`) to match the closed thumb arc.
    let is_flat = obj_h <= 0.046;
    let pitch_deg = if is_flat { 90.0 } else { a.pitch_deg };
    // Exact measured thumb_3 inner X face: ~-0.023 m at Ry(90°), ~-0.052 m at Ry(104°).
    let thumb_inner_x = if is_flat { -0.028 } else { a.thumb_inner_x_m };
    let obj_x = thumb_inner_x - span_x - 0.005;
    // Always clear the table under `thumb_3` (never slam the floor on approach!) and
    // clear the top of tall objects so fingers descend down the sides instead of landing on top.
    let min_table_wz = if is_flat {
        // Exact measured drop of thumb_3 below wrist at Ry(90°), li=90° is 106.4 mm.
        0.107 + a.table_margin_m
    } else {
        a.thumb_tip_drop_m + a.table_margin_m
    };
    let tall_clear_wz = obj_h + 0.025;
    let wrist_z = min_table_wz.max(if is_wide {
        (min_table_wz + (obj_h - 0.065).max(0.0) * 0.45).max(tall_clear_wz * 0.96)
    } else {
        min_table_wz + (obj_h - 0.045).max(0.0) * 0.40
    });
    // Open fingers wide enough on descent to clear wide objects' side walls cleanly.
    let base_open = if is_wide {
        (0.46 - (obj_width_m - 0.055).max(0.0) * 5.2).clamp(0.04, 0.46)
    } else {
        (0.56 - (obj_width_m - 0.015).max(0.0) * 3.8).clamp(0.36, 0.56)
    };
    let tip_close = if is_wide { a.finger_tip_close } else { 0.42 };
    let thumb_min_deg = if is_wide { a.thumb_min_lift_deg } else { 68.0 };
    let thumb_bend = if is_wide { a.thumb_bend_close } else { 0.10 };

    let mu = p.friction_guess.min(thing.friction).max(0.1);
    let need_n = p.safety * (thing.weight_g * 0.001) * (p.gravity_m_s2 + p.accel_m_s2) / mu;
    let target_thumb_n = (need_n * 0.5).max(p.min_touch_n);
    let target_finger_n = (target_thumb_n * p.finger_share).max(p.min_touch_n * 0.5);

    GraspPlan {
        approach: ApproachKind::Above,
        mode: ClosingMode::AbovePinch,
        obj_pos: Vec3::new(obj_x, 0.0, half.z),
        obj_quat,
        wrist_start: Vec3::new(0.0, 0.0, wrist_z + a.standoff_z_m),
        wrist_grasp: Vec3::new(0.0, 0.0, wrist_z),
        wrist_quat: Quat::from_axis_angle(Vec3::Y, pitch_deg.to_radians()),
        lift_height_m: g.lift_height_m,
        carry_offset: Vec3::new(0.0, g.carry_y_m, 0.0),
        place_clear_m: g.place_clear_m,
        thumb_swing_rad: a.thumb_swing_deg.to_radians(),
        thumb_start_rad: a.thumb_start_lift_deg.to_radians(),
        thumb_min_rad: thumb_min_deg.to_radians(),
        thumb_bend,
        target_thumb_n,
        target_finger_n,
        wrap_tendon_n: p.wrap_light_n,
        above_base_close: base_open,
        above_tip_close: tip_close,
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    PreOpen,
    Approach,
    Close,
    Lift,
    Carry,
    Lower,
    Release,
    Retract,
    Done,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CloseStage {
    Fingers,
    Wrap,
    Thumb,
}

/// **PART 2: Instinct** — reactive per-tick pick-carry-place controller.
#[derive(Clone, Debug)]
pub struct Instinct {
    pub phase: Phase,
    phase_t: Real,
    close: [Real; 3],
    release_start_close: [Real; 3],
    release_start_lift: Real,
    release_u_fg: Real,
    release_u_th: Real,
    held_fz: Real,
    lower_extra_z: Real,
    place_z_locked: Option<Real>,
    thumb_swing: Real,
    thumb_lift: Real,
    stage: CloseStage,
    thumb_contact_lift: Option<Real>,
    calm_s: Real,
    wrist_shift: Vec3,
    pub close_end_s: Option<Real>,
}

impl Instinct {
    pub fn new(_plan: &GraspPlan) -> Self {
        Self {
            phase: Phase::PreOpen,
            phase_t: 0.0,
            close: [0.0, 0.0, 0.0],
            release_start_close: [0.0, 0.0, 0.0],
            release_start_lift: 0.0,
            release_u_fg: 0.0,
            release_u_th: 0.0,
            held_fz: 0.0,
            lower_extra_z: 0.0,
            place_z_locked: None,
            thumb_swing: 0.0,
            thumb_lift: 0.0,
            stage: CloseStage::Fingers,
            thumb_contact_lift: None,
            calm_s: 0.0,
            wrist_shift: Vec3::ZERO,
            close_end_s: None,
        }
    }

    #[inline]
    fn min_jerk(u: Real) -> Real {
        let u = u.clamp(0.0, 1.0);
        u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
    }

    pub fn step(
        &mut self,
        plan: &GraspPlan,
        feel: &Feel,
        cfg: &GripConfig,
        t_world: Real,
        dt: Real,
    ) -> (HandCommand, Vec3) {
        self.phase_t += dt;
        let tm = &cfg.timing;
        let ic = &cfg.instinct;
        let lift_top = plan.wrist_grasp + self.wrist_shift + Vec3::new(0.0, 0.0, plan.lift_height_m);
        let carry_top = lift_top + plan.carry_offset;
        let place_pos =
            plan.wrist_grasp + self.wrist_shift + plan.carry_offset + Vec3::new(0.0, 0.0, plan.place_clear_m);

        let wrist = match self.phase {
            Phase::PreOpen => {
                let u = (self.phase_t / tm.pre_open_s).clamp(0.0, 1.0);
                self.thumb_swing = u * plan.thumb_swing_rad;
                self.thumb_lift = u * plan.thumb_start_rad;
                if plan.mode == ClosingMode::AbovePinch {
                    self.close[0] = u * plan.above_base_close;
                }
                if self.phase_t >= tm.pre_open_s {
                    self.phase = Phase::Approach;
                    self.phase_t = 0.0;
                }
                plan.wrist_start
            }
            Phase::Approach => {
                let e = Self::min_jerk(self.phase_t / tm.approach_s);
                if plan.mode == ClosingMode::AbovePinch {
                    self.close[0] = plan.above_base_close;
                }
                if self.phase_t >= tm.approach_s {
                    self.phase = Phase::Close;
                    self.phase_t = 0.0;
                }
                plan.wrist_start + (plan.wrist_grasp - plan.wrist_start) * e
            }
            Phase::Close => {
                // Gentle tactile wrist-centering: if one side touches before the other, drift
                // the wrist slightly toward the touching side so we meet the object instead of
                // shoving it across the table.
                let f_sum = feel.finger_sum();
                let th = feel.thumb_n;
                let t_thr = ic.touch_threshold_n;
                let drift = 0.018 * dt;
                if plan.approach == ApproachKind::Above {
                    // Above: thumb sits on +X side of object, fingers sweep from -X.
                    if f_sum >= t_thr && th < t_thr * 0.6 {
                        self.wrist_shift.x = (self.wrist_shift.x - drift).clamp(-0.016, 0.016);
                    } else if th >= t_thr && f_sum < t_thr * 0.6 {
                        self.wrist_shift.x = (self.wrist_shift.x + drift).clamp(-0.016, 0.016);
                    }
                } else {
                    // Side (Rx(-90°)): fingers curl from -Y toward +Y, thumb opposes on +Y.
                    if f_sum >= t_thr && th < t_thr * 0.6 {
                        self.wrist_shift.y = (self.wrist_shift.y - drift).clamp(-0.016, 0.016);
                    } else if th >= t_thr && f_sum < t_thr * 0.6 {
                        self.wrist_shift.y = (self.wrist_shift.y + drift).clamp(-0.016, 0.016);
                    }
                }
                let settled = match plan.mode {
                    ClosingMode::Claw => self.step_claw(plan, feel, ic, dt),
                    ClosingMode::FingersFirst => self.step_fingers_first(plan, feel, ic, dt),
                    ClosingMode::AbovePinch => self.step_above_pinch(plan, feel, ic, dt),
                };
                if settled {
                    self.calm_s += dt;
                } else {
                    self.calm_s = 0.0;
                }
                if self.calm_s >= tm.settle_s || self.phase_t >= tm.close_max_s {
                    self.close_end_s = Some(t_world);
                    self.phase = Phase::Lift;
                    self.phase_t = 0.0;
                }
                plan.wrist_grasp + self.wrist_shift
            }
            Phase::Lift => {
                self.slip_reflex(plan, feel, dt);
                let e = Self::min_jerk(self.phase_t / tm.lift_s);
                if self.phase_t >= tm.lift_s {
                    self.phase = Phase::Carry;
                    self.phase_t = 0.0;
                }
                (plan.wrist_grasp + self.wrist_shift)
                    + (lift_top - (plan.wrist_grasp + self.wrist_shift)) * e
            }
            Phase::Carry => {
                self.slip_reflex(plan, feel, dt);
                // Measure steady-state upward force exerted by the hand on the object (tactile F/T)
                // so `Lower` can detect the exact moment the table takes the object's weight.
                let fz = plan.wrist_quat.rotate(feel.net_force).z;
                if self.phase_t >= tm.carry_s * 0.25 && fz > 0.0 {
                    self.held_fz = if self.held_fz <= 0.0 {
                        fz
                    } else {
                        self.held_fz * 0.96 + fz * 0.04
                    };
                }
                let e = Self::min_jerk(self.phase_t / tm.carry_s);
                if self.phase_t >= tm.carry_s {
                    self.phase = Phase::Lower;
                    self.phase_t = 0.0;
                    self.lower_extra_z = 0.0;
                    self.place_z_locked = None;
                }
                lift_top + (carry_top - lift_top) * e
            }
            Phase::Lower => {
                self.slip_reflex(plan, feel, dt);
                let e = Self::min_jerk(self.phase_t / tm.lower_s);
                let fz = plan.wrist_quat.rotate(feel.net_force).z;
                let base_pos = carry_top + (place_pos - carry_top) * e;
                // Tactile active touch-down (for objects heavy enough for a clear F/T signal):
                // - Stop lowering early if the table already supports >= 45% of the held weight.
                // - Keep lowering slowly (up to 12 mm) if we reached `place_pos` while still hovering.
                let has_ft = self.held_fz >= 0.35;
                let landed = has_ft && self.phase_t >= tm.lower_s * 0.65 && fz < self.held_fz * 0.55;
                let pos = if landed {
                    self.place_z_locked = Some(base_pos.z + self.lower_extra_z);
                    Vec3::new(place_pos.x, place_pos.y, base_pos.z + self.lower_extra_z)
                } else if self.phase_t >= tm.lower_s {
                    if has_ft && fz >= self.held_fz * 0.65 && self.lower_extra_z > -0.012 {
                        self.lower_extra_z -= 0.025 * dt;
                        Vec3::new(place_pos.x, place_pos.y, place_pos.z + self.lower_extra_z)
                    } else {
                        self.place_z_locked = Some(place_pos.z + self.lower_extra_z);
                        Vec3::new(place_pos.x, place_pos.y, place_pos.z + self.lower_extra_z)
                    }
                } else {
                    base_pos
                };
                if self.place_z_locked.is_some() {
                    self.release_start_close = self.close;
                    self.release_start_lift = self.thumb_lift;
                    self.release_u_fg = 0.0;
                    self.release_u_th = 0.0;
                    self.phase = Phase::Release;
                    self.phase_t = 0.0;
                }
                pos
            }
            Phase::Release => {
                // Force-balanced active release: open the harder-pressing side slightly faster
                // so rounded/tall objects don't get nudged or rolled while letting go.
                let base_rate = dt / tm.release_s.max(0.1);
                let f_sum = feel.finger_sum();
                let th = feel.thumb_n;
                let (r_fg, r_th) = if th > f_sum * 1.25 + 0.08 {
                    (0.35 * base_rate, 1.35 * base_rate)
                } else if f_sum > th * 1.25 + 0.08 {
                    (1.35 * base_rate, 0.35 * base_rate)
                } else {
                    (base_rate, base_rate)
                };
                self.release_u_fg = (self.release_u_fg + r_fg).clamp(0.0, 1.0);
                self.release_u_th = (self.release_u_th + r_th).clamp(0.0, 1.0);
                let uf = Self::min_jerk(self.release_u_fg);
                let ut = Self::min_jerk(self.release_u_th);
                self.close = [
                    self.release_start_close[0] * (1.0 - uf),
                    self.release_start_close[1] * (1.0 - uf),
                    self.release_start_close[2] * (1.0 - ut),
                ];
                self.thumb_lift =
                    self.release_start_lift + (plan.thumb_start_rad - self.release_start_lift) * ut;
                if (self.release_u_fg >= 1.0 && self.release_u_th >= 1.0)
                    || self.phase_t >= tm.release_s * 1.6
                {
                    self.phase = Phase::Retract;
                    self.phase_t = 0.0;
                }
                Vec3::new(
                    place_pos.x,
                    place_pos.y,
                    self.place_z_locked.unwrap_or(place_pos.z),
                )
            }
            Phase::Retract => {
                let z0 = self.place_z_locked.unwrap_or(place_pos.z);
                let e = Self::min_jerk(self.phase_t / tm.retract_s);
                if self.phase_t >= tm.retract_s {
                    self.phase = Phase::Done;
                }
                Vec3::new(place_pos.x, place_pos.y, z0 + 0.080 * e)
            }
            Phase::Done => Vec3::new(
                place_pos.x,
                place_pos.y,
                self.place_z_locked.unwrap_or(place_pos.z) + 0.080,
            ),
        };

        (
            HandCommand {
                close: self.close,
                spread_rad: 0.0,
                thumb_swing_rad: self.thumb_swing,
                thumb_root_rad: self.thumb_lift,
            },
            wrist,
        )
    }

    /// Force-balanced incipient-slip reflex: when the object slides, spins, or nears the
    /// friction cone edge, gently tighten the **lighter** side so net force stays balanced
    /// (`balance -> 1.0`) without over-curling the fingertips onto their sides/backs.
    fn slip_reflex(&mut self, plan: &GraspPlan, feel: &Feel, dt: Real) {
        if feel.contact_count == 0 {
            return;
        }
        let near_slip = feel.slip_ratio > 0.88
            || feel.slip_speed_m_s > 0.025
            || feel.spin_speed_rad_s > 0.55;
        if !near_slip {
            return;
        }
        let f_sum = feel.finger_sum();
        if f_sum <= feel.thumb_n * 1.15 {
            self.close[0] = (self.close[0] + 0.18 * dt).min(1.0);
        }
        if feel.thumb_n <= f_sum * 1.15 {
            self.thumb_lift = (self.thumb_lift - 6.0_f64.to_radians() * dt)
                .max(plan.thumb_min_rad - 6.0_f64.to_radians());
        }
    }

    fn step_claw(&mut self, plan: &GraspPlan, feel: &Feel, ic: &InstinctCfg, dt: Real) -> bool {
        let f_total = feel.finger_sum();
        let f_target = plan.target_finger_n * 4.0;
        let f_touch = feel.fingers_n.iter().any(|&f| f >= ic.touch_threshold_n);

        let base_rate = if !f_touch {
            ic.approach_close_per_s
        } else {
            ((f_target - f_total) * ic.gain_close_per_ns)
                .clamp(-ic.max_close_per_s * 0.25, ic.max_close_per_s)
        };
        self.close[0] = (self.close[0] + base_rate * dt).clamp(0.0, 1.0);

        if f_touch || feel.thumb_n >= ic.touch_threshold_n {
            let wrap_rate = if feel.tendon_n[1] * 0.25 < plan.wrap_tendon_n {
                ic.approach_close_per_s * 0.75
            } else {
                0.0
            };
            self.close[1] = (self.close[1] + wrap_rate * dt).clamp(0.0, 0.85);
        }

        self.close[2] = (self.close[2] + ic.approach_close_per_s * 0.7 * dt).min(plan.thumb_bend);
        let thumb_ok = self.step_thumb_lift(plan, feel, ic, dt);
        let fingers_ok = f_total >= f_target * 0.6 || self.close[0] >= 0.98;
        thumb_ok && fingers_ok
    }

    fn step_fingers_first(
        &mut self,
        plan: &GraspPlan,
        feel: &Feel,
        ic: &InstinctCfg,
        dt: Real,
    ) -> bool {
        let rate = ic.approach_close_per_s * dt;
        match self.stage {
            CloseStage::Fingers => {
                if feel.finger_sum() >= plan.target_finger_n * 4.0 || self.close[0] >= 0.98 {
                    self.stage = CloseStage::Wrap;
                } else {
                    self.close[0] = (self.close[0] + rate).min(1.0);
                }
                false
            }
            CloseStage::Wrap => {
                if feel.tendon_n[1] * 0.25 >= plan.wrap_tendon_n || self.close[1] >= 0.85 {
                    self.stage = CloseStage::Thumb;
                } else {
                    self.close[1] = (self.close[1] + rate).min(0.85);
                }
                false
            }
            CloseStage::Thumb => {
                self.close[2] = (self.close[2] + rate * 0.8).min(plan.thumb_bend);
                self.step_thumb_lift(plan, feel, ic, dt)
            }
        }
    }

    fn step_above_pinch(
        &mut self,
        plan: &GraspPlan,
        feel: &Feel,
        ic: &InstinctCfg,
        dt: Real,
    ) -> bool {
        let rate = ic.approach_close_per_s * dt;
        let f_touch = feel.fingers_n.iter().any(|&f| f >= ic.touch_threshold_n);
        if !f_touch {
            self.close[0] = (self.close[0] + rate * 0.70).min(1.0);
        } else if feel.finger_sum() < plan.target_finger_n * 4.0 {
            self.close[0] = (self.close[0] + rate * 0.45).min(1.0);
        }
        // For narrow/small pinches (`above_tip_close > 0.2`), obey the "rule of thumb":
        // ALWAYS seat the fingers FIRST, and only bring the thumb in SECOND.
        let is_small_pinch = plan.above_tip_close > 0.2;
        if f_touch || (is_small_pinch && self.close[0] >= 0.72) {
            self.close[1] = (self.close[1] + rate * 0.45).min(plan.above_tip_close);
        }
        let fingers_ok = feel.finger_sum() >= plan.target_finger_n * 2.5 || self.close[0] >= 0.98;
        let thumb_ready = if is_small_pinch && plan.target_thumb_n >= 1.0 {
            // Heavier narrow objects: hold the thumb steady as a backstop until fingers seat first.
            // Tiny 5–15 g objects (`target_thumb_n < 1.0`): bring the thumb in on first touch so
            // the fingers don't push them past the thumb post.
            fingers_ok
                || (f_touch && self.close[1] >= plan.above_tip_close * 0.85)
                || self.close[0] >= 0.95
        } else {
            f_touch || feel.thumb_n >= ic.touch_threshold_n || self.close[1] >= 0.25
        };
        let thumb_ok = if thumb_ready {
            self.close[2] = (self.close[2] + rate * 0.35).min(plan.thumb_bend);
            self.step_thumb_lift(plan, feel, ic, dt)
        } else {
            false
        };
        thumb_ok && fingers_ok
    }

    fn step_thumb_lift(
        &mut self,
        plan: &GraspPlan,
        feel: &Feel,
        ic: &InstinctCfg,
        dt: Real,
    ) -> bool {
        if self.thumb_contact_lift.is_none() {
            if feel.thumb_n >= ic.touch_threshold_n {
                self.thumb_contact_lift = Some(self.thumb_lift);
            } else if self.thumb_lift <= plan.thumb_min_rad {
                return true;
            } else {
                self.thumb_lift = (self.thumb_lift - ic.thumb_lower_deg_s.to_radians() * dt)
                    .max(plan.thumb_min_rad);
                return false;
            }
        }
        let contact_lift = self.thumb_contact_lift.unwrap();
        let err = plan.target_thumb_n - feel.thumb_n;
        let lo = (contact_lift - ic.thumb_press_max_deg.to_radians()).max(plan.thumb_min_rad);
        self.thumb_lift = (self.thumb_lift - (ic.thumb_gain_deg_per_ns * err).to_radians() * dt)
            .clamp(lo, plan.thumb_start_rad);
        err.abs() <= ic.touch_band_n || self.thumb_lift <= lo + 1e-4
    }
}
