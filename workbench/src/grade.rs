//! How a run is judged: has the thing come to rest, and how good was the whole pick, carry and put-down.

use math::Real;
use robot::{ApproachKind, ClosingMode, LevelsCfg};
use sim_rs::{BodyId, World};

use crate::audit::GraspAudit;

/// Tracks whether the released object (and any free dynamic bodies) have come to rest
/// after `Phase::Done`, so the simulation never cuts off while something is still tipping,
/// bouncing, sliding, or rolling.
#[derive(Clone, Debug)]
pub struct SettleTracker {
    pub calm_s: Real,
    pub waited_s: Real,
    pub min_calm_s: Real,
    pub max_wait_s: Real,
    pub max_vel_m_s: Real,
    pub max_omega_rad_s: Real,
    pub is_settled: bool,
}

impl Default for SettleTracker {
    fn default() -> Self {
        Self {
            calm_s: 0.0,
            waited_s: 0.0,
            min_calm_s: 0.30,
            max_wait_s: 5.0,
            max_vel_m_s: 0.004,
            max_omega_rad_s: 0.04,
            is_settled: false,
        }
    }
}

impl SettleTracker {
    /// Advances the settle timer by `dt` and returns `true` when it is safe to stop.
    pub fn step(&mut self, world: &World, obj: BodyId, dt: Real) -> bool {
        self.waited_s += dt;
        let b = &world.bodies[obj];
        let v = b.vel.len();
        let w = b.omega.len();
        if v <= self.max_vel_m_s && w <= self.max_omega_rad_s {
            self.calm_s += dt;
        } else {
            self.calm_s = 0.0;
        }
        if self.calm_s >= self.min_calm_s {
            self.is_settled = true;
            return true;
        }
        self.waited_s >= self.max_wait_s
    }
}

/// Human-readable 7-level quality ladder for the full pick → carry → put-down → settle task.
/// Ordered worst → best:
/// `NoGrip < Gripped < Dropped < Misplaced < Slipped < Tilted < Clean`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Grade {
    NoGrip,
    Gripped,
    Dropped,
    Misplaced,
    Slipped,
    Tilted,
    Clean,
}

impl Grade {
    pub fn label(self) -> &'static str {
        match self {
            Self::NoGrip => "no_grip",
            Self::Gripped => "gripped",
            Self::Dropped => "dropped",
            Self::Misplaced => "misplaced",
            Self::Slipped => "slipped",
            Self::Tilted => "tilted",
            Self::Clean => "clean",
        }
    }

    pub fn is_good(self) -> bool {
        matches!(self, Self::Clean)
    }
}

/// Full outcome of one pick → carry → put-down → settle trial.
#[derive(Clone, Debug)]
pub struct TrialResult {
    pub name: String,
    pub approach: ApproachKind,
    pub later_edge: bool,
    pub mass_g: Real,
    pub mode: ClosingMode,
    pub grade: Grade,
    pub peak_lift_mm: Real,
    pub place_err_mm: Real,
    pub after_tilt_deg: Real,
    pub carry_slip_mm: Real,
    pub carry_tilt_deg: Real,
    pub settled: bool,
    pub shove_mm: Real,
    pub self_pen_mm: Real,
    pub joint_gap_mm: Real,
    pub thumb_dot: Real,
    pub finger_dot: Real,
    pub worst_pair: String,
    pub reason: String,
}

impl TrialResult {
    #[allow(clippy::too_many_arguments)]
    pub fn evaluate_pick_place(
        name: String,
        approach: ApproachKind,
        later_edge: bool,
        mass_g: Real,
        mode: ClosingMode,
        peak_lift_mm: Real,
        place_err_mm: Real,
        after_tilt_deg: Real,
        audit: &GraspAudit,
        lv: &LevelsCfg,
    ) -> Self {
        Self::evaluate_settled(
            name,
            approach,
            later_edge,
            mass_g,
            mode,
            peak_lift_mm,
            place_err_mm,
            after_tilt_deg,
            true,
            audit,
            lv,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn evaluate_settled(
        name: String,
        approach: ApproachKind,
        later_edge: bool,
        mass_g: Real,
        mode: ClosingMode,
        peak_lift_mm: Real,
        place_err_mm: Real,
        after_tilt_deg: Real,
        settled: bool,
        audit: &GraspAudit,
        lv: &LevelsCfg,
    ) -> Self {
        let shove_mm = audit.max_shove_m * 1000.0;
        let carry_slip_mm = audit.max_carry_slip_m * 1000.0;
        let carry_tilt_deg = audit.max_carry_tilt_deg;
        let self_pen_mm = audit.max_self_pen_m * 1000.0;
        let joint_gap_mm = audit.max_joint_gap_m * 1000.0;
        let has_grip = audit.thumb_contacts > 0 && audit.finger_contacts > 0;
        let bad_pad = !has_grip
            || audit.min_thumb_pad_dot < lv.min_thumb_dot
            || audit.min_finger_pad_dot < lv.min_finger_dot;
        let bad_sim = self_pen_mm > lv.max_self_pen_mm || joint_gap_mm > lv.max_joint_gap_mm;

        let mut tags = Vec::new();
        if !has_grip {
            if audit.thumb_contacts == 0 {
                tags.push("no_thumb".to_string());
            }
            if audit.finger_contacts == 0 {
                tags.push("no_finger".to_string());
            }
        } else {
            if audit.min_thumb_pad_dot < lv.min_thumb_dot {
                tags.push(format!("th_dot {:+.2}", audit.min_thumb_pad_dot));
            }
            if audit.min_finger_pad_dot < lv.min_finger_dot {
                tags.push(format!("fg_dot {:+.2}", audit.min_finger_pad_dot));
            }
        }
        if peak_lift_mm < lv.min_lift_mm {
            tags.push(format!("lift {peak_lift_mm:.0}mm"));
        }
        if audit.dropped_in_carry || (peak_lift_mm >= 20.0 && place_err_mm > 80.0) {
            tags.push("dropped".to_string());
        }
        if place_err_mm > lv.max_place_clean_mm {
            tags.push(format!("off {place_err_mm:.1}mm"));
        }
        if carry_slip_mm > lv.max_carry_slip_mm {
            tags.push(format!("slip {carry_slip_mm:.1}mm"));
        }
        if carry_tilt_deg > lv.max_carry_tilt_deg {
            tags.push(format!("carry_tilt {carry_tilt_deg:.1}°"));
        }
        if after_tilt_deg > lv.max_tilt_deg {
            tags.push(format!("tilt {after_tilt_deg:.1}°"));
        }
        if shove_mm > lv.max_shove_clean_mm {
            tags.push(format!("shoved {shove_mm:.1}mm"));
        }
        if self_pen_mm > lv.max_self_pen_mm {
            tags.push(format!("pen {self_pen_mm:.1}mm"));
        }
        if joint_gap_mm > lv.max_joint_gap_mm {
            tags.push(format!("gap {joint_gap_mm:.2}mm"));
        }
        if !settled {
            tags.push("unsettled".to_string());
        }

        let has_valid_grip = has_grip
            && audit.min_thumb_pad_dot >= 0.30
            && audit.min_finger_pad_dot >= 0.30;

        let grade = if peak_lift_mm < 10.0 || (peak_lift_mm < lv.min_lift_mm && !has_valid_grip) {
            Grade::NoGrip
        } else if peak_lift_mm < lv.min_lift_mm {
            Grade::Gripped
        } else if audit.dropped_in_carry || place_err_mm > 80.0 {
            Grade::Dropped
        } else if after_tilt_deg > 25.0 || place_err_mm > lv.max_place_clean_mm || !settled {
            Grade::Misplaced
        } else if carry_slip_mm > lv.max_carry_slip_mm || shove_mm > lv.max_shove_clean_mm || bad_pad || bad_sim {
            Grade::Slipped
        } else if carry_tilt_deg > lv.max_carry_tilt_deg || after_tilt_deg > lv.max_tilt_deg {
            Grade::Tilted
        } else {
            Grade::Clean
        };

        Self {
            name,
            approach,
            later_edge,
            mass_g,
            mode,
            grade,
            peak_lift_mm,
            place_err_mm,
            after_tilt_deg,
            carry_slip_mm,
            carry_tilt_deg,
            settled,
            shove_mm,
            self_pen_mm,
            joint_gap_mm,
            thumb_dot: audit.min_thumb_pad_dot,
            finger_dot: audit.min_finger_pad_dot,
            worst_pair: audit.worst_self_pair.clone(),
            reason: tags.join(", "),
        }
    }
}
