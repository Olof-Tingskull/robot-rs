//! Persistent Object-Memory / Verified Grip Recipe Database (`robot/config/recipes.json`).
//!
//! Every verified grasp is stored by its physical descriptor (`shape`, `size_mm`, `standing`,
//! `weight_g`, `approach`) — never matched by name when generalizing to a new object.
//! - Seen exact object ID before → replay its saved recipe immediately (zero AI needed).
//! - New object → call [`RecipeDb::find_similar`] to start from the closest verified physics match.

use std::fs;
use std::path::Path;

use math::{Quat, Real, Vec3};
use serde::{Deserialize, Serialize};

use crate::grip::{ApproachKind, GraspPlan, GripConfig};
use crate::thing::{ThingShape, ThingSpec};

pub const DEFAULT_RECIPES_JSON: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/config/recipes.json");

/// A reusable, verified grasp recipe for one physical object ID.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct GripRecipe {
    pub id: String,
    pub shape: String,
    pub size_mm: Vec<f64>,
    pub standing: bool,
    pub weight_g: f64,
    /// `"side"` or `"above"`.
    pub approach: String,
    /// `"claw"`, `"fingers_1st"`, or `"above_pinch"`.
    pub mode: String,
    /// Wrist pitch angle around Y (deg) for `above`, ignored for `side`.
    pub pitch_deg: f64,
    /// Horizontal object offset relative to wrist frame X (m).
    pub obj_offset_x_m: f64,
    /// Horizontal object offset relative to wrist frame Y (m).
    pub obj_offset_y_m: f64,
    /// Grasp wrist height above table Z (m).
    pub wrist_z_m: f64,
    /// Thumb swing angle (deg).
    pub thumb_swing_deg: f64,
    /// Thumb lift angle on approach (deg).
    pub thumb_start_lift_deg: f64,
    /// Lowest thumb lift angle allowed while closing (deg).
    pub thumb_min_lift_deg: f64,
    /// Thumb outer tendon target (0..1).
    pub thumb_bend: f64,
    /// Finger base opening on approach (0..1, for `above`).
    pub above_base_open: f64,
    /// Finger tip curl target during close (0..1, for `above`).
    pub above_tip_close: f64,
    /// Multiplier on planned contact force targets.
    pub squeeze_scale: f64,
    /// Release duration (s) for smooth opening (defaults to `0.70` for legacy recipes).
    #[serde(default = "default_release_s")]
    pub release_s: f64,
    /// Clearance above resting height when releasing (m).
    #[serde(default = "default_place_clear_m")]
    pub place_clear_m: f64,
    /// Solver iterations used when this recipe was verified.
    #[serde(default = "default_iters")]
    pub iters: usize,
    // Verified outcome from full Pick → Carry → Put-Down:
    pub grade: String,
    pub peak_lift_mm: f64,
    pub place_err_mm: f64,
    pub after_tilt_deg: f64,
    pub quality: f64,
    pub note: String,
}

fn default_release_s() -> f64 {
    0.70
}
fn default_place_clear_m() -> f64 {
    0.001
}
fn default_iters() -> usize {
    36
}

impl GripRecipe {
    /// Applies this saved recipe verbatim onto a base `GraspPlan` and `GripConfig`
    /// so `bench_grip --use-recipes` and `sim_tool` replay it identically.
    pub fn apply_to(&self, plan: &mut GraspPlan, cfg: &mut GripConfig) {
        if plan.approach == ApproachKind::Above {
            plan.wrist_quat = Quat::from_axis_angle(Vec3::Y, self.pitch_deg.to_radians());
            plan.above_base_close = self.above_base_open;
            plan.above_tip_close = self.above_tip_close;
        }
        plan.obj_pos.x = self.obj_offset_x_m;
        plan.obj_pos.y = self.obj_offset_y_m;
        let dz = self.wrist_z_m - plan.wrist_grasp.z;
        plan.wrist_grasp.z = self.wrist_z_m;
        plan.wrist_start.z += dz;
        plan.thumb_swing_rad = self.thumb_swing_deg.to_radians();
        plan.thumb_start_rad = self.thumb_start_lift_deg.to_radians();
        plan.thumb_min_rad = self.thumb_min_lift_deg.to_radians();
        plan.thumb_bend = self.thumb_bend;
        plan.target_thumb_n *= self.squeeze_scale;
        plan.target_finger_n *= self.squeeze_scale;
        plan.place_clear_m = self.place_clear_m;
        cfg.timing.release_s = self.release_s;
    }
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct RecipeDb {
    pub recipes: Vec<GripRecipe>,
}

impl RecipeDb {
    pub fn load(path: impl AsRef<Path>) -> Self {
        let p = path.as_ref();
        match fs::read_to_string(p) {
            Ok(text) => serde_json::from_str(&text).unwrap_or_default(),
            Err(_) => Self::default(),
        }
    }

    pub fn save(&self, path: impl AsRef<Path>) -> Result<(), String> {
        let p = path.as_ref();
        if let Some(parent) = p.parent() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("failed to create {}: {e}", parent.display()))?;
        }
        let json = serde_json::to_string_pretty(self)
            .map_err(|e| format!("serialize recipes failed: {e}"))?;
        fs::write(p, json).map_err(|e| format!("write {} failed: {e}", p.display()))
    }

    pub fn upsert(&mut self, recipe: GripRecipe) {
        if let Some(slot) = self.recipes.iter_mut().find(|r| r.id == recipe.id) {
            *slot = recipe;
        } else {
            self.recipes.push(recipe);
        }
    }

    pub fn get(&self, id: &str) -> Option<&GripRecipe> {
        self.recipes.iter().find(|r| r.id == id)
    }

    /// Finds the closest verified recipes purely by physical properties (never by name!).
    /// Returns `(distance, &GripRecipe)` sorted closest-first.
    pub fn find_similar(&self, thing: &ThingSpec, max_results: usize) -> Vec<(Real, &GripRecipe)> {
        let approach = if thing.from_side { "side" } else { "above" };
        let shape_s = shape_label(thing.shape);
        let half = thing.resting_half_extents();
        let w = (half.x.min(half.y) * 2000.0).max(1.0);
        let l = (half.x.max(half.y) * 2000.0).max(1.0);
        let h = (half.z * 2000.0).max(1.0);
        let m = thing.weight_g.max(1.0);

        let mut scored: Vec<(Real, &GripRecipe)> = self
            .recipes
            .iter()
            .filter(|r| r.approach == approach)
            .map(|r| {
                let rh = recipe_half_mm(r);
                let rw = rh.0.min(rh.1).max(1.0);
                let rl = rh.0.max(rh.1).max(1.0);
                let rz = rh.2.max(1.0);
                let rm = r.weight_g.max(1.0);

                // Log-ratio distance on width/height/length/mass + penalties for shape/posture mismatch.
                let dw = (w / rw).ln().abs();
                let dh = (h / rz).ln().abs();
                let dl = (l / rl).ln().abs() * 0.4;
                let dm = (m / rm).ln().abs() * 0.5;
                let ds = if r.shape == shape_s { 0.0 } else { 0.6 };
                let dp = if r.standing == thing.standing { 0.0 } else { 0.5 };
                let dist = dw * 1.4 + dh * 1.2 + dl + dm + ds + dp;
                (dist, r)
            })
            .collect();
        scored.sort_by(|a, b| a.0.total_cmp(&b.0));
        scored.truncate(max_results);
        scored
    }
}

pub fn shape_label(s: ThingShape) -> &'static str {
    match s {
        ThingShape::Cylinder => "cylinder",
        ThingShape::Cuboid => "cuboid",
        ThingShape::Sphere => "sphere",
    }
}

fn recipe_half_mm(r: &GripRecipe) -> (f64, f64, f64) {
    match r.shape.as_str() {
        "cylinder" => {
            let d = r.size_mm.first().copied().unwrap_or(40.0);
            let len = r.size_mm.get(1).copied().unwrap_or(40.0);
            if r.standing {
                (d, d, len)
            } else {
                (d, len, d)
            }
        }
        _ => (
            r.size_mm.first().copied().unwrap_or(40.0),
            r.size_mm.get(1).copied().unwrap_or(40.0),
            r.size_mm.get(2).copied().unwrap_or(40.0),
        ),
    }
}
