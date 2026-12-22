//! Shared 3D simulation recording format for `sim-rs` runs and the interactive browser viewer.
//!
//! Every simulation run saves:
//! - `runs/<run_id>/manifest.json` (metadata, version, function, parameters, per-object grades)
//! - `runs/<run_id>/<slug>.json` (compact pose/contact/cable frames for WebGL replay & scrubbing)

use std::fs;
use std::path::Path;
use std::process::Command;
use std::time::{SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};

use sim_rs::body::Shape;
use crate::grade::{Grade, TrialResult};
use crate::bridge::GROUP_HAND;
use math::{Quat, Real, Vec3};
use sim_rs::world::World;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SceneRecording {
    pub title: String,
    pub desc: String,
    pub passed: bool,
    pub metric: String,
    pub frame_dt: f64,
    pub force_scale: f64,
    pub tension_scale: f64,
    pub camera: (f64, f64, f64, [f64; 3]),
    pub bodies: Vec<BodyOut>,
    pub cables: Vec<CableOut>,
    pub frames: Vec<FrameOut>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "lowercase")]
pub enum BodyOut {
    Point {
        #[serde(rename = "static")]
        is_static: bool,
    },
    Plane {
        #[serde(rename = "static")]
        is_static: bool,
        normal: [f64; 3],
        offset: f64,
        extent: f64,
        grid: f64,
    },
    Box {
        #[serde(rename = "static")]
        is_static: bool,
        opaque: bool,
        size: [f64; 3],
        color: String,
    },
    Sphere {
        #[serde(rename = "static")]
        is_static: bool,
        size: [f64; 1],
        color: String,
    },
    Capsule {
        #[serde(rename = "static")]
        is_static: bool,
        size: [f64; 2],
        color: String,
    },
    Cylinder {
        #[serde(rename = "static")]
        is_static: bool,
        size: [f64; 2],
        color: String,
    },
    Ellipsoid {
        #[serde(rename = "static")]
        is_static: bool,
        size: [f64; 3],
        color: String,
    },
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CableOut {
    pub a: usize,
    pub b: usize,
    pub la: [f64; 3],
    pub lb: [f64; 3],
    pub len: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct FeelOut {
    pub th: f64,
    pub fg: f64,
    pub pm: f64,
    pub slip_r: f64,
    pub margin: f64,
    pub v_slip: f64,
    pub w_slip: f64,
    pub bal: f64,
    pub q: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct FrameOut {
    pub t: f64,
    pub energy: f64,
    pub bodies: Vec<BodyPoseOut>,
    pub contacts: Vec<ContactOut>,
    pub tensions: Vec<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feel: Option<FeelOut>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BodyPoseOut {
    pub p: [f64; 3],
    pub q: [f64; 4],
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ContactOut {
    pub p: [f64; 3],
    pub n: [f64; 3],
    #[serde(rename = "fn")]
    pub normal_force: f64,
    pub ft: [f64; 3],
    pub pen: f64,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct RunCounts {
    pub total: usize,
    #[serde(default)]
    pub clean: usize,
    #[serde(default)]
    pub tilted: usize,
    #[serde(default)]
    pub slipped: usize,
    #[serde(default)]
    pub misplaced: usize,
    #[serde(default)]
    pub dropped: usize,
    #[serde(default)]
    pub gripped: usize,
    #[serde(default)]
    pub no_grip: usize,
    // Legacy fields (kept so older manifests deserialize cleanly)
    #[serde(default)]
    pub moves: usize,
    #[serde(default)]
    pub rough: usize,
    #[serde(default)]
    pub lifted: usize,
    #[serde(default)]
    pub fails: usize,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RunEntry {
    pub slug: String,
    pub file: String,
    pub name: String,
    #[serde(default)]
    pub approach: String,
    #[serde(default)]
    pub later_edge: bool,
    pub mass_g: f64,
    pub mode: String,
    pub grade: String,
    pub lifted_mm: f64,
    #[serde(default)]
    pub place_err_mm: f64,
    pub tilt_deg: f64,
    #[serde(default)]
    pub carry_slip_mm: f64,
    #[serde(default)]
    pub carry_tilt_deg: f64,
    #[serde(default = "default_true")]
    pub settled: bool,
    pub shove_mm: f64,
    pub self_pen_mm: f64,
    pub joint_gap_mm: f64,
    pub thumb_dot: f64,
    pub finger_dot: f64,
    pub reason: String,
    pub duration_s: f64,
    pub frames: usize,
}

impl RunEntry {
    pub fn from_trial(slug: String, r: &TrialResult, duration_s: f64, frames: usize) -> Self {
        Self {
            file: format!("{slug}.json"),
            slug,
            name: r.name.clone(),
            approach: r.approach.label().to_string(),
            later_edge: r.later_edge,
            mass_g: r.mass_g,
            mode: r.mode.label().to_string(),
            grade: r.grade.label().to_string(),
            lifted_mm: r1(r.peak_lift_mm),
            place_err_mm: r1(r.place_err_mm),
            tilt_deg: r1(r.after_tilt_deg),
            carry_slip_mm: r1(r.carry_slip_mm),
            carry_tilt_deg: r1(r.carry_tilt_deg),
            settled: r.settled,
            shove_mm: r1(r.shove_mm),
            self_pen_mm: r1(r.self_pen_mm),
            joint_gap_mm: r2(r.joint_gap_mm),
            thumb_dot: r2(r.thumb_dot),
            finger_dot: r2(r.finger_dot),
            reason: r.reason.clone(),
            duration_s: r2(duration_s),
            frames,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RunManifest {
    pub id: String,
    pub created_at: String,
    pub unix_s: u64,
    pub version: String,
    pub function: String,
    pub model: String,
    pub note: String,
    pub params: String,
    pub wall_ms: f64,
    pub counts: RunCounts,
    pub entries: Vec<RunEntry>,
}

fn default_true() -> bool {
    true
}

impl RunCounts {
    pub fn from_trials(results: &[TrialResult]) -> Self {
        let mut c = Self {
            total: results.len(),
            ..Default::default()
        };
        for r in results {
            match r.grade {
                Grade::Clean => c.clean += 1,
                Grade::Tilted => c.tilted += 1,
                Grade::Slipped => c.slipped += 1,
                Grade::Misplaced => c.misplaced += 1,
                Grade::Dropped => c.dropped += 1,
                Grade::Gripped => c.gripped += 1,
                Grade::NoGrip => c.no_grip += 1,
            }
        }
        c
    }
}

#[inline]
fn r1(x: Real) -> f64 {
    (x * 10.0).round() * 0.1
}

#[inline]
fn r2(x: Real) -> f64 {
    (x * 100.0).round() * 0.01
}

#[inline]
fn r4(x: Real) -> f64 {
    (x * 1e4).round() * 1e-4
}

#[inline]
fn r5(x: Real) -> f64 {
    (x * 1e5).round() * 1e-5
}

#[inline]
fn v3_out(v: Vec3) -> [f64; 3] {
    [r4(v.x), r4(v.y), r4(v.z)]
}

#[inline]
fn q_out(q: Quat) -> [f64; 4] {
    [r4(q.w), r4(q.x), r4(q.y), r4(q.z)]
}

/// Captures one replay frame from `world`.
pub fn capture_frame(world: &World, dt: Real, max_contacts: usize) -> FrameOut {
    let bodies = world
        .bodies
        .iter()
        .map(|b| BodyPoseOut {
            p: v3_out(b.pos),
            q: q_out(b.quat),
        })
        .collect();
    let contacts = world
        .debug_contacts(dt)
        .into_iter()
        .take(max_contacts)
        .map(|c| ContactOut {
            p: v3_out(c.point),
            n: v3_out(c.normal),
            normal_force: (c.normal_force * 1e3).round() * 1e-3,
            ft: v3_out(c.friction_force),
            pen: r5(c.penetration),
        })
        .collect();
    let tensions = world
        .cables
        .iter()
        .map(|cab| (cab.tension * 1e3).round() * 1e-3)
        .collect();
    FrameOut {
        t: r4(world.time),
        energy: r5(world.total_energy()),
        bodies,
        contacts,
        tensions,
        feel: None,
    }
}

/// Exports the static body/shape descriptors for `world`.
pub fn export_bodies(world: &World, colors: &[&str]) -> Vec<BodyOut> {
    world
        .bodies
        .iter()
        .enumerate()
        .map(|(i, b)| {
            let color = colors.get(i).copied().unwrap_or("#60a5fa").to_string();
            match b.shape {
                Shape::Point => BodyOut::Point { is_static: true },
                Shape::Plane { normal, offset } => BodyOut::Plane {
                    is_static: true,
                    normal: v3_out(normal),
                    offset: r5(offset),
                    extent: 0.5,
                    grid: 0.05,
                },
                Shape::Box { half } => BodyOut::Box {
                    is_static: b.is_static,
                    opaque: b.group == GROUP_HAND,
                    size: v3_out(half),
                    color,
                },
                Shape::Sphere { radius } => BodyOut::Sphere {
                    is_static: b.is_static,
                    size: [r5(radius)],
                    color,
                },
                Shape::Capsule { radius, half_height } => BodyOut::Capsule {
                    is_static: b.is_static,
                    size: [r5(radius), r5(half_height)],
                    color,
                },
                Shape::Cylinder { radius, half_height } => BodyOut::Cylinder {
                    is_static: b.is_static,
                    size: [r5(radius), r5(half_height)],
                    color,
                },
                Shape::Ellipsoid { radii } => BodyOut::Ellipsoid {
                    is_static: b.is_static,
                    size: v3_out(radii),
                    color,
                },
            }
        })
        .collect()
}

/// Exports cable definitions for `world`.
pub fn export_cables(world: &World) -> Vec<CableOut> {
    world
        .cables
        .iter()
        .map(|cab| CableOut {
            a: cab.a,
            b: cab.b,
            la: v3_out(cab.local_a),
            lb: v3_out(cab.local_b),
            len: r4(cab.rest_length),
        })
        .collect()
}

/// Writes a JSON file cleanly, creating parent directories if needed.
pub fn write_json<T: Serialize>(path: impl AsRef<Path>, value: &T) -> Result<(), String> {
    let p = path.as_ref();
    if let Some(parent) = p.parent() {
        fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create {}: {e}", parent.display()))?;
    }
    let json = serde_json::to_string(value).map_err(|e| format!("json serialize error: {e}"))?;
    fs::write(p, json).map_err(|e| format!("failed to write {}: {e}", p.display()))
}

/// Converts a human label like `"wine bottle"` into `"wine_bottle"`.
pub fn slugify(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut last_us = false;
    for ch in s.chars() {
        let c = ch.to_ascii_lowercase();
        if c.is_ascii_alphanumeric() {
            out.push(c);
            last_us = false;
        } else if !last_us && !out.is_empty() {
            out.push('_');
            last_us = true;
        }
    }
    while out.ends_with('_') {
        out.pop();
    }
    if out.is_empty() {
        "object".to_string()
    } else {
        out
    }
}

/// Formats the current UTC time as `(id_stamp, display_stamp, unix_s)` with zero extra crates.
pub fn now_stamps() -> (String, String, u64) {
    let unix_s = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    let days = (unix_s / 86_400) as i64;
    let secs_of_day = unix_s % 86_400;
    let hour = secs_of_day / 3600;
    let min = (secs_of_day % 3600) / 60;
    let sec = secs_of_day % 60;
    let (y, m, d) = civil_from_days(days);
    (
        format!("{y:04}-{m:02}-{d:02}_{hour:02}-{min:02}-{sec:02}"),
        format!("{y:04}-{m:02}-{d:02} {hour:02}:{min:02}:{sec:02} UTC"),
        unix_s,
    )
}

/// Howard Hinnant's civil-from-days algorithm (days since 1970-01-01).
fn civil_from_days(z: i64) -> (i64, u32, u32) {
    let z = z + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let y = yoe as i64 + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = if m <= 2 { y + 1 } else { y };
    (y, m as u32, d as u32)
}

/// Returns a short version tag (`sim-rs 0.1.0` + short git hash if inside a git repo).
pub fn version_tag() -> String {
    let base = concat!("sim-rs ", env!("CARGO_PKG_VERSION"));
    let out = Command::new("git")
        .args(["rev-parse", "--short", "HEAD"])
        .output();
    match out {
        Ok(o) if o.status.success() => {
            let hash = String::from_utf8_lossy(&o.stdout).trim().to_string();
            if hash.is_empty() {
                base.to_string()
            } else {
                format!("{base} ({hash})")
            }
        }
        _ => base.to_string(),
    }
}
