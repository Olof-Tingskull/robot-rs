//! A thing as the robot is told about it: shape, size, how it rests, its weight. Read from a list of `[[thing]]`.

use std::fs;
use std::path::Path;

use math::{Quat, Real, Vec3};
use serde::Deserialize;

/// Shape kind as defined in `workbench/config/things.toml`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThingShape {
    Cylinder,
    Cuboid,
    Sphere,
}

/// One object entry parsed from `workbench/config/things.toml`.
#[derive(Clone, Debug)]
pub struct ThingSpec {
    pub name: String,
    pub shape: ThingShape,
    /// Raw dimensions in mm.
    pub size_mm: Vec<Real>,
    pub standing: bool,
    pub weight_g: Real,
    pub from_side: bool,
    pub friction: Real,
    pub rolling: Real,
    pub later_edge: bool,
}

#[derive(Deserialize)]
struct ThingsFile {
    #[serde(default)]
    defaults: ThingsDefaults,
    #[serde(default)]
    thing: Vec<RawThing>,
}

#[derive(Deserialize)]
struct ThingsDefaults {
    #[serde(default = "default_friction")]
    friction: Real,
    #[serde(default = "default_rolling")]
    rolling: Real,
}

impl Default for ThingsDefaults {
    fn default() -> Self {
        Self {
            friction: default_friction(),
            rolling: default_rolling(),
        }
    }
}

fn default_friction() -> Real {
    0.6
}
fn default_rolling() -> Real {
    0.01
}

#[derive(Deserialize)]
struct RawThing {
    name: String,
    shape: String,
    size_mm: Vec<Real>,
    rests: Option<String>,
    weight_g: Real,
    from: Option<String>,
    friction: Option<Real>,
    rolling: Option<Real>,
    later: Option<String>,
}

impl ThingSpec {
    /// Parses all `[[thing]]` entries from a TOML file using `serde` + `toml`.
    pub fn load_from_toml(path: impl AsRef<Path>) -> Result<Vec<ThingSpec>, String> {
        let p = path.as_ref();
        let text = fs::read_to_string(p)
            .map_err(|e| format!("failed to read {}: {e}", p.display()))?;
        let file: ThingsFile =
            toml::from_str(&text).map_err(|e| format!("{}: {e}", p.display()))?;

        let mut out = Vec::with_capacity(file.thing.len());
        for raw in file.thing {
            let shape = match raw.shape.as_str() {
                "cylinder" => ThingShape::Cylinder,
                "cuboid" => ThingShape::Cuboid,
                "sphere" => ThingShape::Sphere,
                other => return Err(format!("thing '{}': unknown shape '{other}'", raw.name)),
            };
            out.push(ThingSpec {
                name: raw.name,
                shape,
                size_mm: raw.size_mm,
                standing: raw.rests.as_deref().unwrap_or("standing") == "standing",
                weight_g: raw.weight_g,
                from_side: raw.from.as_deref() == Some("side"),
                friction: raw.friction.unwrap_or(file.defaults.friction),
                rolling: raw.rolling.unwrap_or(file.defaults.rolling),
                later_edge: raw.later.as_deref() == Some("edge"),
            });
        }
        Ok(out)
    }

    /// Resting half-extents `(hx, hy, hz)` in metres as the object sits on the table.
    pub fn resting_half_extents(&self) -> Vec3 {
        match self.shape {
            ThingShape::Cylinder => {
                let r = self.size_mm[0] * 0.0005;
                let hh = self.size_mm[1] * 0.0005;
                if self.standing {
                    Vec3::new(r, r, hh)
                } else {
                    Vec3::new(r, hh, r)
                }
            }
            ThingShape::Cuboid | ThingShape::Sphere => Vec3::new(
                self.size_mm[0] * 0.0005,
                self.size_mm[1] * 0.0005,
                self.size_mm[2] * 0.0005,
            ),
        }
    }

    /// Physically meaningful tilt angle (degrees) between `start_q` and `end_q`:
    /// - True spheres (`sx == sy == sz`): returns `None` (no upright axis; rolling isn't tipping).
    /// - Stretched/flattened ellipsoids: tracks the unique symmetry axis so rolling around
    ///   a banana/egg/gherkin's long axis stays ~0° while flipping end-over-end registers ~90°.
    /// - Standing/lying cylinders & cuboids: tracks local `Z` (axis of cylinder / up of cuboid).
    pub fn measure_tilt_deg(&self, start_q: Quat, end_q: Quat) -> Option<Real> {
        let axis = match self.shape {
            ThingShape::Sphere => {
                let (x, y, z) = (self.size_mm[0], self.size_mm[1], self.size_mm[2]);
                let eq = |a: Real, b: Real| (a - b).abs() <= 0.5;
                if eq(x, y) && eq(y, z) {
                    return None;
                } else if eq(y, z) {
                    Vec3::X
                } else if eq(x, z) {
                    Vec3::Y
                } else {
                    Vec3::Z
                }
            }
            ThingShape::Cylinder | ThingShape::Cuboid => Vec3::Z,
        };
        let a = start_q.rotate(axis);
        let b = end_q.rotate(axis);
        Some(a.dot(b).clamp(-1.0, 1.0).acos().to_degrees())
    }
}
