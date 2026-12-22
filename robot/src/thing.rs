//! A thing as the robot is told about it: shape, size, how it rests, its weight.

use math::{Real, Vec3};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThingShape {
    Cylinder,
    Cuboid,
    Sphere,
}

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
}

impl ThingSpec {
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
}
