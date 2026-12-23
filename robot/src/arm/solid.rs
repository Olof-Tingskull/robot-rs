//! What is in the robot's way: boxes and round things, and how far a point or a line is from them.

use math::{Quat, Vec3};

/// Something solid, wherever it is just then.
#[derive(Clone, Debug)]
pub struct Solid {
    pub name: String,
    /// The thing it is a part of: a handle's door.
    pub whole: String,
    pub at: Vec3,
    pub turn: Quat,
    pub shape: Shape,
}

#[derive(Clone, Copy, Debug)]
pub enum Shape {
    /// Half its sides.
    Box(Vec3),
    /// Its radius, and half its height along its own z. Rounded at its ends if it is a ball or a capsule: `ends`.
    Round { radius: f64, half: f64, ends: f64 },
    /// Everything under it is solid.
    Floor,
}

impl Solid {
    /// How far a point is from its surface; less than nothing inside.
    pub fn distance(&self, point: Vec3) -> f64 {
        let p = self.turn.conj().rotate(point - self.at);
        let outside = |x: f64, y: f64, z: f64| {
            let out = Vec3::new(x.max(0.0), y.max(0.0), z.max(0.0)).len();
            out + x.max(y).max(z).min(0.0)
        };
        match self.shape {
            Shape::Box(half) => outside(p.x.abs() - half.x, p.y.abs() - half.y, p.z.abs() - half.z),
            Shape::Round { radius, half, ends } if ends > 0.0 => Vec3::new(p.x, p.y, (p.z.abs() - half).max(0.0)).len() - radius,
            Shape::Round { radius, half, .. } => outside(p.x.hypot(p.y) - radius, p.z.abs() - half, f64::MIN),
            Shape::Floor => p.z,
        }
    }

    /// The ball round it all: nothing of it is further from its middle.
    pub fn reach(&self) -> f64 {
        match self.shape {
            Shape::Box(half) => half.len(),
            Shape::Round { radius, half, ends } => if ends > 0.0 { half + radius } else { radius.hypot(half) },
            Shape::Floor => f64::INFINITY,
        }
    }

    /// Whether a line from `a` to `b`, so thick, goes through it.
    pub fn is_crossed(&self, a: Vec3, b: Vec3, thick: f64) -> bool {
        let half = match self.shape {
            Shape::Box(half) => half,
            Shape::Round { radius, half, ends } => Vec3::new(radius, radius, half + ends),
            Shape::Floor => return a.z.min(b.z) < self.at.z,
        };
        let into = self.turn.conj();
        let (from, way) = (into.rotate(a - self.at), into.rotate(b - a));
        let (mut near, mut far): (f64, f64) = (0.0, 1.0);
        for k in 0..3 {
            let (from, way, half) = (from.get(k), way.get(k), half.get(k) + thick);
            if way.abs() < 1e-9 {
                if from.abs() > half {
                    return false;
                }
                continue;
            }
            let (one, two) = ((-half - from) / way, (half - from) / way);
            (near, far) = (near.max(one.min(two)), far.min(one.max(two)));
        }
        near <= far
    }

    /// Points spread over its surface and through it, no further apart than about `apart`: a thing in the hand is looked at so.
    pub fn points(&self, apart: f64) -> Vec<Vec3> {
        let steps = |half: f64| -> Vec<f64> {
            let count = (2.0 * half / apart).ceil().max(1.0) as usize;
            (0..=count).map(|k| half * (2.0 * k as f64 / count as f64 - 1.0)).collect()
        };
        let mut points = Vec::new();
        match self.shape {
            Shape::Box(half) => {
                let (xs, ys, zs) = (steps(half.x), steps(half.y), steps(half.z));
                for &x in &xs {
                    for &y in &ys {
                        points.extend(zs.iter().map(|&z| Vec3::new(x, y, z)));
                    }
                }
                points.retain(|p| p.x.abs() == half.x || p.y.abs() == half.y || p.z.abs() == half.z);
            }
            Shape::Round { radius, half, .. } => {
                let round = (std::f64::consts::TAU * radius / apart).ceil().max(6.0) as usize;
                for z in steps(half) {
                    points.extend((0..round).map(|k| {
                        let angle = std::f64::consts::TAU * k as f64 / round as f64;
                        Vec3::new(radius * angle.cos(), radius * angle.sin(), z)
                    }));
                }
                points.extend([Vec3::new(0.0, 0.0, half), Vec3::new(0.0, 0.0, -half)]);
            }
            Shape::Floor => {}
        }
        points.into_iter().map(|p| self.at + self.turn.rotate(p)).collect()
    }
}
