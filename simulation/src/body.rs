//! Rigid bodies, collision shapes, and surface materials.

use crate::math::{Mat3, Quat, Real, Vec3};

/// Index into `World::bodies`.
pub type BodyId = usize;

/// Primitive collision shapes (all centered at body origin; Capsule/Cylinder aligned to local +Z).
#[derive(Clone, Copy, Debug)]
pub enum Shape {
    /// Non-colliding point used for static rope/cable world anchors.
    Point,
    /// Infinite half-space `{ p : normal · p <= offset }`. Always static.
    Plane { normal: Vec3, offset: Real },
    /// Sphere centered at body origin.
    Sphere { radius: Real },
    /// Axis-aligned box in body frame with half-extents `(hx, hy, hz)`.
    Box { half: Vec3 },
    /// Capsule along local Z axis (`-half_height..=+half_height`) with hemispherical caps of `radius`.
    Capsule { radius: Real, half_height: Real },
    /// Flat-ended cylinder along local Z axis (`-half_height..=+half_height`) with circular caps of `radius`.
    Cylinder { radius: Real, half_height: Real },
    /// Axis-aligned ellipsoid in body frame with semi-axes `(rx, ry, rz)`.
    Ellipsoid { radii: Vec3 },
}

impl Shape {
    /// Bounding sphere radius centered at the body origin (`INFINITY` for planes, `0` for points).
    #[inline]
    pub fn bounding_radius(self) -> Real {
        match self {
            Shape::Point => 0.0,
            Shape::Plane { .. } => Real::INFINITY,
            Shape::Sphere { radius } => radius,
            Shape::Box { half } => half.len(),
            Shape::Capsule { radius, half_height } => half_height + radius,
            Shape::Cylinder { radius, half_height } => {
                (radius * radius + half_height * half_height).sqrt()
            }
            Shape::Ellipsoid { radii } => radii.x.max(radii.y).max(radii.z),
        }
    }

    /// Exact convex support point in **local body space** along unit-or-nonzero direction `dir`.
    #[inline]
    pub fn support_local(self, dir: Vec3) -> Vec3 {
        match self {
            Shape::Point | Shape::Plane { .. } => Vec3::ZERO,
            Shape::Sphere { radius } => dir.normalized_or(Vec3::Z) * radius,
            Shape::Box { half } => Vec3::new(
                if dir.x >= 0.0 { half.x } else { -half.x },
                if dir.y >= 0.0 { half.y } else { -half.y },
                if dir.z >= 0.0 { half.z } else { -half.z },
            ),
            Shape::Capsule { radius, half_height } => {
                let d = dir.normalized_or(Vec3::Z);
                let z = if d.z >= 0.0 { half_height } else { -half_height };
                d * radius + Vec3::new(0.0, 0.0, z)
            }
            Shape::Cylinder { radius, half_height } => {
                let z = if dir.z >= 0.0 { half_height } else { -half_height };
                let r_xy = (dir.x * dir.x + dir.y * dir.y).sqrt();
                if r_xy > 1e-12 {
                    let s = radius / r_xy;
                    Vec3::new(dir.x * s, dir.y * s, z)
                } else {
                    Vec3::new(0.0, 0.0, z)
                }
            }
            Shape::Ellipsoid { radii } => {
                let sx = radii.x * dir.x;
                let sy = radii.y * dir.y;
                let sz = radii.z * dir.z;
                let denom = (sx * sx + sy * sy + sz * sz).sqrt();
                if denom > 1e-12 {
                    Vec3::new(radii.x * sx / denom, radii.y * sy / denom, radii.z * sz / denom)
                } else {
                    Vec3::new(0.0, 0.0, radii.z)
                }
            }
        }
    }
}

/// Nonlinear Hunt-Crossley soft-tissue pad contact model (realistic fingertip skin / *fingerdynor*).
///
/// - **Normal**: semi-implicit Hunt-Crossley `F_n = max(0, stiffness * depth^1.5 * (1 - damping * vn))`
///   — smoothly drops to 0 on touch/release and stays stable even on light 5 g objects at `dt = 1 ms`.
/// - **Depth-coupled tissue friction**: pressing deeper creates a wider Hertzian contact patch
///   `a = sqrt(patch_radius_m * depth)`, growing both **twist** (spin around normal) and **rolling**
///   resistance levers plus viscous shear drag while sliding or rotating inside the soft skin.
#[derive(Clone, Copy, Debug)]
pub struct SoftPad {
    /// Hertzian stiffness in `N / m^1.5` (human fingertip ~1.5 mm at 5 N ≈ 86_000).
    pub stiffness: Real,
    /// Hunt-Crossley velocity damping in `s / m` (typical 0.5–4.0).
    pub damping: Real,
    /// Effective cushion curvature radius `R` (m) used for contact patch `a = sqrt(R * depth)`.
    pub patch_radius_m: Real,
    /// Extra twist-friction multiplier per Hertz patch radius (`twist += gain * mu * 2/3 * a`).
    pub tissue_twist_gain: Real,
    /// Extra rolling-friction multiplier per Hertz patch radius (`roll += gain * a`).
    pub tissue_roll_gain: Real,
    /// Viscous shear damping (s/m) inside indented soft tissue resisting micro-slip & spin.
    pub shear_damping: Real,
}

impl SoftPad {
    /// Approximate human fingertip rubber/skin pad (~1.5 mm indentation under 5 N load).
    pub const FINGERTIP: Self = Self {
        stiffness: 86_000.0,
        damping: 2.0,
        patch_radius_m: 0.010,
        tissue_twist_gain: 1.0,
        tissue_roll_gain: 0.6,
        shear_damping: 0.0,
    };

    /// Grippy, well-damped silicone fingertip cushion with depth-coupled twist/roll resistance
    /// and internal shear damping (stable even on 5 g objects at `dt = 1 ms`).
    pub const SILICONE_GRIP: Self = Self {
        stiffness: 120_000.0,
        damping: 4.0,
        patch_radius_m: 0.012,
        tissue_twist_gain: 1.4,
        tissue_roll_gain: 0.8,
        shear_damping: 2.0,
    };
}

/// Surface contact properties.
#[derive(Clone, Copy, Debug)]
pub struct Material {
    /// Coulomb sliding friction coefficient (dimensionless).
    pub friction: Real,
    /// Coefficient of restitution (0 = inelastic, 1 = perfectly bouncy).
    pub restitution: Real,
    /// Higher priority wins for friction (e.g., rubber glove overrides object friction).
    pub priority: i32,
    /// Optional nonlinear soft pad (e.g., rubber fingertip skin).
    pub soft_pad: Option<SoftPad>,
    /// Twist (spinning around contact normal) resistance length (m; `max_torque = twist * Fn`).
    /// For a pressed fingertip patch of radius `r`, ≈ `(2/3) * r * mu` (e.g., `0.0027 m`).
    pub twist_friction: Real,
    /// Rolling resistance length (m; `max_torque = roll * Fn`).
    /// Stops a rolling sphere/cylinder/egg cleanly on a flat surface (MuJoCo `condim = 6`).
    pub rolling_friction: Real,
}

impl Default for Material {
    fn default() -> Self {
        Self {
            friction: 0.6,
            restitution: 0.0,
            priority: 1,
            soft_pad: None,
            twist_friction: 0.0,
            rolling_friction: 0.0,
        }
    }
}

impl Material {
    /// Convenience constructor with default rigid contact and no twist/rolling resistance.
    pub const fn rigid(friction: Real, restitution: Real) -> Self {
        Self {
            friction,
            restitution,
            priority: 1,
            soft_pad: None,
            twist_friction: 0.0,
            rolling_friction: 0.0,
        }
    }
}

/// Combine two surface materials using priority for friction/twist/roll and max for restitution.
#[inline]
pub fn combine_materials(a: Material, b: Material) -> (Real, Real, Real, Real, Option<SoftPad>) {
    let (friction, twist, roll) = if a.priority > b.priority {
        (a.friction, a.twist_friction, a.rolling_friction)
    } else if b.priority > a.priority {
        (b.friction, b.twist_friction, b.rolling_friction)
    } else {
        (
            (a.friction * b.friction).sqrt(),
            a.twist_friction.max(b.twist_friction),
            a.rolling_friction.max(b.rolling_friction),
        )
    };
    let restitution = a.restitution.max(b.restitution);
    let soft_pad = match (a.soft_pad, b.soft_pad) {
        (Some(pa), Some(pb)) => {
            if a.priority >= b.priority { Some(pa) } else { Some(pb) }
        }
        (Some(pa), None) => Some(pa),
        (None, Some(pb)) => Some(pb),
        (None, None) => None,
    };
    (friction, restitution, twist, roll, soft_pad)
}

/// Single rigid body with flat, copyable state.
#[derive(Clone, Copy, Debug)]
pub struct Body {
    pub pos: Vec3,
    pub quat: Quat,
    pub vel: Vec3,
    pub omega: Vec3,
    pub force: Vec3,
    pub torque: Vec3,

    pub inv_mass: Real,
    /// Diagonal inverse inertia tensor in body frame.
    pub inv_inertia_body: Vec3,
    /// Cached world-space rotation matrix (`quat.to_mat3()`).
    pub rot: Mat3,
    /// Cached world-space inverse inertia tensor (`R * diag(inv_I) * R^T`).
    pub inv_inertia_world: Mat3,

    pub shape: Shape,
    pub material: Material,
    pub is_static: bool,
    pub gravity_scale: Real,
    pub linear_damping: Real,
    pub angular_damping: Real,

    /// Collision filtering bitmask (bodies collide if `(a.group & b.mask) != 0 && (b.group & a.mask) != 0`).
    pub group: u32,
    pub mask: u32,
    /// A shape that is part of another body (a drawer's side, a door's handle): where it sits on it. It goes along, and all that
    /// presses on it presses on the other.
    pub part_of: Option<(BodyId, Vec3, Quat)>,
}

impl Body {
    /// Makes this shape a part of another body, where it is now.
    pub fn fasten(&mut self, id: BodyId, to: &Body) {
        let back = to.quat.conj();
        self.part_of = Some((id, back.rotate(self.pos - to.pos), back.mul(self.quat).normalized()));
    }

    /// Any shape, standing still.
    pub fn still(shape: Shape, pos: Vec3, quat: Quat, material: Material) -> Self {
        let mut b = Self::new_static(shape, material);
        b.pos = pos;
        b.quat = quat.normalized();
        b.sync_inertia();
        b
    }

    /// Creates a static, non-colliding world anchor point (for cables, ropes, and springs).
    pub fn anchor(pos: Vec3) -> Self {
        let mut b = Self::new_static(Shape::Point, Material::default());
        b.pos = pos;
        b.group = 0;
        b.mask = 0;
        b
    }

    /// Creates a massless-like dynamic, non-colliding carrier body for serial hinge DOFs
    /// (e.g. `spread`, `thumb_swing`, and `thumb_lift` hubs inside an articulated hand).
    pub fn carrier(pos: Vec3, quat: Quat, mass: Real, inertia: Real) -> Self {
        assert!(mass > 0.0 && inertia > 0.0);
        let mut b = Self::new_dynamic(
            Shape::Point,
            1.0 / mass,
            Vec3::splat(1.0 / inertia),
            pos,
            quat,
            Material::default(),
        );
        b.gravity_scale = 0.0;
        b.group = 0;
        b.mask = 0;
        b.sync_inertia();
        b
    }

    /// Creates a static plane body `{ p : normal · p <= offset }`.
    pub fn plane(normal: Vec3, offset: Real, material: Material) -> Self {
        let n = normal.normalized_or(Vec3::Z);
        let mut b = Self::new_static(Shape::Plane { normal: n, offset }, material);
        b.pos = n * offset;
        b
    }

    /// Creates a static box body.
    pub fn static_box(half: Vec3, pos: Vec3, quat: Quat, material: Material) -> Self {
        let mut b = Self::new_static(Shape::Box { half }, material);
        b.pos = pos;
        b.quat = quat.normalized();
        b.sync_inertia();
        b
    }

    /// Creates a dynamic sphere with uniform density.
    pub fn dynamic_sphere(radius: Real, mass: Real, pos: Vec3, material: Material) -> Self {
        assert!(radius > 0.0 && mass > 0.0);
        let i = 0.4 * mass * radius * radius;
        let inv_i = 1.0 / i;
        let mut b = Self::new_dynamic(
            Shape::Sphere { radius },
            1.0 / mass,
            Vec3::splat(inv_i),
            pos,
            Quat::IDENTITY,
            material,
        );
        b.sync_inertia();
        b
    }

    /// Creates a dynamic box with uniform density.
    pub fn dynamic_box(
        half: Vec3,
        mass: Real,
        pos: Vec3,
        quat: Quat,
        material: Material,
    ) -> Self {
        assert!(half.x > 0.0 && half.y > 0.0 && half.z > 0.0 && mass > 0.0);
        // Full side lengths: sx = 2*hx, etc. I_x = m/12 * (sy^2 + sz^2) = m/3 * (hy^2 + hz^2)
        let k = mass / 3.0;
        let ix = k * (half.y * half.y + half.z * half.z);
        let iy = k * (half.x * half.x + half.z * half.z);
        let iz = k * (half.x * half.x + half.y * half.y);
        let mut b = Self::new_dynamic(
            Shape::Box { half },
            1.0 / mass,
            Vec3::new(1.0 / ix, 1.0 / iy, 1.0 / iz),
            pos,
            quat,
            material,
        );
        b.sync_inertia();
        b
    }

    /// Creates a dynamic capsule (aligned along local Z) with uniform density.
    pub fn dynamic_capsule(
        radius: Real,
        half_height: Real,
        mass: Real,
        pos: Vec3,
        quat: Quat,
        material: Material,
    ) -> Self {
        assert!(radius > 0.0 && half_height >= 0.0 && mass > 0.0);
        let pi = core::f64::consts::PI;
        let h = 2.0 * half_height;
        let v_cyl = pi * radius * radius * h;
        let v_sph = (4.0 / 3.0) * pi * radius * radius * radius;
        let v_tot = v_cyl + v_sph;
        let m_cyl = mass * (v_cyl / v_tot);
        let m_sph = mass * (v_sph / v_tot);
        let r2 = radius * radius;
        // Exact composite inertia of cylinder + two shifted hemispheres.
        let iz = 0.5 * m_cyl * r2 + 0.4 * m_sph * r2;
        let ix = m_cyl * (3.0 * r2 + h * h) / 12.0
            + m_sph * (0.4 * r2 + half_height * half_height + 0.75 * radius * half_height);
        let mut b = Self::new_dynamic(
            Shape::Capsule { radius, half_height },
            1.0 / mass,
            Vec3::new(1.0 / ix, 1.0 / ix, 1.0 / iz),
            pos,
            quat,
            material,
        );
        b.sync_inertia();
        b
    }

    /// Creates a dynamic flat-ended cylinder (aligned along local Z) with uniform density.
    pub fn dynamic_cylinder(
        radius: Real,
        half_height: Real,
        mass: Real,
        pos: Vec3,
        quat: Quat,
        material: Material,
    ) -> Self {
        assert!(radius > 0.0 && half_height > 0.0 && mass > 0.0);
        let r2 = radius * radius;
        let h = 2.0 * half_height;
        let iz = 0.5 * mass * r2;
        let ix = mass * (3.0 * r2 + h * h) / 12.0;
        let mut b = Self::new_dynamic(
            Shape::Cylinder { radius, half_height },
            1.0 / mass,
            Vec3::new(1.0 / ix, 1.0 / ix, 1.0 / iz),
            pos,
            quat,
            material,
        );
        b.sync_inertia();
        b
    }

    /// Creates a dynamic ellipsoid (semi-axes `radii`) with uniform density.
    pub fn dynamic_ellipsoid(
        radii: Vec3,
        mass: Real,
        pos: Vec3,
        quat: Quat,
        material: Material,
    ) -> Self {
        assert!(radii.x > 0.0 && radii.y > 0.0 && radii.z > 0.0 && mass > 0.0);
        let k = 0.2 * mass;
        let ix = k * (radii.y * radii.y + radii.z * radii.z);
        let iy = k * (radii.x * radii.x + radii.z * radii.z);
        let iz = k * (radii.x * radii.x + radii.y * radii.y);
        let mut b = Self::new_dynamic(
            Shape::Ellipsoid { radii },
            1.0 / mass,
            Vec3::new(1.0 / ix, 1.0 / iy, 1.0 / iz),
            pos,
            quat,
            material,
        );
        b.sync_inertia();
        b
    }

    fn new_static(shape: Shape, material: Material) -> Self {
        Self {
            pos: Vec3::ZERO,
            quat: Quat::IDENTITY,
            vel: Vec3::ZERO,
            omega: Vec3::ZERO,
            force: Vec3::ZERO,
            torque: Vec3::ZERO,
            inv_mass: 0.0,
            inv_inertia_body: Vec3::ZERO,
            rot: Mat3::IDENTITY,
            inv_inertia_world: Mat3::ZERO,
            shape,
            material,
            is_static: true,
            gravity_scale: 0.0,
            linear_damping: 0.0,
            angular_damping: 0.0,
            group: 1,
            mask: u32::MAX,
            part_of: None,
        }
    }

    fn new_dynamic(
        shape: Shape,
        inv_mass: Real,
        inv_inertia_body: Vec3,
        pos: Vec3,
        quat: Quat,
        material: Material,
    ) -> Self {
        Self {
            pos,
            quat: quat.normalized(),
            vel: Vec3::ZERO,
            omega: Vec3::ZERO,
            force: Vec3::ZERO,
            torque: Vec3::ZERO,
            inv_mass,
            inv_inertia_body,
            rot: Mat3::IDENTITY,
            inv_inertia_world: Mat3::ZERO,
            shape,
            material,
            is_static: false,
            gravity_scale: 1.0,
            linear_damping: 0.0,
            angular_damping: 0.0,
            group: 1,
            mask: u32::MAX,
            part_of: None,
        }
    }

    #[inline]
    pub fn mass(&self) -> Real {
        if self.is_static || self.inv_mass == 0.0 {
            Real::INFINITY
        } else {
            1.0 / self.inv_mass
        }
    }

    /// Recomputes cached `rot` and `inv_inertia_world` from `quat`.
    #[inline]
    pub fn sync_inertia(&mut self) {
        self.rot = self.quat.to_mat3();
        if self.is_static {
            self.inv_inertia_world = Mat3::ZERO;
        } else {
            let d = self.inv_inertia_body;
            let r = self.rot;
            let scaled = Mat3::from_cols(r.x * d.x, r.y * d.y, r.z * d.z);
            self.inv_inertia_world = scaled.mul_mat(r.transpose());
        }
    }

    /// Applies a world-space force at the center of mass.
    #[inline]
    pub fn apply_force(&mut self, f: Vec3) {
        if !self.is_static {
            self.force += f;
        }
    }

    /// Applies a world-space force at a world-space point.
    #[inline]
    pub fn apply_force_at_point(&mut self, f: Vec3, world_point: Vec3) {
        if !self.is_static {
            self.force += f;
            self.torque += (world_point - self.pos).cross(f);
        }
    }

    /// Applies a world-space torque.
    #[inline]
    pub fn apply_torque(&mut self, t: Vec3) {
        if !self.is_static {
            self.torque += t;
        }
    }
}
