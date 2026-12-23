//! Narrow-phase collision detection with multi-point contact manifolds.
//!
//! Supported pairs in Step 1:
//! - Plane vs Sphere
//! - Plane vs Box (up to 8 corners, exact multi-point support)
//! - Sphere vs Sphere
//! - Sphere vs Box (exact closest-point + interior fallback)
//! - Box vs Box (15-axis SAT + Sutherland-Hodgman face clipping, reduced to <= 4 points)
//!
//! Every contact normal points **from body A to body B**, and `penetration >= 0` means overlap.

use crate::body::{Body, BodyId, Shape};
use crate::gjk::gjk_epa;
use crate::math::{Mat3, Real, Vec3};

pub const MAX_MANIFOLD_POINTS: usize = 8;

/// Single contact point within a manifold.
#[derive(Clone, Copy, Debug, Default)]
pub struct ContactPoint {
    /// World-space contact point.
    pub point: Vec3,
    /// Unit normal pointing from body A to body B.
    pub normal: Vec3,
    /// Penetration depth (> 0 when overlapping).
    pub penetration: Real,
    /// Deterministic feature identifier used to match warm-start impulses across ticks.
    pub feature_id: u32,
}

/// Contact manifold between a pair of bodies `(a, b)`.
#[derive(Clone, Copy, Debug)]
pub struct Manifold {
    pub a: BodyId,
    pub b: BodyId,
    pub count: usize,
    pub points: [ContactPoint; MAX_MANIFOLD_POINTS],
}

impl Manifold {
    #[inline]
    pub fn new(a: BodyId, b: BodyId) -> Self {
        Self {
            a,
            b,
            count: 0,
            points: [ContactPoint::default(); MAX_MANIFOLD_POINTS],
        }
    }

    #[inline]
    pub fn push(&mut self, p: ContactPoint) {
        if self.count < MAX_MANIFOLD_POINTS {
            self.points[self.count] = p;
            self.count += 1;
        }
    }

    #[inline]
    pub fn flip_normal(&mut self) {
        for p in &mut self.points[..self.count] {
            p.normal = -p.normal;
        }
    }
}

/// Detects contacts between bodies `a` and `b`. Returns `None` if separated.
pub fn collide(id_a: BodyId, a: &Body, id_b: BodyId, b: &Body) -> Option<Manifold> {
    // Well inside a flat top is as on a floor, and the floor's sums are the most exact.
    if let Some(floor) = top_under(a, b) {
        return collide(id_a, &floor, id_b, b);
    }
    if let Some(floor) = top_under(b, a) {
        return collide(id_a, a, id_b, &floor);
    }
    let mut m = Manifold::new(id_a, id_b);
    let hit = match (a.shape, b.shape) {
        (Shape::Point, _) | (_, Shape::Point) => false,
        (Shape::Plane { .. }, Shape::Plane { .. }) => false,
        (Shape::Plane { normal, offset }, Shape::Sphere { radius }) => {
            plane_sphere(normal, offset, b.pos, radius, &mut m)
        }
        (Shape::Sphere { radius }, Shape::Plane { normal, offset }) => {
            let h = plane_sphere(normal, offset, a.pos, radius, &mut m);
            m.flip_normal();
            h
        }
        (Shape::Plane { normal, offset }, Shape::Box { half }) => {
            plane_box(normal, offset, b.pos, b.rot, half, &mut m)
        }
        (Shape::Box { half }, Shape::Plane { normal, offset }) => {
            let h = plane_box(normal, offset, a.pos, a.rot, half, &mut m);
            m.flip_normal();
            h
        }
        (Shape::Sphere { radius: ra }, Shape::Sphere { radius: rb }) => {
            sphere_sphere(a.pos, ra, b.pos, rb, &mut m)
        }
        (Shape::Sphere { radius }, Shape::Box { half }) => {
            sphere_box(a.pos, radius, b.pos, b.rot, half, &mut m)
        }
        (Shape::Box { half }, Shape::Sphere { radius }) => {
            let h = sphere_box(b.pos, radius, a.pos, a.rot, half, &mut m);
            m.flip_normal();
            h
        }
        (Shape::Box { half: ha }, Shape::Box { half: hb }) => {
            box_box(a.pos, a.rot, ha, b.pos, b.rot, hb, &mut m)
        }
        (Shape::Plane { normal, offset }, Shape::Capsule { radius, half_height }) => {
            plane_capsule(normal, offset, b.pos, b.rot, radius, half_height, &mut m)
        }
        (Shape::Capsule { radius, half_height }, Shape::Plane { normal, offset }) => {
            let h = plane_capsule(normal, offset, a.pos, a.rot, radius, half_height, &mut m);
            m.flip_normal();
            h
        }
        (Shape::Plane { normal, offset }, Shape::Cylinder { radius, half_height }) => {
            plane_cylinder(normal, offset, b.pos, b.rot, radius, half_height, &mut m)
        }
        (Shape::Cylinder { radius, half_height }, Shape::Plane { normal, offset }) => {
            let h = plane_cylinder(normal, offset, a.pos, a.rot, radius, half_height, &mut m);
            m.flip_normal();
            h
        }
        (Shape::Plane { normal, offset }, Shape::Ellipsoid { radii }) => {
            plane_ellipsoid(normal, offset, b.pos, b.rot, radii, &mut m)
        }
        (Shape::Ellipsoid { radii }, Shape::Plane { normal, offset }) => {
            let h = plane_ellipsoid(normal, offset, a.pos, a.rot, radii, &mut m);
            m.flip_normal();
            h
        }
        (Shape::Sphere { radius: rs }, Shape::Capsule { radius: rc, half_height }) => {
            sphere_capsule(a.pos, rs, b.pos, b.rot, rc, half_height, &mut m)
        }
        (Shape::Capsule { radius: rc, half_height }, Shape::Sphere { radius: rs }) => {
            let h = sphere_capsule(b.pos, rs, a.pos, a.rot, rc, half_height, &mut m);
            m.flip_normal();
            h
        }
        (
            Shape::Capsule { radius: ra, half_height: ha },
            Shape::Capsule { radius: rb, half_height: hb },
        ) => capsule_capsule(a.pos, a.rot, ra, ha, b.pos, b.rot, rb, hb, &mut m),
        (Shape::Sphere { radius: rs }, Shape::Cylinder { radius: rc, half_height }) => {
            sphere_cylinder(a.pos, rs, b.pos, b.rot, rc, half_height, &mut m)
        }
        (Shape::Cylinder { radius: rc, half_height }, Shape::Sphere { radius: rs }) => {
            let h = sphere_cylinder(b.pos, rs, a.pos, a.rot, rc, half_height, &mut m);
            m.flip_normal();
            h
        }
        (Shape::Box { half }, Shape::Cylinder { radius, half_height }) => {
            box_cylinder(a, b, half, radius, half_height, &mut m)
        }
        (Shape::Cylinder { radius, half_height }, Shape::Box { half }) => {
            let h = box_cylinder(b, a, half, radius, half_height, &mut m);
            m.flip_normal();
            h
        }
        (Shape::Cylinder { .. }, Shape::Cylinder { .. }) => {
            let (za, zb) = (a.rot.z, b.rot.z);
            flat_on_flat(a, za, b, zb, &mut m).unwrap_or_else(|| convex_gjk(a, b, &mut m))
        }
        // Remaining curved convex pairs: exact 3D GJK + EPA.
        _ => convex_gjk(a, b, &mut m),
    };
    if hit && m.count > 0 { Some(m) } else { None }
}

/// The top of a table as if it had no edges, if all of the other thing is over it.
fn top_under(table: &Body, thing: &Body) -> Option<Body> {
    let far = match table.shape {
        Shape::Box { .. } | Shape::Cylinder { .. } if !matches!(thing.shape, Shape::Plane { .. } | Shape::Point) => thing.shape.bounding_radius(),
        _ => return None,
    };
    let at = table.rot.mul_transpose_vec(thing.pos - table.pos);
    let (high, is_inside) = match table.shape {
        Shape::Box { half } => (half.z, at.x.abs() + far < half.x && at.y.abs() + far < half.y),
        Shape::Cylinder { radius, half_height } => (half_height, at.x.hypot(at.y) + far < radius),
        _ => return None,
    };
    if !is_inside || at.z.abs() <= high {
        return None;
    }
    let normal = table.rot.z * at.z.signum();
    Some(Body::plane(normal, normal.dot(table.pos) + high, table.material))
}

/// Plane (A) vs Sphere (B). Plane normal points outward from half-space (from A into B).
fn plane_sphere(normal: Vec3, offset: Real, center: Vec3, radius: Real, out: &mut Manifold) -> bool {
    let dist = normal.dot(center) - offset;
    let pen = radius - dist;
    if pen < 0.0 {
        return false;
    }
    let point = center - normal * (dist + 0.5 * pen);
    out.push(ContactPoint {
        point,
        normal,
        penetration: pen,
        feature_id: 1,
    });
    true
}

/// Plane (A) vs Box (B). Checks all 8 corners for a crisp, rock-solid resting manifold.
fn plane_box(
    normal: Vec3,
    offset: Real,
    pos: Vec3,
    rot: Mat3,
    half: Vec3,
    out: &mut Manifold,
) -> bool {
    let mut hit = false;
    for i in 0..8u32 {
        let sx = if (i & 1) == 0 { -half.x } else { half.x };
        let sy = if (i & 2) == 0 { -half.y } else { half.y };
        let sz = if (i & 4) == 0 { -half.z } else { half.z };
        let corner = pos + rot.mul_vec(Vec3::new(sx, sy, sz));
        let dist = normal.dot(corner) - offset;
        if dist <= 0.0 {
            out.push(ContactPoint {
                point: corner - normal * (0.5 * dist),
                normal,
                penetration: -dist,
                feature_id: 100 + i,
            });
            hit = true;
        }
    }
    hit
}

/// Sphere (A) vs Sphere (B).
fn sphere_sphere(pa: Vec3, ra: Real, pb: Vec3, rb: Real, out: &mut Manifold) -> bool {
    let d = pb - pa;
    let dist_sq = d.len_sq();
    let r_sum = ra + rb;
    if dist_sq > r_sum * r_sum {
        return false;
    }
    let dist = dist_sq.sqrt();
    let normal = if dist > 1e-12 { d * (1.0 / dist) } else { Vec3::Z };
    let pen = r_sum - dist;
    out.push(ContactPoint {
        point: pa + normal * (ra - 0.5 * pen),
        normal,
        penetration: pen,
        feature_id: 2,
    });
    true
}

/// Sphere (A) vs Box (B). Normal points from Sphere (A) to Box (B).
fn sphere_box(
    ps: Vec3,
    radius: Real,
    pb: Vec3,
    rb: Mat3,
    half: Vec3,
    out: &mut Manifold,
) -> bool {
    let local = rb.mul_transpose_vec(ps - pb);
    let clamped = local.clamp(-half, half);
    let diff = local - clamped;
    let dist_sq = diff.len_sq();

    if dist_sq > radius * radius {
        return false;
    }

    if dist_sq > 1e-18 {
        let dist = dist_sq.sqrt();
        // Normal from box to sphere in world space -> negate so it points A(sphere) -> B(box).
        let n_box_to_sphere = rb.mul_vec(diff * (1.0 / dist));
        let pen = radius - dist;
        let p_box = pb + rb.mul_vec(clamped);
        out.push(ContactPoint {
            point: p_box + n_box_to_sphere * (0.5 * pen),
            normal: -n_box_to_sphere,
            penetration: pen,
            feature_id: 3,
        });
    } else {
        // Sphere center is inside the box: push out along nearest face.
        let mut best_axis = 0;
        let mut best_pen = Real::INFINITY;
        let mut sign = 1.0;
        for axis in 0..3 {
            let h = half.get(axis);
            let l = local.get(axis);
            let p_pos = h - l;
            let p_neg = h + l;
            if p_pos < best_pen {
                best_pen = p_pos;
                best_axis = axis;
                sign = 1.0;
            }
            if p_neg < best_pen {
                best_pen = p_neg;
                best_axis = axis;
                sign = -1.0;
            }
        }
        let n_box_to_sphere = rb.col(best_axis) * sign;
        out.push(ContactPoint {
            point: ps,
            normal: -n_box_to_sphere,
            penetration: radius + best_pen,
            feature_id: 4 + best_axis as u32,
        });
    }
    true
}

/// Box (A) vs Box (B) using 15-axis SAT and Sutherland-Hodgman face clipping.
fn box_box(
    pa: Vec3,
    ra: Mat3,
    ha: Vec3,
    pb: Vec3,
    rb: Mat3,
    hb: Vec3,
    out: &mut Manifold,
) -> bool {
    let t = pb - pa;

    // Rotation matrix expressing B's axes in A's frame: r_ij = A_i · B_j.
    let mut r = [[0.0 as Real; 3]; 3];
    let mut abs_r = [[0.0 as Real; 3]; 3];
    const EPS: Real = 1e-6;

    for i in 0..3 {
        let ai = ra.col(i);
        for j in 0..3 {
            let v = ai.dot(rb.col(j));
            r[i][j] = v;
            abs_r[i][j] = v.abs() + EPS;
        }
    }

    let t_a = Vec3::new(t.dot(ra.x), t.dot(ra.y), t.dot(ra.z));

    let mut min_pen = Real::INFINITY;
    let mut best_axis: i32 = -1;
    let mut best_normal = Vec3::Z;

    // Track face axes separately so we prefer faces over near-tie edges (classic stability rule).
    let mut min_face_pen = Real::INFINITY;
    let mut best_face_axis: i32 = -1;
    let mut best_face_normal = Vec3::Z;

    // 1. Face axes of A (0..3)
    for i in 0..3 {
        let proj_a = ha.get(i);
        let proj_b = hb.x * abs_r[i][0] + hb.y * abs_r[i][1] + hb.z * abs_r[i][2];
        let d = t_a.get(i);
        let pen = proj_a + proj_b - d.abs();
        if pen < 0.0 {
            return false;
        }
        if pen < min_face_pen {
            min_face_pen = pen;
            best_face_axis = i as i32;
            best_face_normal = if d >= 0.0 { ra.col(i) } else { -ra.col(i) };
        }
    }

    // 2. Face axes of B (3..6)
    for j in 0..3 {
        let proj_a = ha.x * abs_r[0][j] + ha.y * abs_r[1][j] + ha.z * abs_r[2][j];
        let proj_b = hb.get(j);
        let d = t.dot(rb.col(j));
        let pen = proj_a + proj_b - d.abs();
        if pen < 0.0 {
            return false;
        }
        if pen < min_face_pen {
            min_face_pen = pen;
            best_face_axis = 3 + j as i32;
            best_face_normal = if d >= 0.0 { rb.col(j) } else { -rb.col(j) };
        }
    }

    // 3. Edge-edge cross axes (6..15)
    for i in 0..3 {
        let i1 = (i + 1) % 3;
        let i2 = (i + 2) % 3;
        for j in 0..3 {
            let j1 = (j + 1) % 3;
            let j2 = (j + 2) % 3;
            let axis = ra.col(i).cross(rb.col(j));
            let len_sq = axis.len_sq();
            if len_sq < 1e-10 {
                continue; // Parallel edges already covered by face axes.
            }
            let proj_a = ha.get(i1) * abs_r[i2][j] + ha.get(i2) * abs_r[i1][j];
            let proj_b = hb.get(j1) * abs_r[i][j2] + hb.get(j2) * abs_r[i][j1];
            let d = (t_a.get(i2) * r[i1][j] - t_a.get(i1) * r[i2][j]).abs();
            let inv_len = 1.0 / len_sq.sqrt();
            let pen = (proj_a + proj_b - d) * inv_len;
            if pen < 0.0 {
                return false;
            }
            if pen < min_pen {
                min_pen = pen;
                best_axis = 6 + (i * 3 + j) as i32;
                let mut n = axis * inv_len;
                if n.dot(t) < 0.0 {
                    n = -n;
                }
                best_normal = n;
            }
        }
    }

    // Prefer a face axis unless an edge axis is significantly shallower.
    const FACE_BIAS_REL: Real = 0.95;
    const FACE_BIAS_ABS: Real = 0.0005;
    if best_axis < 0 || min_face_pen <= min_pen * (1.0 / FACE_BIAS_REL) + FACE_BIAS_ABS {
        best_axis = best_face_axis;
        best_normal = best_face_normal;
    }

    if best_axis < 6 {
        // Face-face contact manifold via Sutherland-Hodgman polygon clipping.
        let flip = best_axis >= 3;
        let (ref_pos, ref_rot, ref_half, inc_pos, inc_rot, inc_half, ref_normal) = if !flip {
            (pa, ra, ha, pb, rb, hb, best_normal)
        } else {
            (pb, rb, hb, pa, ra, ha, -best_normal)
        };

        let ref_axis = if !flip {
            best_axis as usize
        } else {
            (best_axis - 3) as usize
        };
        let u_axis = (ref_axis + 1) % 3;
        let v_axis = (ref_axis + 2) % 3;
        let u_dir = ref_rot.col(u_axis);
        let v_dir = ref_rot.col(v_axis);
        let u_ext = ref_half.get(u_axis);
        let v_ext = ref_half.get(v_axis);
        let ref_center = ref_pos + ref_normal * ref_half.get(ref_axis);

        // Pick incident face most anti-parallel to ref_normal.
        let mut inc_axis = 0;
        let mut inc_sign = 1.0;
        let mut min_dot = Real::INFINITY;
        for k in 0..3 {
            let d = ref_normal.dot(inc_rot.col(k));
            if d < min_dot {
                min_dot = d;
                inc_axis = k;
                inc_sign = 1.0;
            }
            if -d < min_dot {
                min_dot = -d;
                inc_axis = k;
                inc_sign = -1.0;
            }
        }

        let inc_n = inc_rot.col(inc_axis) * inc_sign;
        let iu = (inc_axis + 1) % 3;
        let iv = (inc_axis + 2) % 3;
        let iu_vec = inc_rot.col(iu) * inc_half.get(iu);
        let iv_vec = inc_rot.col(iv) * inc_half.get(iv);
        let inc_center = inc_pos + inc_n * inc_half.get(inc_axis);

        // Build incident quad vertices (up to 8 after clipping).
        let mut cur = [Vec3::ZERO; 8];
        cur[0] = inc_center - iu_vec - iv_vec;
        cur[1] = inc_center + iu_vec - iv_vec;
        cur[2] = inc_center + iu_vec + iv_vec;
        cur[3] = inc_center - iu_vec + iv_vec;
        let mut buf = [Vec3::ZERO; 8];

        // Clip against the 4 side planes of the reference face.
        let ref_u_d = u_dir.dot(ref_center);
        let ref_v_d = v_dir.dot(ref_center);
        let mut n_poly = 4;
        n_poly = clip_poly(&cur, n_poly, -u_dir, -(ref_u_d - u_ext), &mut buf);
        n_poly = clip_poly(&buf, n_poly, u_dir, ref_u_d + u_ext, &mut cur);
        n_poly = clip_poly(&cur, n_poly, -v_dir, -(ref_v_d - v_ext), &mut buf);
        n_poly = clip_poly(&buf, n_poly, v_dir, ref_v_d + v_ext, &mut cur);

        let ref_d = ref_normal.dot(ref_center);
        let mut kept: [(Vec3, Real, u32); 8] = [(Vec3::ZERO, 0.0, 0); 8];
        let mut n_kept = 0;

        for (idx, &p) in cur[..n_poly].iter().enumerate() {
            let sep = ref_normal.dot(p) - ref_d;
            if sep <= 1e-6 {
                let pen = (-sep).max(0.0);
                // Deterministic spatial ID in reference face plane reduces jitter in warm-starting.
                let lu = u_dir.dot(p - ref_center);
                let lv = v_dir.dot(p - ref_center);
                let fid = face_feature_id(best_axis as u32, lu, lv, idx as u32);
                kept[n_kept] = (p + ref_normal * (0.5 * pen), pen, fid);
                n_kept += 1;
            }
        }

        if n_kept == 0 {
            return false;
        }

        // Keep up to 4 points (deepest first, or spread out when >4).
        if n_kept <= 4 {
            for &(point, pen, fid) in &kept[..n_kept] {
                out.push(ContactPoint {
                    point,
                    normal: best_normal,
                    penetration: pen,
                    feature_id: fid,
                });
            }
        } else {
            reduce_to_four(&kept[..n_kept], best_normal, out);
        }
        true
    } else {
        // Edge-edge contact: find closest points between the two supporting edges.
        let edge_idx = (best_axis - 6) as usize;
        let i = edge_idx / 3;
        let j = edge_idx % 3;

        let dir_a = ra.col(i);
        let dir_b = rb.col(j);

        let mut p_a = pa;
        let mut p_b = pb;
        for k in 0..3 {
            if k != i {
                let s = if ra.col(k).dot(best_normal) >= 0.0 { 1.0 } else { -1.0 };
                p_a += ra.col(k) * (ha.get(k) * s);
            }
            if k != j {
                let s = if rb.col(k).dot(best_normal) <= 0.0 { 1.0 } else { -1.0 };
                p_b += rb.col(k) * (hb.get(k) * s);
            }
        }

        let (c_a, c_b) = closest_points_on_segments(p_a, dir_a, ha.get(i), p_b, dir_b, hb.get(j));
        out.push(ContactPoint {
            point: (c_a + c_b) * 0.5,
            normal: best_normal,
            penetration: min_pen,
            feature_id: 1000 + edge_idx as u32,
        });
        true
    }
}

/// Clips a convex polygon against the half-space `normal · p <= offset`.
fn clip_poly(input: &[Vec3; 8], count: usize, normal: Vec3, offset: Real, output: &mut [Vec3; 8]) -> usize {
    if count == 0 {
        return 0;
    }
    let mut out_n = 0;
    let mut prev = input[count - 1];
    let mut prev_d = normal.dot(prev) - offset;

    for &cur in &input[..count] {
        let cur_d = normal.dot(cur) - offset;
        let prev_in = prev_d <= 0.0;
        let cur_in = cur_d <= 0.0;

        if prev_in != cur_in {
            let denom = prev_d - cur_d;
            if denom.abs() > 1e-12 && out_n < 8 {
                let t = prev_d / denom;
                output[out_n] = prev + (cur - prev) * t;
                out_n += 1;
            }
        }
        if cur_in && out_n < 8 {
            output[out_n] = cur;
            out_n += 1;
        }
        prev = cur;
        prev_d = cur_d;
    }
    out_n
}

/// Quantized feature ID inside a reference face so warm-starting stays smooth.
#[inline]
fn face_feature_id(axis: u32, u: Real, v: Real, _idx: u32) -> u32 {
    // 1 mm grid bucket (wraps safely, deterministic)
    let qu = ((u * 1000.0).round() as i32 & 0x7FF) as u32;
    let qv = ((v * 1000.0).round() as i32 & 0x7FF) as u32;
    (200 + axis) << 22 | (qu << 11) | qv
}

/// Picks 4 well-spread points starting from the deepest point.
fn reduce_to_four(pts: &[(Vec3, Real, u32)], normal: Vec3, out: &mut Manifold) {
    let mut i0 = 0;
    for i in 1..pts.len() {
        if pts[i].1 > pts[i0].1 {
            i0 = i;
        }
    }
    let mut i1 = i0;
    let mut best = -1.0;
    for i in 0..pts.len() {
        let d = (pts[i].0 - pts[i0].0).len_sq();
        if d > best {
            best = d;
            i1 = i;
        }
    }
    let mut i2 = i0;
    let mut best_area = -1.0;
    let e01 = pts[i1].0 - pts[i0].0;
    for i in 0..pts.len() {
        if i == i0 || i == i1 {
            continue;
        }
        let area = e01.cross(pts[i].0 - pts[i0].0).len_sq();
        if area > best_area {
            best_area = area;
            i2 = i;
        }
    }
    let mut i3 = i0;
    let mut best_d = -1.0;
    let tri_n = (pts[i1].0 - pts[i0].0).cross(pts[i2].0 - pts[i0].0);
    for i in 0..pts.len() {
        if i == i0 || i == i1 || i == i2 {
            continue;
        }
        // Pick point furthest from triangle or maximizing distance sum.
        let s = tri_n.dot(pts[i].0 - pts[i0].0).abs()
            + (pts[i].0 - pts[i0].0).len()
            + (pts[i].0 - pts[i1].0).len()
            + (pts[i].0 - pts[i2].0).len();
        if s > best_d {
            best_d = s;
            i3 = i;
        }
    }
    for idx in [i0, i1, i2, i3] {
        out.push(ContactPoint {
            point: pts[idx].0,
            normal,
            penetration: pts[idx].1,
            feature_id: pts[idx].2,
        });
    }
}

/// Closest points on two finite segments centered at `c1, c2` with unit dirs `d1, d2` and half-lengths `h1, h2`.
fn closest_points_on_segments(
    c1: Vec3,
    d1: Vec3,
    h1: Real,
    c2: Vec3,
    d2: Vec3,
    h2: Real,
) -> (Vec3, Vec3) {
    let r = c1 - c2;
    let b = d1.dot(d2);
    let denom = 1.0 - b * b;
    let c = d1.dot(r);
    let f = d2.dot(r);

    let mut s = if denom.abs() > 1e-12 {
        ((b * f - c) / denom).clamp(-h1, h1)
    } else {
        0.0
    };
    let t = (b * s + f).clamp(-h2, h2);
    s = (b * t - c).clamp(-h1, h1);
    (c1 + d1 * s, c2 + d2 * t)
}

/// Plane (A) vs Capsule (B). Checks both segment endpoints for stable lying support.
fn plane_capsule(
    normal: Vec3,
    offset: Real,
    pos: Vec3,
    rot: Mat3,
    radius: Real,
    half_height: Real,
    out: &mut Manifold,
) -> bool {
    let axis = rot.z;
    let mut hit = false;
    for (i, sign) in [(-1.0, 0u32), (1.0, 1u32)].iter().enumerate() {
        let end = pos + axis * (sign.0 * half_height);
        let dist = normal.dot(end) - offset;
        let pen = radius - dist;
        if pen >= 0.0 {
            out.push(ContactPoint {
                point: end - normal * (dist + 0.5 * pen),
                normal,
                penetration: pen,
                feature_id: 2000 + i as u32,
            });
            hit = true;
        }
    }
    hit
}

/// Plane (A) vs flat-ended Cylinder (B).
/// Emits 4 rim points when standing flat, 2 side-line points when lying flat,
/// or the exact deepest rim point when tilted.
fn plane_cylinder(
    normal: Vec3,
    offset: Real,
    pos: Vec3,
    rot: Mat3,
    radius: Real,
    half_height: Real,
    out: &mut Manifold,
) -> bool {
    let axis = rot.z;
    let align = axis.dot(normal);

    if align.abs() > 0.99 {
        // Standing flat on a circular cap: 4 evenly spaced rim points for rock-solid rest.
        let cap_sign = if align > 0.0 { -1.0 } else { 1.0 };
        let cap_center = pos + axis * (cap_sign * half_height);
        let cap_dist = normal.dot(cap_center) - offset;
        if cap_dist > 0.0 {
            return false;
        }
        let u = rot.x;
        let v = rot.y;
        let dirs = [u, -u, v, -v];
        let mut hit = false;
        for (i, d) in dirs.iter().enumerate() {
            let p = cap_center + *d * radius;
            let dist = normal.dot(p) - offset;
            if dist <= 0.0 {
                out.push(ContactPoint {
                    point: p - normal * (0.5 * dist),
                    normal,
                    penetration: -dist,
                    feature_id: 2100 + i as u32,
                });
                hit = true;
            }
        }
        return hit;
    }

    if align.abs() < 0.05 {
        // Lying nearly flat on its round side: 2 contact points along the bottom line.
        let side = (-normal + axis * align).normalized_or(-normal);
        let mut hit = false;
        for (i, s) in [-1.0_f64, 1.0_f64].iter().enumerate() {
            let p = pos + axis * (*s * half_height) + side * radius;
            let dist = normal.dot(p) - offset;
            if dist <= 0.0 {
                out.push(ContactPoint {
                    point: p - normal * (0.5 * dist),
                    normal,
                    penetration: -dist,
                    feature_id: 2200 + i as u32,
                });
                hit = true;
            }
        }
        return hit;
    }

    // Tilted: exact lowest rim point along -normal (check both caps).
    let mut hit = false;
    let dir_local = rot.mul_transpose_vec(-normal);
    for (i, cap_s) in [-1.0_f64, 1.0_f64].iter().enumerate() {
        let r_xy = (dir_local.x * dir_local.x + dir_local.y * dir_local.y).sqrt();
        let lx = if r_xy > 1e-12 { dir_local.x * radius / r_xy } else { 0.0 };
        let ly = if r_xy > 1e-12 { dir_local.y * radius / r_xy } else { 0.0 };
        let p = pos + rot.mul_vec(Vec3::new(lx, ly, cap_s * half_height));
        let dist = normal.dot(p) - offset;
        if dist <= 0.0 {
            out.push(ContactPoint {
                point: p - normal * (0.5 * dist),
                normal,
                penetration: -dist,
                feature_id: 2300 + i as u32,
            });
            hit = true;
        }
    }
    hit
}

/// Plane (A) vs Ellipsoid (B). Exact analytical support point.
fn plane_ellipsoid(
    normal: Vec3,
    offset: Real,
    pos: Vec3,
    rot: Mat3,
    radii: Vec3,
    out: &mut Manifold,
) -> bool {
    let dir_local = rot.mul_transpose_vec(-normal);
    let support_local = Shape::Ellipsoid { radii }.support_local(dir_local);
    let p = pos + rot.mul_vec(support_local);
    let dist = normal.dot(p) - offset;
    if dist > 0.0 {
        return false;
    }
    out.push(ContactPoint {
        point: p - normal * (0.5 * dist),
        normal,
        penetration: -dist,
        feature_id: 2400,
    });
    true
}

/// Sphere (A) vs Capsule (B).
fn sphere_capsule(
    ps: Vec3,
    rs: Real,
    pc: Vec3,
    rc_mat: Mat3,
    rc: Real,
    half_height: Real,
    out: &mut Manifold,
) -> bool {
    let axis = rc_mat.z;
    let t = (ps - pc).dot(axis).clamp(-half_height, half_height);
    let closest = pc + axis * t;
    sphere_sphere(ps, rs, closest, rc, out)
}

/// Capsule (A) vs Capsule (B).
fn capsule_capsule(
    pa: Vec3,
    ra_mat: Mat3,
    ra: Real,
    ha: Real,
    pb: Vec3,
    rb_mat: Mat3,
    rb: Real,
    hb: Real,
    out: &mut Manifold,
) -> bool {
    let (ca, cb) = closest_points_on_segments(pa, ra_mat.z, ha, pb, rb_mat.z, hb);
    let ok = sphere_sphere(ca, ra, cb, rb, out);
    if ok {
        out.points[0].feature_id = 2500;
    }
    ok
}

/// Sphere (A) vs Cylinder (B). Exact local radial/axial clamp with interior fallback.
fn sphere_cylinder(
    ps: Vec3,
    rs: Real,
    pc: Vec3,
    rc_mat: Mat3,
    rc: Real,
    half_height: Real,
    out: &mut Manifold,
) -> bool {
    let local = rc_mat.mul_transpose_vec(ps - pc);
    let r_xy = (local.x * local.x + local.y * local.y).sqrt();
    let clamped_z = local.z.clamp(-half_height, half_height);
    let (cx, cy) = if r_xy > rc {
        let s = rc / r_xy;
        (local.x * s, local.y * s)
    } else {
        (local.x, local.y)
    };
    let clamped = Vec3::new(cx, cy, clamped_z);
    let diff = local - clamped;
    let dist_sq = diff.len_sq();
    if dist_sq > rs * rs {
        return false;
    }
    if dist_sq > 1e-18 {
        let dist = dist_sq.sqrt();
        let n_cyl_to_sph = rc_mat.mul_vec(diff * (1.0 / dist));
        let pen = rs - dist;
        let p_cyl = pc + rc_mat.mul_vec(clamped);
        out.push(ContactPoint {
            point: p_cyl + n_cyl_to_sph * (0.5 * pen),
            normal: -n_cyl_to_sph,
            penetration: pen,
            feature_id: 2600,
        });
    } else {
        // Sphere center inside cylinder: push out along nearest cap or side.
        let d_side = rc - r_xy;
        let d_top = half_height - local.z;
        let d_bot = half_height + local.z;
        let (n_local, pen) = if d_side <= d_top && d_side <= d_bot {
            let n = if r_xy > 1e-12 {
                Vec3::new(local.x / r_xy, local.y / r_xy, 0.0)
            } else {
                Vec3::X
            };
            (n, rs + d_side)
        } else if d_top <= d_bot {
            (Vec3::Z, rs + d_top)
        } else {
            (-Vec3::Z, rs + d_bot)
        };
        out.push(ContactPoint {
            point: ps,
            normal: -rc_mat.mul_vec(n_local),
            penetration: pen,
            feature_id: 2601,
        });
    }
    true
}

/// Box (A) vs Cylinder (B): uses GJK+EPA for normal/depth, and upgrades flat cap-on-face
/// or side-on-face rests to multi-point manifolds so cans stand rock-solid on boxes and palms.
fn box_cylinder(
    box_body: &Body,
    cyl_body: &Body,
    half: Vec3,
    radius: Real,
    half_height: Real,
    out: &mut Manifold,
) -> bool {
    let Some(hit) = gjk_epa(box_body, cyl_body) else {
        return false;
    };
    let n = hit.normal; // points from box -> cylinder
    // A small box on a wide round top: the rim is then nowhere on the box.
    if radius > half.len() && cyl_body.rot.z.dot(n).abs() > 0.99 {
        if let Some(face) = (0..3).map(|k| box_body.rot.col(k)).find(|way| way.dot(n).abs() > 0.99) {
            if let Some(hit) = flat_on_flat(box_body, face, cyl_body, cyl_body.rot.z, out) {
                return hit;
            }
        }
    }
    let cyl_axis = cyl_body.rot.z;
    let align = cyl_axis.dot(n);

    // Check if the normal aligns with a box face.
    let mut box_face_axis = None;
    for k in 0..3 {
        if box_body.rot.col(k).dot(n).abs() > 0.99 {
            box_face_axis = Some(k);
            break;
        }
    }

    if let Some(k) = box_face_axis {
        let bk = box_body.rot.col(k);
        let b_sign = if bk.dot(n) >= 0.0 { 1.0 } else { -1.0 };
        let fn_box = bk * b_sign;
        let face_offset = fn_box.dot(box_body.pos + fn_box * half.get(k));

        // Clamp helper in the other two box axes so rim points outside the box edge are ignored.
        let u_ax = (k + 1) % 3;
        let v_ax = (k + 2) % 3;
        let bu = box_body.rot.col(u_ax);
        let bv = box_body.rot.col(v_ax);
        let hu = half.get(u_ax);
        let hv = half.get(v_ax);

        let inside_box_face = |p: Vec3| -> bool {
            let d = p - box_body.pos;
            d.dot(bu).abs() <= hu + 1e-4 && d.dot(bv).abs() <= hv + 1e-4
        };

        if align.abs() > 0.99 {
            let cap_sign = if align > 0.0 { -1.0 } else { 1.0 };
            let cap_center = cyl_body.pos + cyl_axis * (cap_sign * half_height);
            let dirs = [cyl_body.rot.x, -cyl_body.rot.x, cyl_body.rot.y, -cyl_body.rot.y];
            let mut added = 0;
            for (i, d) in dirs.iter().enumerate() {
                let p = cap_center + *d * radius;
                if !inside_box_face(p) {
                    continue;
                }
                let dist = fn_box.dot(p) - face_offset;
                if dist <= 1e-4 {
                    let pen = (-dist).max(0.0);
                    out.push(ContactPoint {
                        point: p + fn_box * (0.5 * pen),
                        normal: fn_box,
                        penetration: pen,
                        feature_id: 2700 + i as u32,
                    });
                    added += 1;
                }
            }
            if added > 0 {
                return true;
            }
        } else if align.abs() < 0.05 {
            let side = (-fn_box + cyl_axis * align).normalized_or(-fn_box);
            let mut added = 0;
            for (i, s) in [-1.0_f64, 1.0_f64].iter().enumerate() {
                let p = cyl_body.pos + cyl_axis * (*s * half_height) + side * radius;
                if !inside_box_face(p) {
                    continue;
                }
                let dist = fn_box.dot(p) - face_offset;
                if dist <= 1e-4 {
                    let pen = (-dist).max(0.0);
                    out.push(ContactPoint {
                        point: p + fn_box * (0.5 * pen),
                        normal: fn_box,
                        penetration: pen,
                        feature_id: 2800 + i as u32,
                    });
                    added += 1;
                }
            }
            if added > 0 {
                return true;
            }
        }
    }

    out.push(ContactPoint {
        point: hit.point,
        normal: hit.normal,
        penetration: hit.penetration,
        feature_id: 2900,
    });
    true
}

/// Flat against flat, where at least one of the two is round: a plate on a plate, a book on a round table. `way_a`, `way_b`: the
/// ways their flat faces look. `None`: they do not lie flat on each other, and somebody else has to say.
fn flat_on_flat(a: &Body, way_a: Vec3, b: &Body, way_b: Vec3, out: &mut Manifold) -> Option<bool> {
    const ROUND: usize = 12;
    if way_a.dot(way_b).abs() < 0.99 {
        return None;
    }
    let between = b.pos - a.pos;
    let n = if way_a.dot(between) >= 0.0 { way_a } else { -way_a };
    let back = if way_b.dot(n) >= 0.0 { -way_b } else { way_b };
    let (face_a, face_b) = (face(a, n), face(b, back));
    let middle = |face: &[Vec3]| face.iter().fold(Vec3::ZERO, |sum, p| sum + *p) * (1.0 / face.len() as Real);
    let (top, bottom) = (middle(&face_a), middle(&face_b));
    let deep = (top - bottom).dot(n);
    // Side by side, or too far into each other for it to be the faces that meet.
    let aside = (between - n * between.dot(n)).len();
    let across = |face: &[Vec3], middle: Vec3| (face[0] - middle).len();
    if deep > 0.25 * (across(&face_a, top) + across(&face_b, bottom) - aside).max(0.0) {
        return None;
    }
    if deep < -2e-3 {
        return Some(false);
    }

    // What of A's face lies on B's.
    let mut lies = face_a;
    for k in 0..face_b.len() {
        let (p, q) = (face_b[k], face_b[(k + 1) % face_b.len()]);
        let mut inward = n.cross(q - p);
        if inward.dot(bottom - p) < 0.0 {
            inward = -inward;
        }
        let inside = |v: Vec3| inward.dot(v - p);
        let mut left = Vec::with_capacity(lies.len() + 1);
        for i in 0..lies.len() {
            let (v, w) = (lies[i], lies[(i + 1) % lies.len()]);
            let (iv, iw) = (inside(v), inside(w));
            if iv >= 0.0 {
                left.push(v);
            }
            if iv * iw < 0.0 {
                left.push(v + (w - v) * (iv / (iv - iw)));
            }
        }
        lies = left;
    }
    let touching: Vec<(Vec3, Real, u32)> = lies.iter().enumerate().filter_map(|(k, v)| {
        let deep = (*v - bottom).dot(-back) / n.dot(-back);
        (deep >= -1e-4).then(|| (*v - n * (0.5 * deep.max(0.0)), deep.max(0.0), 3100 + k as u32))
    }).collect();
    match touching.len() {
        0 => {}
        1..=4 => touching.iter().for_each(|&(point, penetration, feature_id)| out.push(ContactPoint { point, normal: n, penetration, feature_id })),
        _ => reduce_to_four(&touching, n, out),
    }
    return Some(!touching.is_empty());

    /// The corners of the face that looks that way; a round one is told as many corners.
    fn face(body: &Body, way: Vec3) -> Vec<Vec3> {
        match body.shape {
            Shape::Cylinder { radius, half_height } => {
                let (u, v) = (body.rot.x * radius, body.rot.y * radius);
                let turn = |k: usize| (core::f64::consts::TAU * k as Real / ROUND as Real).sin_cos();
                (0..ROUND).map(|k| body.pos + way * half_height + u * turn(k).1 + v * turn(k).0).collect()
            }
            Shape::Box { half } => {
                let k = (0..3).max_by(|i, j| body.rot.col(*i).dot(way).abs().total_cmp(&body.rot.col(*j).dot(way).abs())).unwrap_or(2);
                let (i, j) = ((k + 1) % 3, (k + 2) % 3);
                let (u, v) = (body.rot.col(i) * half.get(i), body.rot.col(j) * half.get(j));
                let middle = body.pos + way * half.get(k);
                [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)].map(|(x, y)| middle + u * x + v * y).to_vec()
            }
            _ => Vec::new(),
        }
    }
}

/// General convex-convex fallback via 3D GJK + EPA.
fn convex_gjk(a: &Body, b: &Body, out: &mut Manifold) -> bool {
    let Some(hit) = gjk_epa(a, b) else {
        return false;
    };
    out.push(ContactPoint {
        point: hit.point,
        normal: hit.normal,
        penetration: hit.penetration,
        feature_id: 3000,
    });
    true
}
