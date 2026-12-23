//! Compact, stack-allocated 3D GJK + EPA narrow-phase solver for general convex pairs
//! (`Cylinder`, `Ellipsoid`, `Capsule`, `Box`, `Sphere`).
//!
//! Fast analytical pairs (`Plane-*`, `Sphere-*`, `Capsule-Capsule`, `Box-Box`) stay in
//! `collide.rs` for multi-point speed; GJK+EPA handles every remaining curved-shape combination
//! with exact contact normal (pointing A → B), penetration depth, and world contact point.

use crate::body::Body;
use crate::math::{Real, Vec3};

const GJK_MAX_ITERS: usize = 32;
const EPA_MAX_VERTS: usize = 64;
const EPA_MAX_FACES: usize = 128;
const EPA_MAX_ITERS: usize = 48;

#[derive(Clone, Copy, Debug)]
struct SupportPt {
    p: Vec3, // Minkowski difference: sa - sb
    a: Vec3, // witness point on A (world)
    b: Vec3, // witness point on B (world)
}

#[inline]
fn support(a: &Body, b: &Body, dir: Vec3) -> SupportPt {
    let d = dir.normalized_or(Vec3::X);
    let sa = a.pos + a.rot.mul_vec(a.shape.support_local(a.rot.mul_transpose_vec(d)));
    let sb = b.pos + b.rot.mul_vec(b.shape.support_local(b.rot.mul_transpose_vec(-d)));
    SupportPt {
        p: sa - sb,
        a: sa,
        b: sb,
    }
}

/// Result of a convex-convex overlap query.
#[derive(Clone, Copy, Debug)]
pub struct GjkHit {
    pub point: Vec3,
    /// Unit normal pointing from body A to body B.
    pub normal: Vec3,
    pub penetration: Real,
}

/// Runs GJK to test intersection; if overlapping, runs EPA to find minimum translation vector
/// and witness contact point. Returns `None` if separated.
pub fn gjk_epa(a: &Body, b: &Body) -> Option<GjkHit> {
    let mut simplex = [SupportPt {
        p: Vec3::ZERO,
        a: Vec3::ZERO,
        b: Vec3::ZERO,
    }; 4];

    let mut dir = b.pos - a.pos;
    if dir.len_sq() < 1e-12 {
        dir = Vec3::X;
    }

    let first = support(a, b, dir);
    simplex[0] = first;
    let mut count = 1usize;
    dir = -first.p;

    for _ in 0..GJK_MAX_ITERS {
        if dir.len_sq() < 1e-18 {
            // Origin lies directly on simplex -> treat as intersecting.
            break;
        }
        let s = support(a, b, dir);
        if s.p.dot(dir) < 0.0 {
            return None; // Separating plane found!
        }
        if count == 4 {
            break;
        }
        simplex[count] = s;
        count += 1;

        if handle_simplex(&mut simplex, &mut count, &mut dir) {
            return epa(a, b, &simplex, count);
        }
    }
    if count == 4 {
        return epa(a, b, &simplex, count);
    }
    None
}

fn handle_simplex(s: &mut [SupportPt; 4], count: &mut usize, dir: &mut Vec3) -> bool {
    match *count {
        2 => {
            let a = s[1];
            let b = s[0];
            let ab = b.p - a.p;
            let ao = -a.p;
            if ab.dot(ao) > 0.0 {
                let aside = ab.cross(ao);
                // The origin on the line itself, as when a round thing lies right over the middle of a table: any way aside will do.
                const ON_LINE_M: Real = 1e-9;
                let is_on_line = aside.len() < ON_LINE_M * ab.len();
                *dir = if is_on_line { ab.cross(if ab.x.abs() < 0.5 * ab.len() { Vec3::X } else { Vec3::Y }) } else { aside.cross(ab) };
            } else {
                s[0] = a;
                *count = 1;
                *dir = ao;
            }
            false
        }
        3 => {
            let a = s[2];
            let b = s[1];
            let c = s[0];
            let ab = b.p - a.p;
            let ac = c.p - a.p;
            let ao = -a.p;
            let abc = ab.cross(ac);

            if abc.cross(ac).dot(ao) > 0.0 {
                if ac.dot(ao) > 0.0 {
                    s[0] = c;
                    s[1] = a;
                    *count = 2;
                    *dir = ac.cross(ao).cross(ac);
                } else {
                    s[0] = b;
                    s[1] = a;
                    *count = 2;
                    return handle_simplex(s, count, dir);
                }
            } else if ab.cross(abc).dot(ao) > 0.0 {
                s[0] = b;
                s[1] = a;
                *count = 2;
                return handle_simplex(s, count, dir);
            } else if abc.dot(ao) > 0.0 {
                *dir = abc;
            } else {
                // Flip winding so normal points toward origin.
                s[0] = b;
                s[1] = c;
                s[2] = a;
                *dir = -abc;
            }
            false
        }
        4 => {
            let a = s[3];
            let b = s[2];
            let c = s[1];
            let d = s[0];
            let ao = -a.p;
            let ab = b.p - a.p;
            let ac = c.p - a.p;
            let ad = d.p - a.p;

            let abc = ab.cross(ac);
            let acd = ac.cross(ad);
            let adb = ad.cross(ab);

            if abc.dot(ao) > 0.0 {
                s[0] = c;
                s[1] = b;
                s[2] = a;
                *count = 3;
                *dir = abc;
                return false;
            }
            if acd.dot(ao) > 0.0 {
                s[0] = d;
                s[1] = c;
                s[2] = a;
                *count = 3;
                *dir = acd;
                return false;
            }
            if adb.dot(ao) > 0.0 {
                s[0] = b;
                s[1] = d;
                s[2] = a;
                *count = 3;
                *dir = adb;
                return false;
            }
            true
        }
        _ => false,
    }
}

#[derive(Clone, Copy)]
struct Face {
    i0: usize,
    i1: usize,
    i2: usize,
    normal: Vec3,
    dist: Real,
    alive: bool,
}

fn make_face(verts: &[SupportPt], i0: usize, i1: usize, i2: usize, center: Vec3) -> Option<Face> {
    let a = verts[i0].p;
    let b = verts[i1].p;
    let c = verts[i2].p;
    let mut n = (b - a).cross(c - a);
    let len = n.len();
    if len < 1e-12 {
        return None;
    }
    n = n * (1.0 / len);
    let (j1, j2) = if n.dot(a - center) < 0.0 {
        n = -n;
        (i2, i1)
    } else {
        (i1, i2)
    };
    let dist = n.dot(a);
    Some(Face {
        i0,
        i1: j1,
        i2: j2,
        normal: n,
        dist,
        alive: true,
    })
}

fn epa(a: &Body, b: &Body, simplex: &[SupportPt; 4], count: usize) -> Option<GjkHit> {
    let mut verts = [SupportPt {
        p: Vec3::ZERO,
        a: Vec3::ZERO,
        b: Vec3::ZERO,
    }; EPA_MAX_VERTS];
    let mut nv = count;
    for i in 0..count {
        verts[i] = simplex[i];
    }

    // Pad degenerate lower-dimensional simplex to a valid tetrahedron.
    if nv < 4 {
        let dirs = [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y, Vec3::Z, -Vec3::Z];
        for d in dirs {
            if nv >= 4 {
                break;
            }
            let s = support(a, b, d);
            let mut distinct = true;
            for v in &verts[..nv] {
                if (v.p - s.p).len_sq() < 1e-10 {
                    distinct = false;
                    break;
                }
            }
            if distinct {
                verts[nv] = s;
                nv += 1;
            }
        }
    }
    if nv < 4 {
        return None;
    }

    let center = (verts[0].p + verts[1].p + verts[2].p + verts[3].p) * 0.25;
    let mut faces = [Face {
        i0: 0,
        i1: 0,
        i2: 0,
        normal: Vec3::Z,
        dist: 0.0,
        alive: false,
    }; EPA_MAX_FACES];
    let mut nf = 0usize;

    for (i0, i1, i2) in [(0, 1, 2), (0, 3, 1), (0, 2, 3), (1, 3, 2)] {
        if let Some(f) = make_face(&verts[..nv], i0, i1, i2, center) {
            faces[nf] = f;
            nf += 1;
        }
    }
    if nf < 4 {
        return None;
    }

    let mut best_idx = 0usize;
    for _ in 0..EPA_MAX_ITERS {
        let mut min_dist = Real::INFINITY;
        let mut found = false;
        for (i, f) in faces[..nf].iter().enumerate() {
            if f.alive && f.dist < min_dist {
                min_dist = f.dist;
                best_idx = i;
                found = true;
            }
        }
        if !found {
            return None;
        }

        let bf = faces[best_idx];
        let s = support(a, b, bf.normal);
        let s_dist = bf.normal.dot(s.p);

        // Converged (or out of buffer space): compute witness contact point from barycentric coords.
        if (s_dist - bf.dist) < 1e-5 || nv >= EPA_MAX_VERTS || nf + 16 >= EPA_MAX_FACES {
            return Some(finish_hit(&verts[..nv], bf));
        }

        let mut dup = false;
        for v in &verts[..nv] {
            if (v.p - s.p).len_sq() < 1e-12 {
                dup = true;
                break;
            }
        }
        if dup {
            return Some(finish_hit(&verts[..nv], bf));
        }

        let new_vi = nv;
        verts[nv] = s;
        nv += 1;

        // Collect horizon edges of faces visible from `s`.
        let mut edges = [(0usize, 0usize); 96];
        let mut ne = 0usize;
        for f in &mut faces[..nf] {
            if !f.alive {
                continue;
            }
            if f.normal.dot(s.p - verts[f.i0].p) > 0.0 {
                f.alive = false;
                for (u, v) in [(f.i0, f.i1), (f.i1, f.i2), (f.i2, f.i0)] {
                    // Cancel opposite shared edge.
                    let mut cancelled = false;
                    for k in 0..ne {
                        if edges[k].0 == v && edges[k].1 == u {
                            edges[k] = edges[ne - 1];
                            ne -= 1;
                            cancelled = true;
                            break;
                        }
                    }
                    if !cancelled && ne < edges.len() {
                        edges[ne] = (u, v);
                        ne += 1;
                    }
                }
            }
        }

        if ne == 0 {
            return Some(finish_hit(&verts[..nv], bf));
        }
        for &(u, v) in &edges[..ne] {
            if nf >= EPA_MAX_FACES {
                break;
            }
            if let Some(f) = make_face(&verts[..nv], u, v, new_vi, center) {
                faces[nf] = f;
                nf += 1;
            }
        }
    }

    let bf = faces[best_idx];
    Some(finish_hit(&verts[..nv], bf))
}

fn finish_hit(verts: &[SupportPt], f: Face) -> GjkHit {
    let v0 = verts[f.i0];
    let v1 = verts[f.i1];
    let v2 = verts[f.i2];
    let proj = f.normal * f.dist;
    let (w0, w1, w2) = barycentric(proj, v0.p, v1.p, v2.p);
    let pa = v0.a * w0 + v1.a * w1 + v2.a * w2;
    let pb = v0.b * w0 + v1.b * w1 + v2.b * w2;
    // EPA normal of Minkowski difference (A - B) pointing outward away from origin points
    // in the direction to push A *further* into B -> which IS the A -> B normal!
    GjkHit {
        point: (pa + pb) * 0.5,
        normal: f.normal.normalized_or(Vec3::Z),
        penetration: f.dist.max(0.0),
    }
}

fn barycentric(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> (Real, Real, Real) {
    let v0 = b - a;
    let v1 = c - a;
    let v2 = p - a;
    let d00 = v0.dot(v0);
    let d01 = v0.dot(v1);
    let d11 = v1.dot(v1);
    let d20 = v2.dot(v0);
    let d21 = v2.dot(v1);
    let denom = d00 * d11 - d01 * d01;
    if denom.abs() < 1e-18 {
        return (1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0);
    }
    let v = ((d11 * d20 - d01 * d21) / denom).clamp(0.0, 1.0);
    let w = ((d00 * d21 - d01 * d20) / denom).clamp(0.0, 1.0);
    let u = (1.0 - v - w).max(0.0);
    let s = u + v + w;
    (u / s, v / s, w / s)
}
