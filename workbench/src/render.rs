//! Headless pure-Rust software Z-buffer renderer & PNG writer for `sim-rs`.
//!
//! Zero external crates, zero GPU/browser required — renders crisp multi-angle
//! snapshots (`Front`, `Side`, `Thumb`, `Top`) straight to real `.png` files so
//! both humans and LLMs can visually inspect any timestamp from any angle.

use std::fs;
use std::path::Path;

use sim_rs::body::Shape;
use math::{Quat, Real, Vec3};
use crate::recording::{BodyOut, FrameOut, SceneRecording};
use sim_rs::world::World;

#[derive(Clone, Copy, Debug)]
pub struct CameraView {
    pub label: &'static str,
    pub azimuth_rad: Real,
    pub elevation_rad: Real,
    pub distance_m: Real,
    pub target: Vec3,
}

impl CameraView {
    /// Four standard inspection angles centered around `target` (including the thumb side!).
    pub fn quad_views(target: Vec3, distance_m: Real) -> [CameraView; 4] {
        [
            CameraView { label: "front", azimuth_rad: -core::f64::consts::FRAC_PI_2, elevation_rad: 0.14, distance_m, target },
            CameraView { label: "side",  azimuth_rad: 0.0, elevation_rad: 0.14, distance_m, target },
            CameraView { label: "thumb", azimuth_rad: 0.72, elevation_rad: 0.28, distance_m, target },
            CameraView { label: "top",   azimuth_rad: -core::f64::consts::FRAC_PI_2, elevation_rad: 1.42, distance_m, target },
        ]
    }
}

/// RGB framebuffer + Z-buffer.
pub struct Canvas {
    pub w: usize,
    pub h: usize,
    pub rgb: Vec<u8>,
    pub depth: Vec<f32>,
}

impl Canvas {
    pub fn new(w: usize, h: usize, bg: [u8; 3]) -> Self {
        let n = w * h;
        let mut rgb = Vec::with_capacity(n * 3);
        for _ in 0..n {
            rgb.extend_from_slice(&bg);
        }
        Self {
            w,
            h,
            rgb,
            depth: vec![f32::INFINITY; n],
        }
    }

    pub fn blit(&mut self, src: &Canvas, ox: usize, oy: usize) {
        for y in 0..src.h {
            if oy + y >= self.h { break; }
            for x in 0..src.w {
                if ox + x >= self.w { break; }
                let si = (y * src.w + x) * 3;
                let di = ((oy + y) * self.w + (ox + x)) * 3;
                self.rgb[di] = src.rgb[si];
                self.rgb[di + 1] = src.rgb[si + 1];
                self.rgb[di + 2] = src.rgb[si + 2];
            }
        }
    }

    /// Writes a valid uncompressed RGB PNG file (zero external crates).
    pub fn save_png(&self, path: impl AsRef<Path>) -> Result<(), String> {
        let p = path.as_ref();
        if let Some(parent) = p.parent() {
            fs::create_dir_all(parent).map_err(|e| format!("mkdir failed: {e}"))?;
        }
        let png = encode_png_rgb(self.w as u32, self.h as u32, &self.rgb);
        fs::write(p, png).map_err(|e| format!("write png failed: {e}"))
    }
}

#[derive(Clone, Copy)]
struct RenderBody {
    pos: Vec3,
    quat: Quat,
    shape: RenderShape,
    color: [f32; 3],
}

#[derive(Clone, Copy)]
enum RenderShape {
    Plane,
    Box(Vec3),
    Cylinder(Real, Real),
    Sphere(Real),
    Ellipsoid(Vec3),
}

fn parse_hex_color(hex: &str) -> [f32; 3] {
    let h = hex.trim_start_matches('#');
    if h.len() != 6 {
        return [0.45, 0.65, 0.95];
    }
    let b = |i| u8::from_str_radix(&h[i..i + 2], 16).unwrap_or(160) as f32 / 255.0;
    [b(0), b(2), b(4)]
}

/// Renders a 2×2 multi-angle PNG (`Front`, `Side`, `Thumb`, `Top`) directly from a live `World`.
pub fn render_world_quad(
    world: &World,
    colors: &[&str],
    target: Vec3,
    distance_m: Real,
    panel_w: usize,
    panel_h: usize,
) -> Canvas {
    let mut items = Vec::with_capacity(world.bodies.len());
    for (i, b) in world.bodies.iter().enumerate() {
        let col = parse_hex_color(colors.get(i).copied().unwrap_or("#60a5fa"));
        let shape = match b.shape {
            Shape::Plane { .. } => RenderShape::Plane,
            Shape::Box { half } => RenderShape::Box(half),
            Shape::Cylinder { radius, half_height } => RenderShape::Cylinder(radius, half_height),
            Shape::Sphere { radius } => RenderShape::Sphere(radius),
            Shape::Capsule { radius, half_height } => RenderShape::Cylinder(radius, half_height),
            Shape::Ellipsoid { radii } => RenderShape::Ellipsoid(radii),
            Shape::Point => continue,
        };
        items.push(RenderBody { pos: b.pos, quat: b.quat, shape, color: col });
    }
    render_quad(&items, target, distance_m, panel_w, panel_h)
}

/// Renders a 2×2 multi-angle PNG from a recorded [`SceneRecording`] at frame index `frame_idx`.
pub fn render_recording_quad(
    rec: &SceneRecording,
    frame_idx: usize,
    target: Vec3,
    distance_m: Real,
    panel_w: usize,
    panel_h: usize,
) -> Canvas {
    let fr: &FrameOut = &rec.frames[frame_idx.min(rec.frames.len() - 1)];
    let mut items = Vec::with_capacity(rec.bodies.len());
    for (i, b) in rec.bodies.iter().enumerate() {
        let pose = &fr.bodies[i];
        let pos = Vec3::new(pose.p[0], pose.p[1], pose.p[2]);
        let quat = Quat::new(pose.q[0], pose.q[1], pose.q[2], pose.q[3]);
        let (shape, color) = match b {
            BodyOut::Plane { .. } => (RenderShape::Plane, [0.16, 0.19, 0.25]),
            BodyOut::Box { size, color, .. } => (
                RenderShape::Box(Vec3::new(size[0], size[1], size[2])),
                parse_hex_color(color),
            ),
            BodyOut::Cylinder { size, color, .. } => (
                RenderShape::Cylinder(size[0], size[1]),
                parse_hex_color(color),
            ),
            BodyOut::Capsule { size, color, .. } => (
                RenderShape::Cylinder(size[0], size[1]),
                parse_hex_color(color),
            ),
            BodyOut::Sphere { size, color, .. } => (RenderShape::Sphere(size[0]), parse_hex_color(color)),
            BodyOut::Ellipsoid { size, color, .. } => (
                RenderShape::Ellipsoid(Vec3::new(size[0], size[1], size[2])),
                parse_hex_color(color),
            ),
            BodyOut::Point { .. } => continue,
        };
        items.push(RenderBody { pos, quat, shape, color });
    }
    render_quad(&items, target, distance_m, panel_w, panel_h)
}

fn render_quad(
    items: &[RenderBody],
    target: Vec3,
    distance_m: Real,
    panel_w: usize,
    panel_h: usize,
) -> Canvas {
    let gap = 4;
    let mut sheet = Canvas::new(panel_w * 2 + gap, panel_h * 2 + gap, [12, 14, 19]);
    let views = CameraView::quad_views(target, distance_m);
    let offsets = [(0, 0), (panel_w + gap, 0), (0, panel_h + gap), (panel_w + gap, panel_h + gap)];
    for (view, (ox, oy)) in views.iter().zip(offsets.iter()) {
        let panel = render_view(items, view, panel_w, panel_h);
        sheet.blit(&panel, *ox, *oy);
    }
    sheet
}

fn render_view(items: &[RenderBody], view: &CameraView, w: usize, h: usize) -> Canvas {
    let mut c = Canvas::new(w, h, [16, 19, 27]);
    let ce = view.elevation_rad.cos();
    let se = view.elevation_rad.sin();
    let ca = view.azimuth_rad.cos();
    let sa = view.azimuth_rad.sin();
    let eye = view.target + Vec3::new(view.distance_m * ce * ca, view.distance_m * ce * sa, view.distance_m * se);
    let fwd = (view.target - eye).normalized_or(Vec3::X);
    let up_hint = if se.abs() > 0.985 { Vec3::Y } else { Vec3::Z };
    let right = fwd.cross(up_hint).normalized_or(Vec3::Y);
    let up = right.cross(fwd).normalized_or(Vec3::Z);
    let f = (h as Real * 0.5) / (22.0_f64.to_radians().tan());

    let project = |p: Vec3| -> Option<(f32, f32, f32)> {
        let d = p - eye;
        let z = d.dot(fwd);
        if z <= 0.02 { return None; }
        let x = d.dot(right);
        let y = d.dot(up);
        let sx = (w as Real * 0.5 + x * f / z) as f32;
        let sy = (h as Real * 0.5 - y * f / z) as f32;
        Some((sx, sy, z as f32))
    };

    let light1 = Vec3::new(0.45, -0.55, 0.85).normalized_or(Vec3::Z);
    let light2 = Vec3::new(-0.6, 0.5, 0.4).normalized_or(Vec3::Z);

    let mut draw_tri = |p0: Vec3, p1: Vec3, p2: Vec3, n: Vec3, base: [f32; 3]| {
        let (Some(a), Some(b), Some(d)) = (project(p0), project(p1), project(p2)) else { return; };
        let min_x = a.0.min(b.0).min(d.0).floor().max(0.0) as i32;
        let max_x = a.0.max(b.0).max(d.0).ceil().min(w as f32 - 1.0) as i32;
        let min_y = a.1.min(b.1).min(d.1).floor().max(0.0) as i32;
        let max_y = a.1.max(b.1).max(d.1).ceil().min(h as f32 - 1.0) as i32;
        if min_x > max_x || min_y > max_y { return; }
        let area = (b.0 - a.0) * (d.1 - a.1) - (b.1 - a.1) * (d.0 - a.0);
        if area.abs() < 1e-4 { return; }
        let inv_area = 1.0 / area;

        let n_unit = n.normalized_or(Vec3::Z);
        let diff1 = n_unit.dot(light1).abs().max(0.0) as f32;
        let diff2 = n_unit.dot(light2).abs().max(0.0) as f32;
        let shade = (0.34 + 0.54 * diff1 + 0.16 * diff2).min(1.05);
        let r = (base[0] * shade * 255.0).clamp(0.0, 255.0) as u8;
        let g = (base[1] * shade * 255.0).clamp(0.0, 255.0) as u8;
        let bl = (base[2] * shade * 255.0).clamp(0.0, 255.0) as u8;

        for py in min_y..=max_y {
            let fy = py as f32 + 0.5;
            for px in min_x..=max_x {
                let fx = px as f32 + 0.5;
                let w0 = ((b.0 - fx) * (d.1 - fy) - (b.1 - fy) * (d.0 - fx)) * inv_area;
                let w1 = ((d.0 - fx) * (a.1 - fy) - (d.1 - fy) * (a.0 - fx)) * inv_area;
                let w2 = 1.0 - w0 - w1;
                if w0 < 0.0 || w1 < 0.0 || w2 < 0.0 { continue; }
                let z = w0 * a.2 + w1 * b.2 + w2 * d.2;
                let idx = py as usize * w + px as usize;
                if z < c.depth[idx] {
                    c.depth[idx] = z;
                    let pi = idx * 3;
                    c.rgb[pi] = r;
                    c.rgb[pi + 1] = g;
                    c.rgb[pi + 2] = bl;
                }
            }
        }
    };

    for item in items {
        let xf = |p: Vec3| item.pos + item.quat.rotate(p);
        let xn = |n: Vec3| item.quat.rotate(n);
        match item.shape {
            RenderShape::Plane => {
                // Draw subtle tiled table grid (-0.30..+0.30 m in 5 cm tiles).
                let step = 0.05;
                for ix in -6i32..6 {
                    for iy in -6i32..6 {
                        let x0 = ix as Real * step;
                        let y0 = iy as Real * step;
                        let dark = (ix + iy).rem_euclid(2) == 0;
                        let col = if dark { [0.15, 0.18, 0.24] } else { [0.20, 0.24, 0.31] };
                        let p0 = Vec3::new(x0, y0, 0.0);
                        let p1 = Vec3::new(x0 + step, y0, 0.0);
                        let p2 = Vec3::new(x0 + step, y0 + step, 0.0);
                        let p3 = Vec3::new(x0, y0 + step, 0.0);
                        draw_tri(p0, p1, p2, Vec3::Z, col);
                        draw_tri(p0, p2, p3, Vec3::Z, col);
                    }
                }
            }
            RenderShape::Box(half) => {
                let faces: [([Real; 3], [[Real; 3]; 4]); 6] = [
                    ([0., 0., 1.],  [[-1.,-1., 1.],[ 1.,-1., 1.],[ 1., 1., 1.],[-1., 1., 1.]]),
                    ([0., 0.,-1.],  [[-1., 1.,-1.],[ 1., 1.,-1.],[ 1.,-1.,-1.],[-1.,-1.,-1.]]),
                    ([1., 0., 0.],  [[ 1.,-1.,-1.],[ 1., 1.,-1.],[ 1., 1., 1.],[ 1.,-1., 1.]]),
                    ([-1.,0., 0.],  [[-1.,-1., 1.],[-1., 1., 1.],[-1., 1.,-1.],[-1.,-1.,-1.]]),
                    ([0., 1., 0.],  [[-1., 1.,-1.],[-1., 1., 1.],[ 1., 1., 1.],[ 1., 1.,-1.]]),
                    ([0.,-1., 0.],  [[-1.,-1., 1.],[-1.,-1.,-1.],[ 1.,-1.,-1.],[ 1.,-1., 1.]]),
                ];
                for (n, v) in faces {
                    let nw = xn(Vec3::new(n[0], n[1], n[2]));
                    let pts: [Vec3; 4] = v.map(|q| xf(Vec3::new(q[0] * half.x, q[1] * half.y, q[2] * half.z)));
                    draw_tri(pts[0], pts[1], pts[2], nw, item.color);
                    draw_tri(pts[0], pts[2], pts[3], nw, item.color);
                }
            }
            RenderShape::Cylinder(rad, hh) => {
                let segs = 18;
                for i in 0..segs {
                    let a0 = (i as Real / segs as Real) * core::f64::consts::TAU;
                    let a1 = ((i + 1) as Real / segs as Real) * core::f64::consts::TAU;
                    let (s0, c0) = a0.sin_cos();
                    let (s1, c1) = a1.sin_cos();
                    let b0 = xf(Vec3::new(rad * c0, rad * s0, -hh));
                    let b1 = xf(Vec3::new(rad * c1, rad * s1, -hh));
                    let t0 = xf(Vec3::new(rad * c0, rad * s0, hh));
                    let t1 = xf(Vec3::new(rad * c1, rad * s1, hh));
                    let n_side = xn(Vec3::new((c0 + c1) * 0.5, (s0 + s1) * 0.5, 0.0));
                    draw_tri(b0, b1, t1, n_side, item.color);
                    draw_tri(b0, t1, t0, n_side, item.color);
                    draw_tri(xf(Vec3::new(0.0, 0.0, hh)), t0, t1, xn(Vec3::Z), item.color);
                    draw_tri(xf(Vec3::new(0.0, 0.0, -hh)), b1, b0, xn(-Vec3::Z), item.color);
                }
            }
            RenderShape::Sphere(rad) => {
                draw_ellipsoid(&mut draw_tri, &xf, &xn, Vec3::splat(rad), item.color);
            }
            RenderShape::Ellipsoid(radii) => {
                draw_ellipsoid(&mut draw_tri, &xf, &xn, radii, item.color);
            }
        }
    }
    c
}

fn draw_ellipsoid(
    draw_tri: &mut impl FnMut(Vec3, Vec3, Vec3, Vec3, [f32; 3]),
    xf: &impl Fn(Vec3) -> Vec3,
    xn: &impl Fn(Vec3) -> Vec3,
    radii: Vec3,
    color: [f32; 3],
) {
    let stacks = 10;
    let slices = 16;
    let pt = |i: usize, j: usize| {
        let th = (i as Real / stacks as Real) * core::f64::consts::PI;
        let ph = (j as Real / slices as Real) * core::f64::consts::TAU;
        let u = Vec3::new(th.sin() * ph.cos(), th.sin() * ph.sin(), th.cos());
        (xf(Vec3::new(u.x * radii.x, u.y * radii.y, u.z * radii.z)), xn(u))
    };
    for i in 0..stacks {
        for j in 0..slices {
            let (p00, n00) = pt(i, j);
            let (p10, _) = pt(i + 1, j);
            let (p11, _) = pt(i + 1, j + 1);
            let (p01, _) = pt(i, j + 1);
            draw_tri(p00, p10, p11, n00, color);
            draw_tri(p00, p11, p01, n00, color);
        }
    }
}

// --- Tiny pure-Rust uncompressed PNG encoder (zero external crates) ---

fn encode_png_rgb(w: u32, h: u32, rgb: &[u8]) -> Vec<u8> {
    let row_bytes = (w as usize) * 3 + 1;
    let mut raw = Vec::with_capacity(row_bytes * h as usize);
    for y in 0..h as usize {
        raw.push(0); // filter type None
        let start = y * w as usize * 3;
        raw.extend_from_slice(&rgb[start..start + w as usize * 3]);
    }
    let zlib = deflate_stored_zlib(&raw);

    let mut out = Vec::with_capacity(zlib.len() + 64);
    out.extend_from_slice(&[137, 80, 78, 71, 13, 10, 26, 10]); // PNG signature
    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&w.to_be_bytes());
    ihdr.extend_from_slice(&h.to_be_bytes());
    ihdr.extend_from_slice(&[8, 2, 0, 0, 0]); // 8-bit RGB
    write_chunk(&mut out, b"IHDR", &ihdr);
    write_chunk(&mut out, b"IDAT", &zlib);
    write_chunk(&mut out, b"IEND", &[]);
    out
}

fn deflate_stored_zlib(data: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(data.len() + (data.len() / 65535 + 1) * 5 + 6);
    out.extend_from_slice(&[0x78, 0x01]); // zlib header (no compression)
    let mut off = 0;
    while off < data.len() || data.is_empty() {
        let len = (data.len() - off).min(65535);
        let is_last = off + len >= data.len();
        out.push(if is_last { 1 } else { 0 });
        out.extend_from_slice(&(len as u16).to_le_bytes());
        out.extend_from_slice(&(!(len as u16)).to_le_bytes());
        out.extend_from_slice(&data[off..off + len]);
        off += len;
        if data.is_empty() { break; }
    }
    out.extend_from_slice(&adler32(data).to_be_bytes());
    out
}

fn adler32(data: &[u8]) -> u32 {
    let mut s1 = 1u32;
    let mut s2 = 0u32;
    for &b in data {
        s1 = (s1 + b as u32) % 65521;
        s2 = (s2 + s1) % 65521;
    }
    (s2 << 16) | s1
}

fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xffff_ffffu32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            crc = if (crc & 1) != 0 { (crc >> 1) ^ 0xedb8_8320 } else { crc >> 1 };
        }
    }
    !crc
}

fn write_chunk(out: &mut Vec<u8>, tag: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    let start = out.len();
    out.extend_from_slice(tag);
    out.extend_from_slice(data);
    let crc = crc32(&out[start..]);
    out.extend_from_slice(&crc.to_be_bytes());
}
