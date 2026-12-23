//! Pictures of moments, from any side: one, or a sheet of many, from several sides at several times. For whoever steers with
//! scripts and cannot see the film.

use math::{Quat, Vec3};
use serde::Deserialize;

use crate::image::{Color, Image, LETTER};
use crate::{Body, Picture};

const FORCE_M_PER_N: f64 = 0.004;
/// What is larger than this two ways (m, from its middle) is a wall.
const WALL_M: f64 = 1.0;
/// A sheet is no wider or higher than this (px), and a picture in it no wider than that.
const LARGEST: usize = 1560;
const WIDEST: usize = 640;
/// So many pictures are the most on a sheet.
pub const MOST: usize = 40;

/// Where it is seen from: what is looked at, from which way, and from how far (m).
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct View {
    pub at: At,
    pub from: [f64; 3],
    pub away: f64,
}

#[derive(Deserialize)]
#[serde(untagged)]
pub enum At {
    Place([f64; 3]),
    /// A body, wherever it is just then.
    Body(String),
}

/// A moment, and what is drawn on top of it.
pub struct Moment {
    pub picture: Picture,
    pub words: String,
    /// From where, how far and which way, in which colour.
    pub arrows: Vec<(Vec3, Vec3, Color)>,
    pub trails: Vec<Vec<Vec3>>,
}

/// Every view of every moment: a row a view and a column a moment, or one after another if there is only one of either.
/// `hide`: bodies whose names begin so are left out.
pub fn sheet(bodies: &[Body], moments: &[Moment], views: &[View], hide: &[String], forces: bool) -> Result<Image, String> {
    let count = views.len() * moments.len();
    if count == 0 || count > MOST {
        return Err(format!("{count} pictures: a sheet has 1 to {MOST}"));
    }
    let columns = if views.len() > 1 && moments.len() > 1 { moments.len() } else { (count as f64 * 1.0).sqrt().ceil() as usize };
    let rows = count.div_ceil(columns);
    let wide = WIDEST.min(LARGEST / columns).min((LARGEST / rows - LETTER.1) * 4 / 3);
    let (high, line) = (wide * 3 / 4, LETTER.1 + 2);
    let seen: Vec<bool> = bodies.iter().map(|body| body.is != "place" && !hide.iter().any(|name| body.name.starts_with(name))).collect();
    let mut sheet = Image::new(columns * wide, rows * (high + line), [255; 3]);
    for (n, (view, moment)) in views.iter().flat_map(|view| moments.iter().map(move |moment| (view, moment))).enumerate() {
        let (x, y) = (n % columns * wide, n / columns * (high + line));
        sheet.put(&one(bodies, moment, view, &seen, forces, (wide, high))?, x, y + line);
        let words: String = moment.words.chars().take(wide / LETTER.0 - 1).collect();
        sheet.words(x + 4, y + 2, &words, [30; 3]);
        for k in y..y + high + line {
            sheet.dot(x as i64, k as i64, [120; 3]);
        }
    }
    Ok(sheet)
}

fn one(bodies: &[Body], moment: &Moment, view: &View, seen: &[bool], forces: bool, (wide, high): (usize, usize)) -> Result<Image, String> {
    let picture = &moment.picture;
    let at = match &view.at {
        At::Place(at) => vec3(*at),
        At::Body(name) => picture.place(bodies.iter().position(|b| b.name == *name).ok_or(format!("there is no body '{name}'"))?),
    };
    let back = vec3(view.from).normalized_or(Vec3::Y);
    let right = if back.z.abs() > 0.99 { Vec3::X } else { Vec3::Z.cross(back).normalized_or(Vec3::X) };
    let up = back.cross(right);
    let (eye, scale) = (at + back * view.away, 1.6 * high as f64 / 2.0);
    let (half_w, half_h) = (wide as f64 / 2.0, high as f64 / 2.0);

    let mut image = Image::new(wide, high, [245, 244, 240]);
    let mut depths = vec![f64::MAX; image.pixels.len()];
    // From outside a room one looks in through its wall.
    let ahead = (at - eye).len();
    let shuts_out = |i: usize| {
        let (body, into) = (&bodies[i], picture.turn(i).conj());
        let (o, d) = (into.rotate(eye - picture.place(i)), into.rotate(-back));
        body.is == "still" && body.shape == "box" && body.size.iter().filter(|half| **half > WALL_M).count() == 2
            && meet_box(o, d, vec3(body.size)).is_some_and(|(t, _)| t < ahead)
    };
    let seen: Vec<bool> = seen.iter().enumerate().map(|(i, seen)| *seen && !shuts_out(i)).collect();
    for (i, pixel) in image.pixels.iter_mut().enumerate() {
        let (x, y) = ((i % wide) as f64 - half_w, half_h - (i / wide) as f64);
        let ray = (right * (x / scale) + up * (y / scale) - back).normalized_or(-back);
        if let Some((t, color, normal)) = hit(bodies, picture, &seen, eye, ray) {
            let light = 0.55 + 0.45 * normal.dot(Vec3::new(0.35, 0.5, 0.8).normalized_or(Vec3::Z)).max(0.0);
            *pixel = color.map(|c| (c as f64 * light) as u8);
            depths[i] = t * -ray.dot(back);
        }
    }

    // On top of everything: where it has been, which way it goes, and the forces: from where it presses, the way it presses.
    let place = |p: Vec3| {
        let d = p - eye;
        let depth = -d.dot(back);
        (depth > 0.01).then(|| (d.dot(right) / depth * scale + half_w, half_h - d.dot(up) / depth * scale))
    };
    // The ropes, where nothing is before them.
    let ropes = bodies.iter().enumerate().flat_map(|(i, body)| body.ropes.iter().map(move |rope| (i, rope)));
    for (hook, end) in ropes.map(|(i, (hook, on))| (vec3(*hook), picture.place(i) + picture.turn(i).rotate(vec3(*on)))) {
        for point in (0..=2000).map(|k| hook + (end - hook) * (k as f64 / 2000.0)) {
            let Some((x, y)) = place(point) else { continue };
            let (x, y, depth) = (x.round() as i64, y.round() as i64, -(point - eye).dot(back));
            if x >= 0 && (x as usize) < wide && y >= 0 && (y as usize) < high && depth < depths[y as usize * wide + x as usize] + 0.005 {
                image.dot(x, y, [70, 90, 130]);
            }
        }
    }
    for two in moment.trails.iter().flat_map(|trail| trail.windows(2)) {
        if let (Some(a), Some(b)) = (place(two[0]), place(two[1])) {
            image.line(a, b, 1, [130, 60, 190]);
        }
    }
    let touches = picture.touches.iter().filter(|touch| forces && seen[touch.on] && seen[touch.by]);
    let forces = touches.map(|touch| (vec3(touch.at), vec3(touch.force) * FORCE_M_PER_N, [215, 25, 25]));
    for (from, way, color) in forces.chain(moment.arrows.iter().copied()) {
        if let (Some(a), Some(b)) = (place(from), place(from + way)) {
            image.line(a, b, 1, color);
            image.line(a, a, 4, color);
        }
    }
    Ok(image)
}

/// The first thing a ray meets: how far off, its colour, and which way its surface faces.
fn hit(bodies: &[Body], picture: &Picture, seen: &[bool], eye: Vec3, ray: Vec3) -> Option<(f64, [u8; 3], Vec3)> {
    let mut nearest: Option<(f64, [u8; 3], Vec3)> = None;
    for (i, body) in bodies.iter().enumerate().filter(|(i, _)| seen[*i]) {
        let turn: Quat = picture.turn(i);
        let into = turn.conj();
        let (o, d) = (into.rotate(eye - picture.place(i)), into.rotate(ray));
        let size = vec3(body.size);
        let found = match body.shape.as_str() {
            "plane" => (ray.z < -1e-6).then(|| ((picture.place(i).z - eye.z) / ray.z, Vec3::Z)),
            "box" => meet_box(o, d, size),
            "ball" => meet_ball(o, d, size),
            "cylinder" | "capsule" => meet_cylinder(o, d, size),
            _ => None,
        };
        let Some((t, normal)) = found else { continue };
        if t > 1e-6 && nearest.is_none_or(|(best, ..)| t < best) {
            let color = if body.shape == "plane" { floor(eye + ray * t, t < 0.7)? } else { rgb(&body.color) };
            nearest = Some((t, color, turn.rotate(normal)));
        }
    }
    nearest
}

/// The floor has a line every 10 cm, and near by a thin one every centimetre.
fn floor(p: Vec3, is_near: bool) -> Option<[u8; 3]> {
    let near = |every: f64, wide: f64| [p.x, p.y].iter().any(|v| (v / every - (v / every).round()).abs() * every < wide);
    Some(if near(0.1, 0.0008) { [170, 168, 160] } else if is_near && near(0.01, 0.0002) { [222, 220, 212] } else { [240, 238, 232] })
}

fn meet_box(o: Vec3, d: Vec3, half: Vec3) -> Option<(f64, Vec3)> {
    let (mut near, mut far, mut normal) = (f64::MIN, f64::MAX, Vec3::Z);
    for i in 0..3 {
        if d.get(i).abs() < 1e-12 {
            if o.get(i).abs() > half.get(i) {
                return None;
            }
            continue;
        }
        let (a, b) = ((-half.get(i) - o.get(i)) / d.get(i), (half.get(i) - o.get(i)) / d.get(i));
        if a.min(b) > near {
            near = a.min(b);
            normal = Vec3::ZERO;
            normal.set(i, -d.get(i).signum());
        }
        far = far.min(a.max(b));
    }
    (near <= far && far > 0.0).then_some((near, normal))
}

fn meet_ball(o: Vec3, d: Vec3, radii: Vec3) -> Option<(f64, Vec3)> {
    let shrink = |v: Vec3| Vec3::new(v.x / radii.x, v.y / radii.y, v.z / radii.z);
    let (so, sd) = (shrink(o), shrink(d));
    let (a, b, c) = (sd.dot(sd), so.dot(sd), so.dot(so) - 1.0);
    let root = b * b - a * c;
    let t = (-b - root.max(0.0).sqrt()) / a;
    (root >= 0.0).then(|| (t, shrink(shrink(o + d * t)).normalized_or(Vec3::Z)))
}

fn meet_cylinder(o: Vec3, d: Vec3, size: Vec3) -> Option<(f64, Vec3)> {
    let (r, h) = (size.x, size.z);
    let (a, b, c) = (d.x * d.x + d.y * d.y, o.x * d.x + o.y * d.y, o.x * o.x + o.y * o.y - r * r);
    let root = b * b - a * c;
    if a > 1e-12 && root >= 0.0 {
        let t = (-b - root.sqrt()) / a;
        let p = o + d * t;
        if p.z.abs() <= h {
            return Some((t, Vec3::new(p.x, p.y, 0.0).normalized_or(Vec3::X)));
        }
    }
    let t = (-h * d.z.signum() - o.z) / d.z;
    let p = o + d * t;
    (p.x * p.x + p.y * p.y <= r * r).then(|| (t, Vec3::new(0.0, 0.0, -d.z.signum())))
}

fn vec3([x, y, z]: [f64; 3]) -> Vec3 {
    Vec3::new(x, y, z)
}

fn rgb(color: &str) -> [u8; 3] {
    let number = u32::from_str_radix(color.trim_start_matches('#'), 16).unwrap_or(0x808080);
    [(number >> 16) as u8, (number >> 8) as u8, number as u8]
}
