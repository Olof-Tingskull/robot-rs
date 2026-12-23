//! Furniture, told shortly in a part's file and built here out of boxes:
//!
//! - `[[block]]`: a box by its corner nearest the origin (`from`) and its size
//! - `[[place]]`: the same, but only a place with a name: somewhere to put things. It is not seen and nothing touches it
//! - `[[thing]]`: something loose, by the middle of its bottom (`at`) and its size: a box's sides, or a cylinder's width and height
//! - `[[chair]]`: where it stands, and which way whoever sits on it looks
//! - `[[table]]`: a round one, by its middle, on four legs. Chairs and tables stand as if nailed down, unless the scene is `loose`
//! - `[[cupboard]]`: boards, shelves, doors on hinges and drawers on rails. `along` runs over its front from the left as a person
//!   before it sees it, `up` from its bottom. Every shelf is a place "cupboard/1", "cupboard/2" from below, every drawer has
//!   "drawer/inside", and every door and drawer a "door/handle"
//!
//! How thick boards are, and so on, is in the file's own `[build]`.

use math::{Quat, Vec3};
use serde::Deserialize;
use toml::{Table, Value};

#[derive(Default, Deserialize)]
struct Furniture {
    build: Option<Build>,
    #[serde(default)]
    block: Vec<Block>,
    #[serde(default)]
    place: Vec<Block>,
    #[serde(default)]
    thing: Vec<Thing>,
    #[serde(default)]
    chair: Vec<Chair>,
    #[serde(default)]
    table: Vec<RoundTable>,
    #[serde(default)]
    cupboard: Vec<Cupboard>,
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Build {
    board_m: f64,
    door_m: f64,
    gap_m: f64,
    room_m: f64,
    handle_m: f64,
    handle_out_m: f64,
    handle_long_m: f64,
    door_kg_m2: f64,
    drawer_kg: f64,
    resists: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Block {
    name: String,
    from: [f64; 3],
    size: [f64; 3],
    #[serde(default)]
    color: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Thing {
    name: String,
    at: [f64; 3],
    size: Vec<f64>,
    kg: f64,
    color: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Chair {
    name: String,
    at: [f64; 2],
    looks_deg: f64,
    kg: f64,
    color: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RoundTable {
    name: String,
    at: [f64; 2],
    radius: f64,
    high: f64,
    thick: f64,
    kg: f64,
    color: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Cupboard {
    name: String,
    from: [f64; 3],
    size: [f64; 3],
    /// Which way its front looks: "+x", "-y" ...
    faces: String,
    color: String,
    board_m: Option<f64>,
    #[serde(default = "yes")]
    top: bool,
    /// Without a back it is a frame that one walks through.
    #[serde(default = "yes")]
    back: bool,
    /// How high over its bottom each shelf lies.
    #[serde(default)]
    shelves: Vec<f64>,
    #[serde(default)]
    doors: Vec<Door>,
    #[serde(default)]
    drawers: Vec<Drawer>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Door {
    name: String,
    /// "left", "right" or "bottom".
    hinge: String,
    /// How far. Less than nothing: away from whoever stands before it.
    opens_deg: f64,
    along: Option<[f64; 2]>,
    up: Option<[f64; 2]>,
    color: Option<String>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Drawer {
    name: String,
    up: [f64; 2],
}

fn yes() -> bool {
    true
}

const STEEL: &str = "#b2b5ba";

/// A part's text with its furniture built out: bodies and joints, as any other part.
pub fn build(text: &str, loose: bool) -> Result<String, String> {
    let wrong = |e: toml::de::Error| e.to_string();
    let mut part: Table = toml::from_str(text).map_err(wrong)?;
    let furniture: Furniture = toml::from_str(text).map_err(wrong)?;
    let mut built = Built::default();
    for block in &furniture.block {
        built.fixed(&block.name, Box::from(block), &block.color);
    }
    for place in &furniture.place {
        built.place(&place.name, Box::from(place), None);
    }
    furniture.thing.iter().try_for_each(|thing| built.thing(thing))?;
    furniture.chair.iter().for_each(|chair| built.chair(chair, loose));
    furniture.table.iter().for_each(|table| built.table(table, loose));
    if !furniture.cupboard.is_empty() {
        let build = furniture.build.ok_or("cupboards need [build]")?;
        furniture.cupboard.iter().try_for_each(|cupboard| built.cupboard(cupboard, &build))?;
    }
    part.remove("table");
    for (kind, new) in [("body", built.bodies), ("joint", built.joints)] {
        let all = part.entry(kind).or_insert_with(|| Value::Array(Vec::new()));
        all.as_array_mut().ok_or(format!("'{kind}' is not a list"))?.extend(new);
    }
    toml::to_string(&part).map_err(|e| e.to_string())
}

/// From corner to corner.
#[derive(Clone, Copy)]
struct Box(Vec3, Vec3);

impl From<&Block> for Box {
    fn from(block: &Block) -> Self {
        let from = vec3(block.from);
        Self(from, from + vec3(block.size))
    }
}

#[derive(Default)]
struct Built {
    bodies: Vec<Value>,
    joints: Vec<Value>,
}

impl Built {
    fn body(&mut self, name: &str, at: Vec3, color: &str, more: Table) {
        let body = more.with("name", name).with("pos", list(at)).with("material", "furniture").with("color", color);
        self.bodies.push(body.into());
    }

    fn fixed(&mut self, name: &str, Box(low, high): Box, color: &str) {
        self.body(name, (low + high) * 0.5, color, toml::toml! { kind = "static" }.with("half", list((high - low) * 0.5)));
    }

    /// A box that is part of something that moves.
    fn part(&mut self, of: &str, name: &str, Box(low, high): Box, color: &str) {
        let more = toml::toml! { kind = "static" }.with("half", list((high - low) * 0.5));
        self.body(name, (low + high) * 0.5, color, more.with("part_of", of));
    }

    fn place(&mut self, name: &str, Box(low, high): Box, of: Option<&str>) {
        let more = toml::toml! { kind = "static" group = 0 mask = 0 }.with("half", list((high - low) * 0.5));
        let more = if let Some(of) = of { more.with("part_of", of) } else { more };
        self.body(name, (low + high) * 0.5, "#000000", more);
    }

    fn thing(&mut self, thing: &Thing) -> Result<(), String> {
        let (high, shape) = match thing.size[..] {
            [x, y, z] => (z, toml::toml! { shape = "box" }.with("size", list(Vec3::new(x, y, z)))),
            [wide, high] => (high, toml::toml! { shape = "cylinder" }.with("radius", wide / 2.0).with("half_height", high / 2.0)),
            _ => return Err(format!("'{}': a size is three sides, or how wide and how high", thing.name)),
        };
        let at = vec3(thing.at) + Vec3::new(0.0, 0.0, high / 2.0);
        self.body(&thing.name, at, &thing.color, shape.with("mass", thing.kg));
        Ok(())
    }

    /// A piece of furniture that stands on the floor: its first part is the whole, the others go with it if it is loose.
    fn stands(&mut self, name: &str, first: bool, part: &str, at: Vec3, color: &str, shape: Table, loose: Option<f64>) {
        let shape = match (loose, first) {
            (Some(kg), true) => shape.with("mass", kg),
            (Some(_), false) => shape.with("kind", "static").with("part_of", name),
            (None, _) => shape.with("kind", "static"),
        };
        self.body(&if first { name.to_string() } else { format!("{name}/{part}") }, at, color, shape);
    }

    fn table(&mut self, it: &RoundTable, loose: bool) {
        const LEG_M: f64 = 0.025; // GUESS: half as thick
        let loose = loose.then_some(it.kg);
        let top = toml::toml! { shape = "cylinder" }.with("radius", it.radius).with("half_height", it.thick / 2.0);
        self.stands(&it.name, true, "", Vec3::new(it.at[0], it.at[1], it.high - it.thick / 2.0), &it.color, top, loose);
        let (half, out) = ((it.high - it.thick) / 2.0, 0.56 * it.radius);
        for (n, (x, y)) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)].into_iter().enumerate() {
            let leg = Table::new().with("half", list(Vec3::new(LEG_M, LEG_M, half)));
            self.stands(&it.name, false, &format!("leg_{}", n + 1), Vec3::new(it.at[0] + x * out, it.at[1] + y * out, half), &it.color, leg, loose);
        }
    }

    fn chair(&mut self, chair: &Chair, loose: bool) {
        let turn = Quat::from_axis_angle(Vec3::Z, chair.looks_deg.to_radians());
        let boxes = [("seat", [0.0, 0.0, 0.445], [0.21, 0.21, 0.015]), ("back", [-0.2, 0.0, 0.65], [0.015, 0.2, 0.18])];
        let legs = [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)].map(|(x, y)| ("leg", [0.17 * x, 0.17 * y, 0.215], [0.014, 0.014, 0.215]));
        for (n, (name, at, half)) in boxes.into_iter().chain(legs).enumerate() {
            let at = Vec3::new(chair.at[0], chair.at[1], 0.0) + turn.rotate(vec3(at));
            let more = Table::new().with("half", list(vec3(half)));
            let more = more.with("quat", Value::Array([turn.w, turn.x, turn.y, turn.z].map(Value::from).to_vec()));
            let part = if name == "leg" { format!("leg_{}", n - 1) } else { name.into() };
            self.stands(&chair.name, n == 0, &part, at, &chair.color, more, loose.then_some(chair.kg));
        }
    }

    fn cupboard(&mut self, it: &Cupboard, build: &Build) -> Result<(), String> {
        let front = Front::of(it)?;
        let (wide, deep, high, t) = (front.wide, front.deep, it.size[2], it.board_m.unwrap_or(build.board_m));
        let named = |what: &str| format!("{}/{what}", it.name);
        let mut boards = vec![
            ("left", front.cut([0.0, t], [0.0, deep - t], [0.0, high])),
            ("right", front.cut([wide - t, wide], [0.0, deep - t], [0.0, high])),
            ("bottom", front.cut([t, wide - t], [0.0, deep - t], [0.0, t])),
        ];
        if it.back {
            boards.push(("back", front.cut([0.0, wide], [deep - t, deep], [0.0, high])));
        }
        if it.top {
            boards.push(("top", front.cut([t, wide - t], [0.0, deep - t], [high - t, high])));
        }
        for (name, board) in boards {
            self.fixed(&named(name), board, &it.color);
        }
        for (n, &up) in it.shelves.iter().enumerate() {
            self.fixed(&named(&format!("board_{}", n + 1)), front.cut([t, wide - t], [0.01, deep - t], [up, up + t]), &it.color);
        }
        if it.drawers.is_empty() {
            let floors = std::iter::once(t).chain(it.shelves.iter().map(|up| up + t));
            let roofs = it.shelves.iter().copied().chain([high - t]);
            for (n, (floor, roof)) in floors.zip(roofs).enumerate() {
                self.place(&named(&(n + 1).to_string()), front.cut([t, wide - t], [0.0, deep - t], [floor, roof]), None);
            }
        }
        for door in &it.doors {
            self.door(it, door, &front, build)?;
        }
        for drawer in &it.drawers {
            self.drawer(it, drawer, &front, build);
        }
        Ok(())
    }

    fn door(&mut self, of: &Cupboard, door: &Door, front: &Front, build: &Build) -> Result<(), String> {
        const EDGE: f64 = 0.002; // SIM: two doors beside each other do not rub
        let ([a0, a1], [c0, c1]) = (door.along.unwrap_or([0.0, front.wide]), door.up.unwrap_or([0.0, of.size[2]]));
        let (a0, a1, c0, c1) = (a0 + EDGE, a1 - EDGE, c0 + EDGE, c1 - EDGE);
        let (outer, inner) = (-build.gap_m - build.door_m, -build.gap_m);
        // It opens towards whoever stands before it.
        let (at, axis) = match door.hinge.as_str() {
            "left" => (front.place(a0, outer, 0.0), -Vec3::Z),
            "right" => (front.place(a1, outer, 0.0), Vec3::Z),
            "bottom" => (front.place(0.0, outer, c0), -front.along),
            other => return Err(format!("'{}': a door has no hinge '{other}'", door.name)),
        };
        let kg = build.door_kg_m2 * (a1 - a0) * (c1 - c0);
        self.moving(&door.name, front.cut([a0, a1], [outer, inner], [c0, c1]), kg, door.color.as_ref().unwrap_or(&of.color));

        let half = build.handle_long_m / 2.0;
        if door.hinge == "bottom" {
            let (up, middle) = (c1 - 0.06, (a0 + a1) / 2.0);
            self.handle(&door.name, front, build, outer, [middle - half, middle + half], [up, up]);
        } else {
            // Near its free edge, and as near a metre over the floor as the door goes.
            let along = if door.hinge == "left" { a1 - 0.05 } else { a0 + 0.05 };
            let up = (1.0 - of.from[2]).clamp(c0 + 0.03 + half, c1 - 0.03 - half);
            self.handle(&door.name, front, build, outer, [along, along], [up - half, up + half]);
        }
        let mut joint = toml::toml! { kind = "hinge" }.with("limits_deg", Value::Array(vec![door.opens_deg.min(0.0).into(), door.opens_deg.max(0.0).into()]));
        if door.hinge == "bottom" {
            // A spring carries it, as an oven's: it stays shut.
            joint = joint.with("stiffness", 1.2 * kg * 9.81 * (c1 - c0) / 2.0);
        }
        self.joint(&door.name, of, at, axis, build, joint);
        Ok(())
    }

    fn drawer(&mut self, of: &Cupboard, drawer: &Drawer, front: &Front, build: &Build) {
        let (t, name, [c0, c1]) = (build.board_m, &drawer.name, drawer.up);
        let (outer, inner, side) = (-build.gap_m - build.door_m, -build.gap_m, 0.012);
        self.moving(name, front.cut([0.002, front.wide - 0.002], [outer, inner], [c0 + 0.002, c1 - 0.002]), build.drawer_kg, &of.color);
        let ([a0, a1], back) = ([t + build.room_m, front.wide - t - build.room_m], front.deep - t - 0.02);
        let (low, high) = (c0.max(t) + build.room_m, c1 - 0.035);
        for (part, cut) in [
            ("bottom", front.cut([a0, a1], [inner, back], [low, low + side])),
            ("left", front.cut([a0, a0 + side], [inner, back], [low + side, high])),
            ("right", front.cut([a1 - side, a1], [inner, back], [low + side, high])),
            ("back", front.cut([a0 + side, a1 - side], [back - side, back], [low + side, high])),
        ] {
            self.part(name, &format!("{name}/{part}"), cut, &of.color);
        }
        let inside = front.cut([a0 + side, a1 - side], [inner, back - side], [low + side, high]);
        self.place(&format!("{name}/inside"), inside, Some(name));
        let (up, middle, half) = ((c0 + c1) / 2.0 + 0.03, front.wide / 2.0, build.handle_long_m / 2.0);
        self.handle(name, front, build, outer, [middle - half, middle + half], [up, up]);
        let limits = Value::Array(vec![0.0.into(), (0.8 * front.deep).into()]);
        self.joint(name, of, front.place(0.0, 0.0, 0.0), -front.into, build, toml::toml! { kind = "slide" }.with("limits", limits));
    }

    fn moving(&mut self, name: &str, Box(low, high): Box, kg: f64, color: &str) {
        self.body(name, (low + high) * 0.5, color, Table::new().with("half", list((high - low) * 0.5)).with("mass", kg));
    }

    /// A bar that stands out from a door, from one end to the other, and what holds it.
    fn handle(&mut self, of: &str, front: &Front, build: &Build, outer: f64, [a0, a1]: [f64; 2], [c0, c1]: [f64; 2]) {
        let (r, out) = (build.handle_m / 2.0, outer - build.handle_out_m);
        self.part(of, &format!("{of}/handle"), front.cut([a0 - r, a1 + r], [out, out + build.handle_m], [c0 - r, c1 + r]), STEEL);
        for (n, a, c) in [(1, a0, c0), (2, a1, c1)] {
            self.part(of, &format!("{of}/stand_{n}"), front.cut([a - r, a + r], [out + build.handle_m, outer], [c - r, c + r]), STEEL);
        }
    }

    fn joint(&mut self, name: &str, of: &Cupboard, at: Vec3, axis: Vec3, build: &Build, more: Table) {
        let joint = more.with("name", name).with("parent", format!("{}/{}", of.name, if of.back { "back" } else { "left" })).with("child", name);
        self.joints.push(joint.with("anchor", list(at)).with("axis", list(axis)).with("damping", build.resists).into());
    }
}

/// A cupboard's front: from its lower left corner, along it to the right, and into the cupboard.
struct Front {
    corner: Vec3,
    along: Vec3,
    into: Vec3,
    wide: f64,
    deep: f64,
}

impl Front {
    fn of(it: &Cupboard) -> Result<Self, String> {
        let out = match it.faces.as_str() {
            "+x" => Vec3::X,
            "-x" => -Vec3::X,
            "+y" => Vec3::Y,
            "-y" => -Vec3::Y,
            other => return Err(format!("'{}' cannot face '{other}'", it.name)),
        };
        let (into, along, size) = (-out, (-out).cross(Vec3::Z), vec3(it.size));
        let middle = vec3(it.from) + size * 0.5;
        let (wide, deep) = (size.dot(along).abs(), size.dot(into).abs());
        let corner = middle - along * (wide / 2.0) - into * (deep / 2.0) - Vec3::Z * (size.z / 2.0);
        Ok(Self { corner, along, into, wide, deep })
    }

    fn place(&self, along: f64, into: f64, up: f64) -> Vec3 {
        self.corner + self.along * along + self.into * into + Vec3::Z * up
    }

    fn cut(&self, along: [f64; 2], into: [f64; 2], up: [f64; 2]) -> Box {
        let (a, b) = (self.place(along[0], into[0], up[0]), self.place(along[1], into[1], up[1]));
        Box(Vec3::new(a.x.min(b.x), a.y.min(b.y), a.z.min(b.z)), Vec3::new(a.x.max(b.x), a.y.max(b.y), a.z.max(b.z)))
    }
}

trait With {
    fn with(self, name: &str, value: impl Into<Value>) -> Self;
}

impl With for Table {
    fn with(mut self, name: &str, value: impl Into<Value>) -> Self {
        self.insert(name.into(), value.into());
        self
    }
}

fn vec3([x, y, z]: [f64; 3]) -> Vec3 {
    Vec3::new(x, y, z)
}

fn list(v: Vec3) -> Value {
    Value::Array(vec![v.x.into(), v.y.into(), v.z.into()])
}
