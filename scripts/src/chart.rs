//! Curves over time, for whoever steers with scripts: one panel under another, each with its own scale.

use serde::Deserialize;

use crate::image::{Color, Image, LETTER};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Chart {
    pub title: String,
    /// What is along the bottom, and its values.
    pub along: String,
    pub x: Vec<f64>,
    pub panels: Vec<Vec<Curve>>,
    /// Upright lines with a word: where something happened.
    pub marks: Vec<(f64, String)>,
}

#[derive(Deserialize)]
pub struct Curve {
    pub name: String,
    /// None: not known just then.
    pub y: Vec<Option<f64>>,
}

const WIDE: usize = 1100;
const PANEL: usize = 240;
const ROOM: (usize, usize) = (100, 30);
const INK: Color = [40, 40, 40];
const LINE: Color = [215, 213, 206];
const COLORS: [Color; 8] =
    [[33, 102, 196], [214, 69, 40], [34, 145, 80], [160, 80, 190], [205, 140, 0], [0, 150, 160], [120, 90, 60], [100, 100, 100]];

pub fn draw(chart: &Chart) -> Result<Image, String> {
    let (first, last) = ends(chart.x.iter().copied()).ok_or("there is nothing to draw")?;
    let mut image = Image::new(WIDE, ROOM.1 + chart.panels.len() * PANEL + 2 * LETTER.1, [250, 249, 246]);
    image.words(10, 6, &chart.title, INK);
    let place_x = |x: f64| ROOM.0 as f64 + (x - first) / (last - first) * (WIDE - ROOM.0 - 20) as f64;
    for (n, curves) in chart.panels.iter().enumerate() {
        let top = ROOM.1 + n * PANEL + LETTER.1;
        let high = PANEL - 2 * LETTER.1;
        let Some((low, most)) = ends(curves.iter().flat_map(|c| c.y.iter().flatten().copied())) else { continue };
        let place_y = |y: f64| top as f64 + (most - y) / (most - low) * high as f64;
        for step in steps(low, most) {
            image.line((ROOM.0 as f64, place_y(step)), ((WIDE - 20) as f64, place_y(step)), 1, LINE);
            image.words(6, (place_y(step) as usize).saturating_sub(7), &short(step), INK);
        }
        for step in steps(first, last) {
            image.line((place_x(step), top as f64), (place_x(step), (top + high) as f64), 1, LINE);
            image.words(place_x(step) as usize - 12, top + high + 4, &short(step), INK);
        }
        // The words lie under one another where they would meet, and are left out where there is no room.
        let mut taken = [0usize; 9];
        for (at, word) in chart.marks.iter().filter(|(at, _)| (first..=last).contains(at)) {
            image.line((place_x(*at), top as f64), (place_x(*at), (top + high) as f64), 1, [185, 185, 185]);
            let from = place_x(*at) as usize + 4;
            if let Some(row) = taken.iter().position(|end| *end < from).filter(|_| n == 0) {
                image.words(from, top + 4 + row * LETTER.1, word, [110, 110, 110]);
                taken[row] = from + word.chars().count() * LETTER.0;
            }
        }
        let mut right = ROOM.0;
        for (curve, color) in curves.iter().zip(COLORS.iter().cycle()) {
            image.words(right, top - LETTER.1, &curve.name, *color);
            right += (curve.name.chars().count() + 2) * LETTER.0;
            let points: Vec<_> = chart.x.iter().zip(&curve.y).map(|(x, y)| y.map(|y| (place_x(*x), place_y(y)))).collect();
            for two in points.windows(2) {
                if let [Some(a), Some(b)] = two {
                    image.line(*a, *b, 2, *color);
                }
            }
        }
    }
    image.words(ROOM.0, image.high - LETTER.1, &chart.along, INK);
    Ok(image)
}

/// The least and the most, a little apart if they are the same.
fn ends(values: impl Iterator<Item = f64>) -> Option<(f64, f64)> {
    let (low, high) = values.filter(|v| v.is_finite()).fold((f64::MAX, f64::MIN), |(low, high), v| (low.min(v), high.max(v)));
    (low <= high).then(|| if high - low < 1e-9 { (low - 1e-3, high + 1e-3) } else { (low, high) })
}

/// Round numbers between two others, about five of them.
fn steps(low: f64, high: f64) -> Vec<f64> {
    let rough = (high - low) / 5.0;
    let ten = 10f64.powf(rough.log10().floor());
    let step = [1.0, 2.0, 5.0, 10.0].map(|k| k * ten).into_iter().find(|s| *s >= rough).unwrap_or(rough);
    ((low / step).ceil() as i64..=(high / step).floor() as i64).map(|n| n as f64 * step).collect()
}

fn short(v: f64) -> String {
    let text = format!("{v:.4}");
    let text = text.trim_end_matches('0').trim_end_matches('.');
    if text == "-0" { "0".into() } else { text.into() }
}
