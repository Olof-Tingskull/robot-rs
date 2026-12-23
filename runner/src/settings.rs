//! A run's settings: the words after the robot's name, `arm_hand+picked+rough+physics=rough`. They go into the systems and change no
//! system's version. `-2` after a word is the second lot of what is drawn by chance.

use serde_json::Value;

use crate::systems::hardware::motors;

pub struct Word<'a> {
    /// `physics` in `physics=rough`. What is said without it is about the motors.
    pub kind: Option<&'a str>,
    pub is: &'a str,
    pub lot: u64,
}

pub fn words(name: &str) -> impl Iterator<Item = Word<'_>> {
    name.split('+').skip(1).map(|word| {
        let (kind, word) = word.split_once('=').map_or((None, word), |(kind, word)| (Some(kind), word));
        let (is, lot) = word.rsplit_once('-').and_then(|(word, lot)| Some((word, lot.parse().ok()?))).unwrap_or((word, 1));
        Word { kind, is, lot }
    })
}

/// As they are saved with the run. Nothing said, nothing set.
pub fn settings(name: &str) -> Result<Value, String> {
    let mut set = serde_json::Map::new();
    for Word { kind, is, lot } in words(name) {
        let kind = match kind {
            Some(kind) => kind,
            None if motors::is_build(is)? => "motors",
            None => "faults",
        };
        let is = if lot == 1 { is.to_string() } else { format!("{is}, lot {lot}") };
        let before = set.get(kind).and_then(Value::as_str).filter(|_| kind == "faults").map(|before| format!("{before} + "));
        set.insert(kind.into(), (before.unwrap_or_default() + &is).into());
    }
    Ok(Value::Object(set))
}

/// Chance that comes out the same every time.
pub struct Luck(pub u64);

impl Luck {
    /// Up to so much, to either side.
    pub fn about(&mut self, most: f64) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        most * (2.0 * (self.0 >> 11) as f64 / (1u64 << 53) as f64 - 1.0)
    }
}
