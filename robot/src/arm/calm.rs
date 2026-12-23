//! How to calm a box that swings in few ropes. Pulling harder in a stiff rope does not stop a pendulum: the ropes have to be let out and
//! taken in while it swings, as a crane driver moves the crane after the load.
//!
//! The answer is worked out from what it weighs and how it hangs: how fast to let out each rope for every way the box can be off, for every
//! way it can be moving, and for what is let out already (a linear-quadratic regulator).

use math::{Quat, Vec3};

use super::{Arm, G, JOINTS, Posture, ropes, vec3};

/// The box's place and turn, how fast both change, and how much longer each of three ropes is than it was.
const N: usize = 15;
type Table = [[f64; N]; N];
/// How fast each rope is let out (m/s), for each number that is off.
pub type Gains = [[f64; N]; 3];

/// SIM: what is as bad as what. The box so far off (m), turned so far (rad), moving so fast (m/s), turning so fast (rad/s), a rope so
/// much longer than it was (m); and a rope let out so fast (m/s): a winch that jerks shakes the box in its stiff ropes.
const OFF: [f64; 5] = [0.01, 0.02, 0.1, 0.2, 0.05];
const FAST: f64 = 0.05;
/// It reckons with acting this often (s).
const STEP_S: f64 = 0.01;

/// For the arm as it holds itself, hanging still.
pub fn gains(arm: &Arm, posture: &Posture) -> Option<Gains> {
    let (at, lean) = (vec3(posture.body), arm.lean(posture));
    let parts = arm.parts_of(at, lean, &posture.joints);
    let loads = arm.weights.iter().copied().chain(arm.load.map(|(was, kg)| (JOINTS, was, kg)));
    let loads: Vec<(Vec3, f64)> = loads.map(|(after, was, kg)| (parts[after].place(was) - at, kg)).collect();
    let (kg, middle) = loads.iter().fold((0.0, Vec3::ZERO), |(all, sum), (out, kg)| (all + kg, sum + *out * *kg));

    // How a push and a twist about the box's middle move it, everything stiff.
    let mut heavy = [[0.0; 6]; 6];
    for (out, kg) in &loads {
        let by: [Vec3; 6] = std::array::from_fn(|i| if i < 3 { axis(i) } else { axis(i - 3).cross(*out) });
        for (i, row) in heavy.iter_mut().enumerate() {
            for (k, sum) in row.iter_mut().enumerate() {
                *sum += kg * by[i].dot(by[k]);
            }
        }
    }
    let (box_kg, h) = (arm.weights.iter().find(|(after, ..)| *after == 0)?.2, arm.half);
    for (i, across) in [h.y * h.y + h.z * h.z, h.x * h.x + h.z * h.z, h.x * h.x + h.y * h.y].into_iter().enumerate() {
        heavy[i + 3][i + 3] += box_kg * across / 3.0;
    }
    let light = inverse(heavy)?;

    // The push and the twist on it when it is a little off, the ropes as long as they are.
    let pulls = ropes::carry(&arm.ropes, at, lean, kg * G);
    let long = |at: Vec3, turn: Quat| arm.ropes.iter().map(move |rope| (rope.hook - at - turn.rotate(rope.on_body)).len());
    let slack: Vec<f64> = long(at, lean).zip(&pulls).map(|(long, pull)| long - pull / arm.rope_n_m).collect();
    let pushed = |by: Vec3, turned: Vec3| {
        let turn = Quat::from_axis_angle(turned.normalized_or(Vec3::Z), turned.len());
        let (at, now) = (at + by, turn.mul(lean));
        let pulls: Vec<f64> = long(at, now).zip(&slack).map(|(long, slack)| (long - slack) * arm.rope_n_m).collect();
        let (push, twist) = ropes::gives(&arm.ropes, at, now, &pulls);
        six(push - Vec3::Z * (kg * G), twist + turn.rotate(middle).cross(-Vec3::Z * G))
    };
    const TINY: f64 = 1e-5;
    let mut goes = [[0.0; N]; N];
    for i in 0..6 {
        let by = |much: f64| if i < 3 { pushed(axis(i) * much, Vec3::ZERO) } else { pushed(Vec3::ZERO, axis(i - 3) * much) };
        let (more, less) = (by(TINY), by(-TINY));
        for row in 0..6 {
            goes[row + 6][i] = (0..6).map(|k| light[row][k] * (more[k] - less[k]) / (2.0 * TINY)).sum();
        }
        goes[i][i + 6] = 1.0;
    }
    let mut moves = [[0.0; 3]; N];
    for (n, rope) in arm.ropes.iter().enumerate().take(3) {
        let out = lean.rotate(rope.on_body);
        let way = (rope.hook - at - out).normalized_or(Vec3::Z) * -arm.rope_n_m;
        let push = six(way, out.cross(way));
        for row in 0..6 {
            goes[row + 6][n + 12] = (0..6).map(|k| light[row][k] * push[k]).sum();
        }
        moves[n + 12][n] = 1.0;
    }

    // The same from one step to the next.
    let (mut after, mut sum, mut term) = (one(), one(), one());
    for n in 1..12 {
        term = times(&term, &goes).map(|row| row.map(|x| x * STEP_S / n as f64));
        after = plus(&after, &term);
        sum = plus(&sum, &term.map(|row| row.map(|x| x / (n + 1) as f64)));
    }
    let moves: [[f64; 3]; N] = std::array::from_fn(|i| std::array::from_fn(|n| (0..N).map(|k| sum[i][k] * moves[k][n] * STEP_S).sum()));

    // What it costs to be off, all the time from now on (the Riccati equation, by doubling).
    let mut cost: Table = std::array::from_fn(|i| std::array::from_fn(|k| if i == k { OFF[i / 3].powi(-2) } else { 0.0 }));
    let mut spread: Table = std::array::from_fn(|i| std::array::from_fn(|k| (0..3).map(|n| moves[i][n] * moves[k][n]).sum::<f64>() * FAST * FAST));
    let mut now = after;
    for _ in 0..14 {
        let back = inverse(plus(&one(), &times(&spread, &cost)))?;
        let half = times(&now, &back);
        let (next, wider) = (times(&half, &now), times(&times(&half, &spread), &turned(&now)));
        let more = times(&times(&turned(&now), &times(&cost, &back)), &now);
        (now, spread, cost) = (next, plus(&spread, &wider), plus(&cost, &more));
    }
    let by_cost: [[f64; N]; 3] = std::array::from_fn(|n| std::array::from_fn(|k| (0..N).map(|i| moves[i][n] * cost[i][k]).sum()));
    let left = inverse(std::array::from_fn::<[f64; 3], 3, _>(|n| {
        std::array::from_fn(|m| (0..N).map(|i| by_cost[n][i] * moves[i][m]).sum::<f64>() + if n == m { FAST.powi(-2) } else { 0.0 })
    }))?;
    let gains: Gains = std::array::from_fn(|n| {
        std::array::from_fn(|k| -(0..3).map(|m| left[n][m] * (0..N).map(|i| by_cost[m][i] * after[i][k]).sum::<f64>()).sum::<f64>())
    });
    gains.iter().flatten().all(|gain| gain.is_finite()).then_some(gains)
}

/// How fast to let out each rope, with the box off by so much, and the ropes longer by so much already.
pub fn let_out(gains: &Gains, off: Vec3, turned: Vec3, speed: Vec3, turning: Vec3, longer: [f64; 3]) -> [f64; 3] {
    let is = [off, turned, speed, turning, vec3(longer)];
    gains.map(|rope| (0..N).map(|k| rope[k] * is[k / 3].get(k % 3)).sum())
}

fn axis(i: usize) -> Vec3 {
    [Vec3::X, Vec3::Y, Vec3::Z][i]
}

fn six(a: Vec3, b: Vec3) -> [f64; 6] {
    [a.x, a.y, a.z, b.x, b.y, b.z]
}

fn one() -> Table {
    std::array::from_fn(|i| std::array::from_fn(|k| if i == k { 1.0 } else { 0.0 }))
}

fn turned(a: &Table) -> Table {
    std::array::from_fn(|i| std::array::from_fn(|k| a[k][i]))
}

fn plus(a: &Table, b: &Table) -> Table {
    std::array::from_fn(|i| std::array::from_fn(|k| a[i][k] + b[i][k]))
}

fn times(a: &Table, b: &Table) -> Table {
    let mut all = [[0.0; N]; N];
    for (row, a) in all.iter_mut().zip(a) {
        for (a, b) in a.iter().zip(b) {
            for (sum, b) in row.iter_mut().zip(b) {
                *sum += a * b;
            }
        }
    }
    all
}

/// By elimination, the largest number of each column first.
fn inverse<const M: usize>(mut a: [[f64; M]; M]) -> Option<[[f64; M]; M]> {
    let mut b: [[f64; M]; M] = std::array::from_fn(|i| std::array::from_fn(|k| if i == k { 1.0 } else { 0.0 }));
    for i in 0..M {
        let best = (i..M).max_by(|x, y| a[*x][i].abs().total_cmp(&a[*y][i].abs()))?;
        a.swap(i, best);
        b.swap(i, best);
        let by = a[i][i];
        if by.abs() < 1e-300 {
            return None;
        }
        (a[i], b[i]) = (a[i].map(|x| x / by), b[i].map(|x| x / by));
        let (row_a, row_b) = (a[i], b[i]);
        for k in (0..M).filter(|k| *k != i) {
            let by = a[k][i];
            for j in 0..M {
                a[k][j] -= by * row_a[j];
                b[k][j] -= by * row_b[j];
            }
        }
    }
    Some(b)
}
