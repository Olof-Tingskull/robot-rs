//! The arm that hangs in ropes, in the kitchen.

use runner::live::{Live, Order, Wanted};
use serde_json::json;

fn hand(live: &Live) -> [f64; 3] {
    serde_json::from_value(live.look("hand", None).unwrap()["body"]["at"].clone()).unwrap()
}

fn off_mm(a: [f64; 3], b: [f64; 3]) -> f64 {
    1000.0 * (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt()
}

/// Sends the hand to a place and gives how far off its way it was at worst, and when it had come there (mm).
fn go(live: &mut Live, to: [f64; 3], stills: bool) -> (f64, f64) {
    let wanted = json!({ "aims": [{ "at": to }], "free": [0.03, 0.02], "near": [0.008, 0.0], "speed": 0.8 });
    let way = live.way(&serde_json::from_value::<Wanted>(wanted).unwrap()).unwrap();
    live.order(Order::Still { on: stills }).unwrap();
    let seconds = way.seconds();
    live.order(Order::Follow { way }).unwrap();
    let mut worst = 0.0_f64;
    for _ in 0..(seconds / 0.01) as usize {
        live.run(0.01);
        worst = worst.max(live.behind_m() * 1000.0);
    }
    live.run(0.5);
    (worst, off_mm(hand(live), to))
}

#[test]
fn it_goes_where_it_is_sent_and_does_not_swing() {
    let mut live = Live::open("kitchen").unwrap();
    for to in [[1.6, 2.6, 1.3], [2.9, 2.2, 1.0], [1.3, 3.0, 1.6], [2.4, 2.0, 0.9]] {
        let (worst, end) = go(&mut live, to, true);
        println!("{to:?}: at worst {worst:.1} mm off its way, {end:.2} at the end");
        assert!(worst < 25.0 && end < 2.0);
    }
}

/// How much the hand has swayed in the last second (mm).
fn sways(live: &mut Live) -> f64 {
    let mut places = Vec::new();
    for _ in 0..50 {
        live.run(0.02);
        places.push(hand(live));
    }
    places.iter().map(|at| off_mm(*at, places[0])).fold(0.0, f64::max)
}

#[test]
fn in_three_ropes_it_swings_until_its_instinct_calms_it() {
    let after = |stills: bool| {
        let mut live = Live::open("kitchen@arm_three").unwrap();
        live.order(Order::Still { on: stills }).unwrap();
        live.run(9.0);
        sways(&mut live)
    };
    let (calmed, left) = (after(true), after(false));
    println!("in ten seconds: {calmed:.1} mm, and {left:.1} mm if it does nothing");
    assert!(calmed < 5.0 && left > 5.0 * calmed);
}

#[test]
fn with_the_hand_on_it_the_palm_goes_where_it_is_sent_and_stands_still() {
    let mut live = Live::open("hand_and_arm/from_above/round/egg@arm_hand").unwrap();
    let palm = |live: &Live| -> [f64; 3] { serde_json::from_value(live.look("palm", None).unwrap()["body"]["at"].clone()).unwrap() };
    let to = [0.05, 0.03, 0.40];
    live.order(serde_json::from_value(json!({ "do": "go", "body": "palm", "to": to, "turn": null, "m_s": 0.15, "rad_s": 1.0 })).unwrap()).unwrap();
    live.arrive().unwrap();
    let there = palm(&live);
    live.run(1.0);
    let after = palm(&live);
    println!("{:.2} mm off, {:.2} mm moved in a second", off_mm(there, to), off_mm(after, there));
    assert!(off_mm(after, to) < 1.0 && off_mm(after, there) < 1.5);
}
