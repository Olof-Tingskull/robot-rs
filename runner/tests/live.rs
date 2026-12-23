//! The world that is steered piece by piece.

use runner::live::Live;
use serde_json::json;

fn phone() -> Live {
    Live::open("hand/from_above/boxes/phone").unwrap()
}

fn at(live: &Live, body: &str, t: Option<f64>) -> [f64; 3] {
    serde_json::from_value(live.look(body, t).unwrap()["body"]["at"].clone()).unwrap()
}

#[test]
fn everything_has_a_name_and_can_be_asked_about() {
    let live = phone();
    let parts = live.list()["parts"].as_array().unwrap().clone();
    assert_eq!(parts.len(), 3, "the floor, the phone and the hand the robot brought");
    for part in parts {
        for kind in ["bodies", "joints", "motors", "strings"] {
            for name in part[kind].as_array().unwrap() {
                live.look(name.as_str().unwrap(), None).unwrap();
            }
        }
    }
    assert_eq!(live.look("phone", None).unwrap()["body"]["corners"].as_array().unwrap().len(), 8);
    assert!(live.look("telephone", None).is_err());
}

fn order(live: &mut Live, order: serde_json::Value) -> Result<(), String> {
    live.order(serde_json::from_value(order).unwrap())
}

#[test]
fn an_order_stays_until_it_is_told_otherwise() {
    let mut live = phone();
    order(&mut live, json!({ "do": "pull", "string": "fingers_base", "newtons": 20.0 })).unwrap();
    order(&mut live, json!({ "do": "turn", "motor": "thumb_lift", "radians": 1.0 })).unwrap();
    live.run(1.0);
    let string = live.look("fingers_base", None).unwrap()["string"].clone();
    assert!((string["pulls"].as_f64().unwrap() - 20.0).abs() < 0.5, "{string}");
    assert!((live.look("thumb_lift", None).unwrap()["joint"]["at"].as_f64().unwrap() - 1.0).abs() < 0.05);
}

#[test]
fn an_instinct_tightens_by_itself_until_it_is_content_or_switched_off() {
    let tightens = |live: &Live| live.look("fingers_base", None).unwrap()["string"]["may_pull"].as_f64().unwrap();
    let hold = json!({ "do": "hold", "thing": "phone", "by": "thumb", "newtons": 3.0,
        "tighten": [{ "what": "pull", "name": "fingers_base", "a_second": 50.0, "until": 30.0 }] });
    let mut live = phone();
    order(&mut live, hold.clone()).unwrap();
    live.run(0.2);
    assert!((tightens(&live) - 10.0).abs() < 1e-6, "nothing is felt, so it goes on: {}", tightens(&live));
    order(&mut live, json!({ "do": "relax" })).unwrap();
    live.run(0.5);
    assert!((tightens(&live) - 10.0).abs() < 1e-6, "off: the string stays as it was");
    order(&mut live, hold).unwrap();
    live.run(1.0);
    assert_eq!(tightens(&live), 30.0, "never past its end");
}

fn go(body: &str) -> serde_json::Value {
    json!({ "do": "go", "body": body, "to": [0.0, 0.0, 0.12], "turn": null, "m_s": 0.2, "rad_s": 1.0 })
}

#[test]
fn going_back_gives_the_same_again_and_the_past_can_be_asked_about() {
    let mut live = phone();
    order(&mut live, go("palm")).unwrap();
    order(&mut live, json!({ "do": "pull", "string": "fingers_base", "newtons": 30.0 })).unwrap();
    live.run(0.5);
    live.run(0.5);
    let (palm, tip) = (at(&live, "palm", None), at(&live, "index_3", None));
    assert!((palm[2] - 0.12).abs() < 1e-6, "it arrives: {palm:?}");
    assert!(at(&live, "palm", Some(0.1))[2] > 0.18, "it was still high up then");

    live.back(0.5);
    assert!((live.time() - 0.5).abs() < 0.02);
    live.run(1.0 - live.time());
    assert_eq!((palm, tip), (at(&live, "palm", None), at(&live, "index_3", None)));
}

#[test]
fn a_motor_that_follows_another_says_so() {
    let wrong = order(&mut phone(), json!({ "do": "turn", "motor": "thumb_roll", "radians": 0.5 })).unwrap_err();
    assert!(wrong.contains("follows 'thumb_lift'"), "{wrong}");
}

#[test]
fn what_moves_by_itself_cannot_be_placed() {
    assert!(order(&mut phone(), go("phone")).is_err());
}

#[test]
fn a_world_comes_back_exactly_from_its_orders() {
    let mut live = phone();
    live.called("take", json!({}));
    order(&mut live, json!({ "do": "pull", "string": "fingers_base", "newtons": 20.0 })).unwrap();
    live.run(0.213);
    order(&mut live, go("palm")).unwrap();
    live.run(0.7);
    let on_disk = serde_json::from_str(&live.so_far().to_string()).unwrap();
    let mut back = Live::from("hand/from_above/boxes/phone", &on_disk).unwrap();
    assert_eq!(back.so_far(), live.so_far());
    live.run(0.5);
    back.run(0.5);
    assert!(live.pictures().eq(back.pictures()), "not the same");
    assert_eq!(at(&live, "phone", None), at(&back, "phone", None));
}
