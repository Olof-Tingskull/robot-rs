// Taking a flat thing that sticks out over the table's edge: the palm flat on it, the fingers lying back over it, the thumb down
// past its edge and bent in under it, then pressed up by its root's motor. Every number is GUESS or found by trying (SIM).

import { plus, radians } from "../sums/geometry.ts";
import { type Grip, PALM, palmTo } from "../hand/grip.ts";

const ROOT = 0.017;           // SIM: from the thing's edge back to the palm's middle, so that the thumb hangs just past the edge
const ASIDE = 0.02;           // SIM: from the palm's middle to where the bent thumb's end lies, across (the hand goes this much to +y)

/**
 * High up, the thumb turned straight down from the palm; then down with the palm on the thing just inside its near edge and
 * the thumb hanging past that edge. `over`: how far over the thing the palm stays.
 */
export function thumb_past_edge(grip: Grip, { over = 0.001, back = ROOT, aside = ASIDE } = {}) {
  doing("Approach");
  const thing = world.body(grip.thing), edge = Math.max(...thing.corners!.map(c => c[0]));
  const x = edge - back, y = thing.at[1] + aside, z = grip.high + PALM + over;
  palmTo([x + 0.06, y, Math.max(world.body("palm").at[2], z + 0.14)], { m_s: 0.15 });
  robot.wind("thumb_flex", 0, 20);
  robot.turn("thumb_lift", radians(90));
  run(0.8);
  palmTo([x, y, z + 0.12]);
  palmTo([x, y, z], { m_s: 0.05 });
  run(0.2);
}

/**
 * The thumb bends in under the thing (`flex`, `pull` on its string), then its root turns in towards `lift` degrees, pressing
 * the thing up against the palm. `fingers`: how hard the fingers' string pulls them down onto it meanwhile.
 */
export function thumb_under(grip: Grip, { flex = 1, pull = 100, lift = 50, fingers = 0, wait = 0.8 } = {}) {
  doing("Close");
  if (fingers > 0) robot.wind("fingers_base", 1, fingers);
  robot.wind("thumb_flex", flex, pull);
  run(wait);
  robot.turn("thumb_lift", radians(lift));
  run(wait);
}

/** Lets go: the thumb's root turns back out and down, its string slackens so that it hangs straight, the fingers lift off. */
export function thumb_out(grip: Grip, { wait = 0.8 } = {}) {
  doing("Release");
  robot.relax();
  robot.turn("thumb_lift", radians(90));
  run(wait / 2);
  robot.wind("thumb_flex", 0, 20);
  robot.wind("fingers_base", grip.open.base, 100);
  run(wait);
}
