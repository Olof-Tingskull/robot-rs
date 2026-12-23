// Taking a flat thing from the table's edge: drawn out over the edge with the fingers pressing on it, then the fingers hooked
// in under what sticks out, the palm and the thumb on top. Every number is GUESS or found by trying (SIM) if nothing else is said.

import { after, plus, radians, turned } from "../sums/geometry.ts";
import { type Grip, PALM, palmTo } from "../hand/grip.ts";
import { stands_on } from "../look/touches.ts";

const KNUCKLE = 0.031;        // SIM: from the thing's edge back to the palm's middle, so the bent fingers come down free of the edge
const FREE = 0.004;           // how far over the thing the palm stays while the fingers press it along
const FLAT = turned(90, [0, 1, 0]);          // the palm flat, its inside down, the fingers towards -x
const OUT = after(turned(180, [0, 0, 1]), FLAT); // the same, the fingers towards +x

/** The near edge of what the thing stands on (+x) and how far the thing reaches towards it. */
function edges(grip: Grip) {
  const table = world.body(stands_on(grip.thing)).corners!, thing = world.body(grip.thing).corners!;
  return { table: Math.max(...table.map(c => c[0])), thing: Math.max(...thing.map(c => c[0])) };
}

/** The hand flat: fingers straight, the thumb raised a little above the palm's plane. */
export function flat_hand(grip: Grip) {
  doing("PreOpen");
  grip.open = { base: 0, tips: 0, thumb: -10, swing: 0 };
  robot.wind("fingers_base", 0, 100); robot.wind("fingers_tips", 0, 60); robot.wind("thumb_flex", 0, 20);
  robot.turn("thumb_lift", radians(-10)); robot.turn("thumb_swing", 0);
  run(0.6);
}

/**
 * The flat hand over the thing, the fingers pressing it down (`pull` on their string), drawn towards the near edge until it
 * sticks out `out` over it; then the fingers lift off and the hand goes up.
 */
export function draw_to_edge(grip: Grip, { out = 0.05, pull = 150, m_s = 0.03 } = {}) {
  doing("Approach");
  const e = edges(grip);
  // The fingers point back from the palm (-x): the palm near the edge-side end, the fingers on the thing.
  const x = e.thing - 0.017, y = grip.middle[1], z = grip.high + PALM + FREE;
  palmTo([x, y, z + 0.05], { turn: FLAT });
  palmTo([x, y, z], { m_s: 0.05 });
  robot.wind("fingers_base", 1, pull);
  run(0.6);
  const go = e.table + out - e.thing;
  palmTo([x + go, y, z], { m_s });
  run(0.2);
  robot.wind("fingers_base", 0, 100);
  run(0.5);
  palmTo(plus(world.body("palm").at, [0, 0, 0.06]), { m_s: 0.1 });
}

/**
 * The hand turned round, the fingers pointing out over the edge, and down until the palm lies on the thing just inside its
 * edge, with the knuckles past it. `aside`: the palm this far to -y of the thing's middle, so that the thumb is on it.
 */
export function come_onto_edge(grip: Grip, { aside = 0.015, over = 0.001, knuckle = KNUCKLE } = {}) {
  doing("Approach");
  const e = edges(grip), thing = world.body(grip.thing);
  const x = e.thing - knuckle, y = thing.at[1] - aside, z = grip.high + PALM + over;
  palmTo([x, y, z + 0.06], { turn: OUT, m_s: 0.15, rad_s: 2 });
  palmTo([x, y, z], { m_s: 0.05 });
  run(0.2);
}

/** The fingers bend down past the edge, then their ends curl in under the thing and pull it up against the palm. */
export function hook_under(grip: Grip, { base = 100, tips = 1, pull = 100 } = {}) {
  doing("Close");
  robot.wind("fingers_base", 1, base);
  run(0.8);
  robot.wind("fingers_tips", tips, pull);
  run(1.0);
}

/** Lets go of a thing standing again with its edge out: the fingers' ends uncurl, then the fingers straighten. */
export function unhook(_grip: Grip, { wait = 0.6 } = {}) {
  doing("Release");
  robot.relax();
  robot.wind("fingers_tips", 0, 60);
  run(wait);
  robot.wind("fingers_base", 0, 100);
  run(wait);
}
