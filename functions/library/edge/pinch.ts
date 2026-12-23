// Pinching a long thin flat thing from above by its two ends, after it is drawn out to the edge: the thumb on the end out over the edge, the fingertips on the other.

import { measure, type Grip, palmTo } from "../hand/grip.ts";
import { come_down, open_to } from "../take/above.ts";
import { after, minus, plus, rotated, turned } from "../sums/geometry.ts";

const ENDS = ["index_3", "middle_3", "ring_3", "little_3"];
const REACH = 0.1;            // MEASURED: the fingertips and the thumb's end hang about this far below the palm

/** The lowest point of a body just now. */
const lowest = (name: string) => Math.min(...world.body(name).corners!.map(c => c[2]));

/**
 * The hand goes straight up to `high`, the thing is measured again where it now lies (its place to go stays as it was), and
 * the hand opens to take it from above along its length, by its two ends, with so much `room` besides its length. `swing`
 * (degrees): -10 turns the inside of the thumb's end square to the thing's end, so that it does not press with its edge.
 * `wall`: the fingers will stand still and the thumb lean in, else the other way round.
 */
export function open_along(grip: Grip, { high = 0.15, room = 0.009, swing = -10, wall = false } = {}) {
  doing("Approach");
  const p = world.body("palm").at;
  palmTo([p[0], p[1], Math.max(p[2], high)], { m_s: 0.1 });
  const now = measure();
  const way = now.way > 0 ? now.way - 90 : now.way + 90;
  Object.assign(grip, { ...now, goal: grip.goal, width: now.deep, deep: now.width, way });
  open_to(grip, { wall, room, swing });
}

/**
 * Down over the thing with its two ends between the thumb and the fingertips; the hand tips `pitch` degrees towards the thumb
 * (out over the edge), so that the thumb reaches lower than the thing and meets its end with the middle of its inside; then on
 * down until the fingertips are `tip` over the thing's underside.
 */
export function come_down_along(grip: Grip, { tip = 0.0005, along = 0, above = 0.015, pitch = 9 } = {}) {
  doing("Approach");
  come_down(grip, { high: above, along });
  if (pitch) {
    const [sx, sy] = grip.side, axis: Vector = [-sy, sx, 0];      // along the floor, across the way from fingers to thumb
    const palm = world.body("palm"), turn = turned(pitch, axis);
    const hang: Vector = [0, 0, -REACH], moved = minus(hang, rotated(turn, hang));
    palmTo(plus(palm.at, moved), { turn: after(turn, palm.turn), m_s: 0.03, rad_s: 0.3 });
  }
  const floor = Math.min(...world.body(grip.thing).corners!.map(c => c[2]));
  const ends = Math.min(...ENDS.map(lowest));
  const p = world.body("palm").at;
  palmTo([p[0], p[1], p[2] - (ends - floor - tip)], { m_s: 0.03 });
  run(0.2);
}
