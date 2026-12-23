// Turning the thumb's swing before it goes down past the edge, so that its inside meets the thing's edge square, not with its side.

import { radians } from "../sums/geometry.ts";
import type { Grip } from "../hand/grip.ts";

/** The thumb's root swings to `deg` degrees (negative: as far from the fingers as it goes), the rest of the hand as it is. */
export function swing_thumb(_grip: Grip, { deg = -10, wait = 0.4 } = {}) {
  doing("Approach");
  robot.turn("thumb_swing", radians(deg));
  run(wait);
}
