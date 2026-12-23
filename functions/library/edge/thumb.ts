// Turning the thumb down past the table's edge where the hand already is, while the fingers go on holding the thing.

import { radians } from "../sums/geometry.ts";
import type { Grip } from "../hand/grip.ts";

/** The thumb's string slackens and its root turns `down` degrees, so that it hangs straight down past the edge. */
export function thumb_down(_grip: Grip, { down = 90, wait = 0.8 } = {}) {
  doing("Approach");
  robot.wind("thumb_flex", 0, 20);
  robot.turn("thumb_lift", radians(down));
  run(wait);
}
