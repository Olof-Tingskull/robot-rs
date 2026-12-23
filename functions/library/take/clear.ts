// Letting go of a thing that would catch on the hand: opened wide, then away.

import { lift } from "./held.ts";
import type { Grip } from "../hand/grip.ts";

/**
 * After letting go: opens wider than it was opened (fingers' ends straight, fingers less bent at the palm, thumb out and not
 * swung in), waits, then lifts straight up, so that nothing drags or rolls the thing. `base`: how far the fingers stay wound at
 * the palm (0 open, 1 closed); `thumb`: the thumb's root (degrees).
 */
export function open_and_leave(grip: Grip, { base = 0.55, thumb = 90, wait = 0.6 } = {}) {
  doing("Retract");
  robot.relax();
  robot.wind("fingers_tips", 0);
  robot.wind("fingers_base", Math.min(base, grip.open.base));
  robot.turn("thumb_lift", thumb * Math.PI / 180);
  robot.turn("thumb_swing", 0);
  run(wait);
  lift(grip);
  doing("Done");
  run(0.6);
}
