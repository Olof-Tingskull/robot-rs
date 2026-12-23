// Letting go of a thing held with the thumb swung in: opened without sweeping the thumb across it, then straight up.

import { lift } from "./held.ts";
import type { Grip } from "../hand/grip.ts";

/**
 * After letting go: the fingers' ends straighten and the fingers open to `base` at the palm (0 open, 1 closed), the thumb's root
 * goes out to `thumb` degrees, but the thumb stays swung as it is, so that it does not sweep across the thing. Waits, then lifts
 * straight up, and only then swings the thumb back.
 */
export function open_keep_swing(grip: Grip, { base = 0.55, thumb = 90, wait = 0.6 } = {}) {
  doing("Retract");
  robot.relax();
  robot.wind("fingers_tips", 0);
  robot.wind("fingers_base", Math.min(base, grip.open.base));
  robot.turn("thumb_lift", thumb * Math.PI / 180);
  run(wait);
  lift(grip);
  robot.turn("thumb_swing", 0);
  doing("Done");
  run(0.6);
}
