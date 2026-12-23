// Leaving a flat thing that sticks out over the edge, without the thumb catching on it.

import { type Grip, palmTo } from "../hand/grip.ts";

/**
 * After letting go: the palm rises a hair off the thing, slides `out` straight away from its middle (along the floor), so that
 * the thumb hanging past its edge comes free, then goes up `high`.
 */
export function slide_off(grip: Grip, { out = 0.03, hair = 0.002, high = 0.1, m_s = 0.04 } = {}) {
  doing("Retract");
  const me = world.body(grip.thing).at, p = world.body("palm").at;
  const dx = p[0] - me[0], dy = p[1] - me[1], n = Math.hypot(dx, dy) || 1;
  palmTo([p[0], p[1], p[2] + hair], { m_s: 0.02 });
  palmTo([p[0] + out * dx / n, p[1] + out * dy / n, p[2] + hair], { m_s });
  const q = world.body("palm").at;
  palmTo([q[0], q[1], q[2] + high], { m_s: 0.1 });
}
