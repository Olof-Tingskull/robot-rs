// For things that stand on a narrow edge: the fingertips curled, and thumb and fingers opened together.

import { radians } from "../sums/geometry.ts";
import type { Grip } from "../hand/grip.ts";

/**
 * After coming down: the fingers' ends curl in to `share` of their way (0 open, 1 closed), so that they stand upright beside
 * the thing, as low as the thumb, and stiff (`newtons`). Then a thumb leaning in presses at the same height and nothing tips.
 */
export function curl_tips(_grip: Grip, { share = 0.1, newtons = 150, wait = 0.5 } = {}) {
  doing("Approach");
  robot.wind("fingers_tips", share, newtons);
  run(wait);
}

/**
 * Lets go of a thing standing on the floor, pressed between two springy sides: the fingers slacken to `slack` newtons over
 * `fingers_seconds` while the thumb opens over `seconds`, so that neither shoves it. Then the fingers' ends straighten, the
 * hand moves `aside` away from the thing (to the fingers' side), and up `high`.
 */
export function let_go_together(grip: Grip, { seconds = 0.3, fingers_seconds = 0, slack = 3, thumb = 10, aside = 0.008, high = 0.1 } = {}) {
  doing("Release");
  robot.relax();
  const t0 = world.motor("thumb_lift"), t1 = radians(grip.open.thumb + thumb);
  const p0 = Math.min(world.string("fingers_base").pulls, 200);
  const steps = Math.max(1, Math.round(Math.max(seconds, fingers_seconds) / 0.02));
  for (let i = 1; i <= steps; i++) {
    const t = i * 0.02;
    const u = seconds > 0 ? Math.min(1, t / seconds) : 1, v = fingers_seconds > 0 ? Math.min(1, t / fingers_seconds) : 1;
    robot.turn("thumb_lift", t0 + (t1 - t0) * u);
    robot.pull("fingers_base", p0 + (slack - p0) * v);
    run(0.02);
  }
  run(0.3);
  robot.wind("fingers_tips", 0, 40);
  run(0.3);
  doing("Retract");
  const palm = world.body("palm").at;
  const to: [number, number, number] = [palm[0] - grip.side[0] * aside, palm[1] - grip.side[1] * aside, palm[2]];
  robot.go({ to, m_s: 0.03 });
  robot.arrive();
  robot.go({ to: [to[0], to[1], to[2] + high], m_s: 0.1 });
  robot.arrive();
  doing("Done");
  run(0.5);
}
