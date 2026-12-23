// Taking a thing from the side, with the palm towards it. Every number is GUESS or found by trying (SIM) if nothing else is said.

import { after, minus, plus, rotated, times, turned } from "../sums/geometry.ts";
import { enough, form, type Grip, PALM, palmTo } from "../hand/grip.ts";

const BESIDE = -0.007;        // MEASURED: from the thumb's inside to the palm's middle, when the thumb stands out
const LOWEST = 0.044;         // how low the hand can go on its side

/** The fingers straight, the thumb out from the palm. */
export function open_wide(grip: Grip, { swing = 5 } = {}) {
  doing("PreOpen");
  grip.open = { base: 0, tips: 0, thumb: 90, swing };
  form(grip.open);
  run(0.6);
}

/**
 * In along the floor with the palm first, until it stands close before the thing with the thumb just beside it. `up`: this much
 * over its middle. `along` and `off`: this far on past the thumb's side, and this far back from the thing.
 */
export function come_in(grip: Grip, { up = 0, along = 0, off = 0 } = {}) {
  doing("Approach");
  const round = turned(grip.way - 90, [0, 0, 1]), ahead = rotated(round, [1, 0, 0]);
  grip.side = rotated(round, [0, 1, 0]);
  const before = grip.deep / 2 + PALM + 0.004 + off, across = grip.width / 2 + BESIDE - along;
  const [x, y] = plus(minus(grip.middle, times(ahead, before)), times(grip.side, across));
  const to: Vector = [x, y, Math.max(LOWEST, grip.middle[2] + up)];
  palmTo(minus(to, times(ahead, 0.11)), { turn: after(round, turned(-90, [1, 0, 0])) });
  palmTo(to);
}

/**
 * The fingers close round it, harder and harder, until the thumb feels so many `newtons`. `tips`: how hard their ends curl against how hard they bend at the palm.
 */
export function wrap(grip: Grip, { newtons = enough(grip, 1.5, 14), tips = 0.15, settle = 0.5, at_most = 2.5 } = {}) {
  doing("Close");
  robot.wind("fingers_base", 1, 0);
  robot.wind("fingers_tips", 1, 0);
  robot.hold(grip.thing, "thumb", newtons, [
    { what: "pull", name: "fingers_base", a_second: 100, until: 250 },
    { what: "pull", name: "fingers_tips", a_second: 100 * tips, until: 250 * tips },
  ]);
  until(() => world.press("thumb", grip.thing) >= newtons, at_most, 0.02);
  robot.relax();               // SIM: kept on while the thing settles against the palm, it presses a light thing askew
  run(settle);
}

/** The thumb off the thing first, then out the way it came. */
export function draw_back(grip: Grip) {
  doing("Retract");
  palmTo(plus(world.body("palm").at, times(grip.side, 0.012)), { m_s: 0.05 });
  const ahead = rotated(turned(grip.way - 90, [0, 0, 1]), [1, 0, 0]);
  palmTo(minus(world.body("palm").at, times(ahead, 0.12)));
  doing("Done");
  run(0.6);
}
