// Carrying a long thing to its place turned about the upright by some more degrees, so that it lies wholly on the table there.

import { after, back, degrees, minus, plus, radians, rotated, turned, up } from "../sums/geometry.ts";
import { type Grip, palmTo } from "../hand/grip.ts";

/** The hand goes and turns about the upright so that the thing's middle comes `high` over its place, turned `extra` more. */
function bring(grip: Grip, high: number, m_s: number, extra: number) {
  const thing = world.body(grip.thing), palm = world.body("palm");
  const left = after(grip.goal.turn, back(thing.turn)), angle = degrees(2 * Math.atan2(left[3], left[0])) + extra;
  const round = turned(((angle + 180) % 360 + 360) % 360 - 180, [0, 0, 1]);
  const to = plus(plus(grip.goal.at, rotated(round, minus(palm.at, thing.at))), up(high));
  palmTo(to, { turn: after(round, palm.turn), m_s, rad_s: radians(30) });
}

/** Moves until the thing is `high` over its place, turned `extra` degrees more about the upright than it is to stand. */
export function carry_across(grip: Grip, { high = 0.095, extra = 90 } = {}) {
  doing("Carry");
  bring(grip, high, 0.15, extra);
}

/**
 * Down over its place, turned `extra` more, until the lowest part of the hand is `clear` over the table (or the thing stands
 * there, if the hand reaches no lower than it).
 */
export function lower_across(grip: Grip, { extra = 90, clear = 0.002 } = {}) {
  doing("Lower");
  robot.relax();
  const names = world.names().find(p => p.motors.length > 0)!.bodies;
  const lowest = () => Math.min(...names.map(n => world.body(n).corners).filter(c => c).flatMap(c => c!.map(p => p[2])));
  const thing = world.body(grip.thing);
  const above = Math.max(0, Math.min(thing.at[2] - grip.goal.at[2], lowest() - clear));
  bring(grip, thing.at[2] - grip.goal.at[2] - above, 0.12, extra);
}
