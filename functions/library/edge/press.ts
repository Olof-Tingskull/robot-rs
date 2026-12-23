// Moving a thin flat thing along the table under the palm pressed on it: further out over the edge, or back home after it is set down further out.

import { after, back, degrees, minus, plus, radians, rotated, turned, up } from "../sums/geometry.ts";
import { type Grip, palmTo } from "../hand/grip.ts";
import { stands_on } from "../look/touches.ts";

const NEAR = 0.001;

const span = (cs: Vector[], i: number) => [Math.min(...cs.map(c => c[i])), Math.max(...cs.map(c => c[i]))];

/** The palm, lying on the thing, goes `press` lower and slides along the floor until `left()` is near 0 (a few tries). */
function slide(left: () => Vector, press: number, m_s: number) {
  const p0 = world.body("palm").at;
  palmTo([p0[0], p0[1], p0[2] - press], { m_s: 0.01 });
  run(0.2);
  for (let i = 0; i < 6; i++) {
    const d = left();
    if (Math.hypot(d[0], d[1]) < NEAR) break;
    const p = world.body("palm").at, k = i === 0 ? 1 : 0.8;
    palmTo([p[0] + k * d[0], p[1] + k * d[1], p0[2] - press], { m_s: i === 0 ? m_s : 0.01 });
    run(0.2);
  }
  return p0[2];
}

/**
 * The palm lying on the thing (its far end under the palm) presses down `press` and slides it straight out (+x) until its
 * near end sticks out `out` past the table's near edge; the palm stays there, pressing, so that it cannot tip.
 */
export function press_out(grip: Grip, { out = 0.043, press = 0.0025, m_s = 0.02 } = {}) {
  doing("Approach");
  const edge = span(world.body(stands_on(grip.thing)).corners!, 0)[1];
  slide(() => [edge + out - span(world.body(grip.thing).corners!, 0)[1], 0, 0], press, m_s);
}

/** The hand goes and turns about the upright so that the thing's middle comes `high` over its place moved `out` (+x). */
function bring(grip: Grip, high: number, m_s: number, out: number) {
  const thing = world.body(grip.thing), palm = world.body("palm");
  const left = after(grip.goal.turn, back(thing.turn)), angle = degrees(2 * Math.atan2(left[3], left[0]));
  const round = turned(((angle + 180) % 360 + 360) % 360 - 180, [0, 0, 1]);
  const to = plus(plus(plus(grip.goal.at, [out, 0, 0]), rotated(round, minus(palm.at, thing.at))), up(high));
  palmTo(to, { turn: after(round, palm.turn), m_s, rad_s: radians(30) });
}

/** Moves until the thing is `high` over its place moved `out` further out over the near edge (+x), turned as it is to stand. */
export function carry_out(grip: Grip, { high = 0.095, out = 0.025 } = {}) {
  doing("Carry");
  bring(grip, high, 0.15, out);
}

/** Down until the thing stands on its place moved `out` further out over the near edge (+x). */
export function lower_out(grip: Grip, { out = 0.025 } = {}) {
  doing("Lower");
  robot.relax();
  bring(grip, 0, 0.12, out);
}

/**
 * Let go from below already (the thumb out), the palm lying on the thing presses down `press` and slides it back along the
 * table until its middle is on its place; then the palm rises `off` over where it lay, so that it no longer presses.
 */
export function press_home(grip: Grip, { press = 0.0025, m_s = 0.02, off = 0.003 } = {}) {
  doing("Release");
  const z = slide(() => minus(grip.goal.at, world.body(grip.thing).at), press, m_s);
  const p = world.body("palm").at;
  palmTo([p[0], p[1], z + off], { m_s: 0.01 });
  run(0.3);
}
