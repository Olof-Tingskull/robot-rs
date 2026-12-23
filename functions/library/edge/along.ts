// Drawing a thin thing straight out to the table's edge along its length, the fingers pressing on it, and swinging it round there.

import { after, plus, minus, rotated, turned } from "../sums/geometry.ts";
import { type Grip, PALM, palmTo } from "../hand/grip.ts";
import { stands_on } from "../look/touches.ts";

const FREE = 0.004;           // how far over the thing the palm stays while the fingers press it along (as in edge.ts)
const BACK = 0.017;           // the palm's middle this far inside the thing's near edge (as in edge.ts)
const FLAT = turned(90, [0, 1, 0]);   // the palm flat, its inside down, the fingers towards -x
const NEAR = 0.0015;

const span = (cs: Vector[], i: number) => [Math.min(...cs.map(c => c[i])), Math.max(...cs.map(c => c[i]))];

/** Across (y) from the palm's middle to the middle of the finger nearest it on the -y side, measured now. */
function fingerAside(): number {
  const palm = world.body("palm").at;
  const ys = ["index", "middle", "ring", "little"].map(f => world.body(f + "_3").at[1] - palm[1]);
  const neg = ys.filter(y => y < 0).sort((a, b) => b - a);
  return neg.length ? -neg[0] : 0.011;
}

/**
 * The flat hand comes down onto the thing's near end, the palm `aside` to +y of it (if not told: so that the middle of one finger
 * lies on it; 0.02 puts a thin thing in the gap between the first two fingers, where it is held fast), the fingers press it down
 * (`pull`), and it is drawn straight out (+x only, along the table) until its near end is `out` past the near edge (negative:
 * short of it). Unless `keep`, the fingers then lift off and the hand goes up `rise`; with `keep` they go on pressing.
 */
export function draw_along(grip: Grip, { aside = NaN, out = 0.05, pull = 150, m_s = 0.03, rise = 0.06, high = 0.2, keep = 0 } = {}) {
  doing("Approach");
  const me = world.body(grip.thing), near = span(me.corners!, 0)[1];
  const x = near - BACK, z = grip.high + PALM + FREE;
  const palm = world.body("palm").at;
  palmTo([palm[0], palm[1], Math.max(palm[2], high)], { m_s: 0.15 });
  palmTo([x, me.at[1], high], { turn: FLAT, m_s: 0.15, rad_s: 2 });
  const y = me.at[1] + (Number.isNaN(aside) ? fingerAside() : aside);
  palmTo([x, y, high], { m_s: 0.1 });
  palmTo([x, y, z + 0.03], { m_s: 0.1 });
  palmTo([x, y, z], { m_s: 0.04 });
  robot.wind("fingers_base", 1, pull);
  run(0.6);
  const edge = span(world.body(stands_on(grip.thing)).corners!, 0)[1];
  for (let i = 0; i < 8; i++) {
    const dx = edge + out - span(world.body(grip.thing).corners!, 0)[1];
    if (Math.abs(dx) < NEAR) break;
    const p = world.body("palm").at;
    palmTo([p[0] + (i === 0 ? dx : 0.8 * dx), p[1], p[2]], { m_s: i === 0 ? m_s : 0.01 });
    run(0.2);
  }
  if (keep) return;
  robot.wind("fingers_base", 0, 100);
  run(0.5);
  palmTo(plus(world.body("palm").at, [0, 0, rise]), { m_s: 0.1 });
}

/**
 * With the thing held fast among the fingers (after draw_along with `keep`), the hand turns `deg` about the upright through a
 * point on the thing's axis `inside` its near end, so that the thing swings round and lies across, its axis where that point was.
 */
export function swing_round(grip: Grip, { deg = 90, inside = 0.0015, steps = 18, m_s = 0.03 } = {}) {
  doing("Approach");
  const me = world.body(grip.thing), near = span(me.corners!, 0)[1];
  const q: Vector = [near - inside, me.at[1], 0];
  const p0 = world.body("palm").at, t0 = world.body("palm").turn;
  for (let k = 1; k <= steps; k++) {
    const r = turned(deg * k / steps, [0, 0, 1]);
    palmTo(plus(q, rotated(r, minus(p0, q))), { turn: after(r, t0), m_s, rad_s: 1 });
  }
  run(0.3);
}
