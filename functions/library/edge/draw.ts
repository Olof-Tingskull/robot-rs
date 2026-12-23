// Drawing a flat thing out over the table's edge along a way that goes round what else stands on the table.

import { plus, turned } from "../sums/geometry.ts";
import { type Grip, PALM, palmTo } from "../hand/grip.ts";
import { stands_on } from "../look/touches.ts";

const FREE = 0.004;           // how far over the thing the palm stays while the fingers press it along (as in edge.ts)
const BACK = 0.017;           // the palm's middle this far inside the thing's near edge (as in edge.ts)
const FLAT = turned(90, [0, 1, 0]);   // the palm flat, its inside down, the fingers towards -x
const MARGIN = 0.015;         // GUESS: how far the thing shall pass from anything else
const NEAR = 0.002;           // SIM: close enough to where the thing is to go

const span = (cs: Vector[], i: number) => [Math.min(...cs.map(c => c[i])), Math.max(...cs.map(c => c[i]))];

/**
 * Where across (y) the thing's middle may go to be drawn straight out to the near edge without touching anything else: the
 * goal's y if that is free, else the nearest free y. The hand's own bodies (those of a part with motors) do not count.
 */
export function free_way(grip: Grip, out: number): number {
  const table = world.body(stands_on(grip.thing)).corners!, edge = span(table, 0)[1];
  const me = world.body(grip.thing), [x0] = span(me.corners!, 0), [y0, y1] = span(me.corners!, 1), half = (y1 - y0) / 2;
  const others: number[][] = [];
  for (const part of world.names()) {
    if (part.motors.length > 0) continue;
    for (const name of part.bodies) {
      if (name === grip.thing) continue;
      const b = world.body(name);
      if (b.kg === null || !b.corners) continue;
      const [bx0, bx1] = span(b.corners, 0), [by0, by1] = span(b.corners, 1);
      if (span(b.corners, 2)[1] < span(me.corners!, 2)[0]) continue;     // it is lower down: a drawer
      if (bx1 < x0 - MARGIN || bx0 > edge + out + MARGIN) continue;
      others.push([by0 - MARGIN - half, by1 + MARGIN + half]);   // where the middle may not be
    }
  }
  const free = (y: number) => others.every(([a, b]) => y <= a || y >= b);
  if (free(grip.goal.at[1])) return grip.goal.at[1];
  const tries = [me.at[1], ...others.flat()].filter(free);
  return tries.sort((a, b) => Math.abs(a - me.at[1]) - Math.abs(b - me.at[1]))[0];
}

/** Moves the hand along the table until the thing's middle has come `by` (x and y), sending it on as long as it lags. */
function drag(grip: Grip, by: [number, number], m_s: number) {
  const start = world.body(grip.thing).at, goal = [start[0] + by[0], start[1] + by[1]];
  for (let i = 0; i < 6; i++) {
    const at = world.body(grip.thing).at, dx = goal[0] - at[0], dy = goal[1] - at[1];
    if (Math.hypot(dx, dy) < NEAR) break;
    const p = world.body("palm").at;
    palmTo([p[0] + dx, p[1] + dy, p[2]], { m_s });
    run(0.2);
  }
}

/**
 * The flat hand comes down from high above onto the thing's near end, the fingers press it down (`pull`), and it is drawn
 * first across to `y` (if not told: the goal's, or the nearest way free of other things), then out until it sticks out `out`
 * over the near edge. Then the fingers lift off and the hand goes up `rise`.
 */
export function draw_round(grip: Grip, { y = NaN, out = 0.05, pull = 150, m_s = 0.03, rise = 0.06, high = 0.2 } = {}) {
  doing("Approach");
  const to_y = Number.isNaN(y) ? free_way(grip, out) : y;
  const me = world.body(grip.thing), near = span(me.corners!, 0)[1];
  const x = near - BACK, z = grip.high + PALM + FREE;
  const edge = span(world.body(stands_on(grip.thing)).corners!, 0)[1];
  const palm = world.body("palm").at;
  palmTo([palm[0], palm[1], Math.max(palm[2], high)], { m_s: 0.15 });
  palmTo([x, me.at[1], high], { turn: FLAT, m_s: 0.15, rad_s: 2 });
  palmTo([x, me.at[1], z + 0.03], { m_s: 0.1 });
  palmTo([x, me.at[1], z], { m_s: 0.04 });
  robot.wind("fingers_base", 1, pull);
  run(0.6);
  drag(grip, [0, to_y - me.at[1]], m_s);
  const now = span(world.body(grip.thing).corners!, 0)[1];
  drag(grip, [edge + out - now, 0], m_s);
  robot.wind("fingers_base", 0, 100);
  run(0.5);
  palmTo(plus(world.body("palm").at, [0, 0, rise]), { m_s: 0.1 });
}
