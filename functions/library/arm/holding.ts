// Taking a loose thing with the arm's hand, and putting it somewhere. The hand sticks to what it touches.
import { length, minus, plus, times, up } from "../sums/geometry.ts";
import { first_that_goes, from_here_or_middle, go_through, heading, held_level, line, POINTS, seen_by_hand } from "./going.ts";

const HAND = 0.04;     // the hand's radius
const GAP = 0.002;     // it stops this far from what it is to hold
const FEELS = 0.03;    // so far on it feels for something that was not where it was
const SETS = 0.001;    // what is put down is set so far into what it is to stand on: it stands before it is let go, and does not fall
const SHORT = 3;       // a way back takes no longer (s)
const OFF = 0.09;      // and comes straight in from so far off

/** How big a thing is as it stands: half its width both ways, its bottom and its top, and how it is turned round (degrees). */
export function size_of(name: string) {
  const { at, corners, shape } = world.body(name);
  if (!corners) throw new Error(`'${name}' has no size`);
  const most = (k: number) => Math.max(...corners.map((c) => c[k])), least = (k: number) => Math.min(...corners.map((c) => c[k]));
  const side = minus(corners[1], corners[0]), stands = Math.abs(side[2]) < 0.01, is_round = shape.startsWith("Cylinder") && stands;
  // What is round is as wide all ways, however it is turned.
  const half = is_round ? [length(side) / 2, length(side) / 2] as const : [(most(0) - least(0)) / 2, (most(1) - least(1)) / 2] as const;
  // Its own two sides, if it stands on its bottom.
  const own = stands ? [length(side) / 2, length(minus(corners[2], corners[0])) / 2] as const : half;
  return { at, half, bottom: least(2), top: most(2), is_round, own, turned: stands ? Math.atan2(side[1], side[0]) * 180 / Math.PI : 0 };
}

/** Where the hand holds a thing from one side (or from above), and which way it points there. */
function grasps(name: string, from: "side" | "above", down: number[]) {
  const { at, half, own, turned, bottom, top, is_round } = size_of(name);
  const reach = HAND + GAP;
  if (from === "above") {
    const ways = [heading(0, 90), ...[70, 50, 35].flatMap((down) => [0, 45, 90, 135, 180, 225, 270, 315].map((round) => heading(round, down)))];
    return ways.map((points) => ({ at: [at[0], at[1], top + reach] as Vector, points }));
  }
  // Not lower than there is room for the hand. A low thing is held by its upper edge.
  const high = Math.max((top + bottom) / 2, bottom + HAND + 0.012), over = Math.max(0, high - top);
  const out = Math.sqrt(Math.max(0, reach * reach - over * over));
  const sides = is_round ? 12 : 4;
  const all = Array.from({ length: sides }, (_, k) => (360 / sides) * k + (is_round ? 0 : turned));
  // From where the hand is now first.
  const hand = world.body("hand").at, towards = Math.atan2(at[1] - hand[1], at[0] - hand[0]) * 180 / Math.PI;
  const off = (a: number) => Math.abs((a - towards + 540) % 360 - 180);
  return down.flatMap((down) => all.toSorted((a, b) => off(a) - off(b)).map((round_) => {
    const [cx, cy] = heading(round_, 0), [a, b] = heading(round_ - turned, 0), wide = is_round ? half[0] : Math.abs(a) * own[0] + Math.abs(b) * own[1];
    return { at: [at[0] - cx * (wide + out), at[1] - cy * (wide + out), high] as Vector, points: heading(round_, down) };
  }));
}

/**
 * Takes a loose thing and lifts it a little. `from`: "side" to put it on a shelf later, "above" to put it down among other things.
 * `lift`: how far (m); by itself out of the sink or the drawer it is in. `down`: how steeply the hand may point when it comes from the side (degrees), the best first.
 */
export function take({ thing, from = "side", down = [20, 35, 50, 5], lift }: { thing: string; from?: "side" | "above"; down?: number[]; lift?: number }): void {
  doing("Take");
  const over = over_edge(thing), lifts = lift ? [lift] : over ? [over] : [0.05, 0.03, 0.015];
  from_here_or_middle(() => first_that_goes(grasps(thing, from, down), ({ at, points }) => {
    const keep: Pointing[] = [[POINTS, points]];
    go_through(line(plus(at, times(points, -OFF)), at).map((at) => ({ at, keep })), { touch: [thing], speed: 0.6 });
    hold_on(thing);
    const was = world.body(thing).at, of = seen_by_hand(minus(was, world.body("hand").at)), level = held_level();
    try {
      first_that_goes(lifts, (lift) => go_through(line(was, plus(was, up(lift))).map((at) => ({ at, of, keep: level })), { speed: 0.4 }));
    } catch (e) {
      if (world.holds()) let_loose();       // held so it cannot be lifted: from another side then
      throw e;
    }
  }));
}

/** How far something has to be lifted out of a sink or a drawer; nothing if it does not stand in one. */
function over_edge(thing: string): number {
  const place = place_of(thing);
  return place?.endsWith("/inside") ? size_of(place).top - size_of(thing).bottom + 0.03 : 0;
}

/** The shelf, the drawer or the sink a thing is in now, if it is in one. */
export function place_of(thing: string): string | undefined {
  const { at, bottom } = size_of(thing), within = /\/(inside|\d+)$/;
  return world.names().flatMap((part) => part.bodies).filter((name) => within.test(name)).find((name) => {
    const is = size_of(name);
    return Math.abs(at[0] - is.at[0]) < is.half[0] && Math.abs(at[1] - is.at[1]) < is.half[1] && bottom > is.bottom - 0.02 && bottom < is.top;
  });
}

/** The hand takes hold of what it is by. */
export function hold_on(thing: string): void {
  const holds = () => world.holds() === thing;
  robot.grab(thing);
  if (until(holds, 0.1)) return;
  // A hand that sways has nudged it away: it feels its way on, along what the thing stands on if it came from the side.
  const { at } = world.body("hand"), points = pointing(), keep: Pointing[] = [[POINTS, points]];
  const [x, y] = points, flat = Math.hypot(x, y), on: Vector = flat > 0.5 ? [x / flat, y / flat, 0] : points;
  try {
    robot.follow(robot.way({ aims: line(at, plus(at, times(on, FEELS))).map((at) => ({ at, keep })), touch: [thing], speed: 0.2 }));
    if (until(holds, 6)) return;
  } catch { /* there is no way on */ }
  robot.drop();
  throw new Error(`the hand does not reach '${thing}'`);
}

/** Lets go, and draws the hand back the way it points, or if that is shut straight away from the thing. */
export function let_loose(): void {
  const name = world.holds();
  if (!name) throw new Error("the hand holds nothing");
  robot.drop();
  run(0.2);
  // A door may swing on a little: the way back is found when it stands.
  for (let n = 0, was = world.body(name).at; n < 20; n++) {
    run(0.1);
    const is = world.body(name).at;
    if (length(minus(is, was)) < 0.0005) break;
    was = is;
  }
  leave_it(name);
}

/** Draws the hand back from what it held. */
export function leave_it(name: string): void {
  const { at } = world.body("hand"), points = pointing(), keep: Pointing[] = [[POINTS, points]];
  const from = minus(at, world.body(name).at), away = times(from, 1 / length(from));
  // The arm may stand against something already: then that is no reason not to go.
  const ways = [0.008, 0.002, -0.006].flatMap((room) => [OFF, 0.06, 0.03].flatMap((off) => [times(points, -off), times(away, off)].map((way) => ({ way, room }))));
  const touch = [name, world.body(name).part_of ?? name];
  // It is a few centimetres: a long way round would only meet what it left on its way. Rather the hand turns a little.
  const tries = [[SHORT, true], [SHORT, false], [Infinity, true]] as const;
  first_that_goes(tries.flatMap(([most, as_it_is]) => ways.map((way) => ({ ...way, most, as_it_is }))), ({ way, room, most, as_it_is }) => {
    const found = robot.way({ aims: line(at, plus(at, way)).map((at) => ({ at, keep: as_it_is ? keep : [] })), touch, speed: 0.5, near: [room, 0] });
    if (found.every_s * found.postures.length > most) throw new Error("only a long way round leads away from it");
    robot.follow(found);
    robot.arrive();
  });
}

/** Which way the hand points now. */
export function pointing(): Vector {
  const [w, x, y, z] = world.body("hand").turn;
  return [-2 * (x * z + w * y), -2 * (y * z - w * x), -(1 - 2 * (x * x + y * y))];
}

/** The way out of a cupboard from one of its shelves; nothing for a place that is open above. */
function way_out(place: string): Vector | null {
  const cupboard = place.split("/")[0], has = world.names().some((part) => part.bodies.includes(`${cupboard}/back`));
  if (!has || world.names().some((part) => part.joints.includes(cupboard))) return null;
  const way = minus(world.body(place).at, world.body(`${cupboard}/back`).at);
  return Math.abs(way[0]) > Math.abs(way[1]) ? [Math.sign(way[0]), 0, 0] : [0, Math.sign(way[1]), 0];
}

/**
 * Puts what is held in a place ("over_sink/1", "sink/inside", "table/top"), or on another thing. `across`: from its left to its right,
 * `deep`: from its front to its back, seen from the room (0 to 1). For a place that is open above they go along x and y. If the arm
 * does not come there with it, it is put somewhere else in the same place: in a cupboard nearer the front first.
 */
export function put({ place, on, across = 0.5, deep = 0.5 }: { place?: string; on?: string; across?: number; deep?: number }): void {
  doing("Put");
  const thing = world.holds();
  if (!thing) throw new Error("the hand holds nothing");
  const { at, half, bottom } = size_of(thing), of = seen_by_hand(minus(at, world.body("hand").at)), keep = held_level();
  const under = size_of(on ?? place ?? ""), shelf = on ? place_of(on) : place, out = shelf ? way_out(shelf) : null, wide = Math.max(...half);
  const share = (k: 0 | 1, share: number) => under.at[k] + (2 * share - 1) * Math.max(0, under.half[k] - half[k] - 0.01);
  const high = (on ? under.top : under.bottom) + at[2] - bottom;

  const spot = (across: number, deep: number): Vector => {
    if (on) return [under.at[0], under.at[1], high];
    if (!out) return [share(0, across), share(1, deep), high];
    // From the left as whoever stands before it sees it.
    const k = out[0] ? 0 : 1, along = k ? 0 : 1, right = k ? -out[1] : out[0], is: Vector = [0, 0, high];
    is[k] = share(k, 0.5 + (0.5 - deep) * out[k]);
    is[along] = share(along, 0.5 + (across - 0.5) * right);
    return is;
  };
  const before_open = on ? 0.08 : Math.min(0.25, 2 * (under.at[2] - under.bottom) + 0.04);
  const others = on ? [] : out ? [[across, deep * 0.6], [across, deep * 0.3], [across, 0], [1, 0.3], [0, 0.3]] : [[across, 0.1], [across, 0.9], [0.9, 0.1], [0.9, 0.9], [0.1, 0.1], [0.1, 0.9]];
  const ways = [[across, deep], ...others].flatMap(([across, deep]) => (out ? [0.06, 0.14] : [before_open, 0.1]).map((before) => ({ across, deep, before })));
  from_here_or_middle(() => first_that_goes(ways, ({ across, deep, before }) => {
    const there = spot(across, deep), over = plus(there, up(0.025));
    const is = size_of(shelf ?? on ?? "");
    const front = out ? Math.abs((is.at[0] - there[0]) * out[0] + (is.at[1] - there[1]) * out[1] + is.half[out[0] ? 0 : 1]) + wide : 0;
    const from = out ? plus(over, times(out, front + before)) : plus(there, up(before));
    const down = line(over, plus(there, up(-SETS)), 0.008).slice(1);
    const aims = [...line(from, over).map((at) => ({ at, of, keep })), ...down.map((at) => ({ at, of, keep, speed: 0.08 }))];
    go_through(aims, { level: keep, speed: 0.6, touch: on ? [on] : [] });
  }));
  let_loose();
}
