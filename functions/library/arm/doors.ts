// Doors and drawers: held by the handle, opened and shut along their own way.
import { length, minus, plus, radians, rotated, times, turned, degrees } from "../sums/geometry.ts";
import { first_that_goes, from_here_or_middle, go_through, line, POINTS, seen_by_hand } from "./going.ts";
import { leave_it, hold_on, let_loose, pointing } from "./holding.ts";

const HAND = 0.04, GAP = 0.002, OFF = 0.09;

/** The handle's bar: its middle, which way it runs, how thick, and which way is out from the door. */
export function handle_of(door: string) {
  const bar = world.body(`${door}/handle`), corners = bar.corners ?? [];
  const sides = [1, 2, 4].map((k) => minus(corners[k], corners[0])).toSorted((a, b) => length(b) - length(a));
  const along = times(sides[0], 1 / length(sides[0])), stand = world.body(`${door}/stand_1`);
  // From where it is fastened, square to the bar.
  const from = minus(bar.at, stand.at), off = minus(from, times(along, from[0] * along[0] + from[1] * along[1] + from[2] * along[2]));
  return { at: bar.at, along, thick: length(sides[2]) / 2, out: times(off, 1 / length(off)) };
}

/** What the hand may touch of a door. Not the door itself: it would shut on the wrist. */
const handle_and_stands = (door: string) => ["handle", "stand_1", "stand_2"].map((part) => `${door}/${part}`);

/** Takes hold of a door's or a drawer's handle, from the first side from which `then` can be done too. */
export function take_handle({ door }: { door: string }, then: () => void = () => {}): void {
  const { at, along, thick, out } = handle_of(door), there = plus(at, times(out, HAND + GAP + thick));
  // Straight at it, or a little from one of its sides.
  const ways = [0, 25, -25, 50, -50, 75, -75].flatMap((round) => [0, 30, -30].map((lean) => {
    const across: Vector = [out[1] * along[2] - out[2] * along[1], out[2] * along[0] - out[0] * along[2], out[0] * along[1] - out[1] * along[0]];
    return rotated(turned(lean, across), rotated(turned(round, along), times(out, -1)));
  }));
  from_here_or_middle(() => first_that_goes(ways, (points) => {
    const keep: Pointing[] = [[POINTS, points]];
    go_through(line(plus(there, times(points, -OFF)), there).map((at) => ({ at, keep })), { touch: handle_and_stands(door), speed: 0.6 });
    hold_on(`${door}/handle`);
    try {
      then();
    } catch (e) {
      if (world.holds()) let_loose();
      throw e;
    }
  }));
}

/** Moves a door that is held to an angle (degrees), or a drawer so far out (cm). */
export function swing({ door, to, speed = 0.3 }: { door: string; to: number; speed?: number }): void {
  robot.follow(way_of({ door, to, speed }));
  robot.arrive();
  if (!world.holds()) throw new Error(`the hand lost the door: ${world.lost()}`);
}

/** The way of the hand that moves a door it holds. Wrong if there is none from how it holds it. */
function way_of({ door, to, speed }: { door: string; to: number; speed: number }): Way {
  const { at: now, slides, through, axis } = world.joint(door), { at, along } = handle_of(door), hand = world.body("hand");
  const end = slides ? to / 100 : radians(to), count = Math.max(2, Math.ceil(Math.abs(end - now) / (slides ? 0.03 : radians(4))));
  const of = seen_by_hand(minus(at, hand.at)), bar = seen_by_hand(along);
  const points = pointing(), hand_points = seen_by_hand(points);
  // `share`: how much the hand turns round with the door. If it is not said, it is left to the arm.
  const aims = (share?: number) => Array.from({ length: count + 1 }, (_, k): Aim => {
    const open = now + (end - now) * k / count;
    const turn = turned(slides ? 0 : degrees(open - now), axis);
    const place = slides ? plus(at, times(axis, open - now)) : plus(through, rotated(turn, minus(at, through)));
    const keep: Pointing[] = [[bar, rotated(turn, along)]];
    if (share !== undefined) keep.push([hand_points, rotated(turned(degrees(open - now) * share, axis), points)]);
    return { at: place, of, keep, open: { [door]: open } };
  });
  // With room between the wrist and the door, if there is a way with it.
  let way: Way | undefined;
  const shares = slides ? [undefined] : [0.7, 1, 0.4, undefined];
  first_that_goes([0.015, 0.003].flatMap((room) => shares.map((share) => ({ room, share }))), ({ room, share }) => {
    way = robot.way({ aims: aims(share), touch: handle_and_stands(door), speed, near: [room, 0] });
  });
  return way!;
}

/** Opens a door or a drawer; `share` of all the way. */
export function open({ door, share = 0.95 }: { door: string; share?: number }): void {
  doing("Open");
  const { stops, slides } = world.joint(door), most = (stops?.[1] ?? 0) * share;
  move_door(door, slides ? most * 100 : degrees(most));
}

/** Shuts it again. */
export function shut({ door }: { door: string }): void {
  doing("Shut");
  move_door(door, 0);
}

/** By the handle, to there, and lets go. If the door slips out of the hand before it is there it is taken again, and moved slower. */
function move_door(door: string, to: number): void {
  for (const speed of [0.3, 0.2, 0.1]) {
    let way: Way | undefined;
    take_handle({ door }, () => { way = way_of({ door, to, speed }); });
    try {
      robot.follow(way!);
      robot.arrive();
      if (!world.holds()) throw new Error(`the hand lost the door: ${world.lost()}`);
    } catch (e) {
      if (world.holds()) throw e;
      leave_it(`${door}/handle`);
      const { at, slides } = world.joint(door), off = Math.abs(slides ? at * 100 - to : degrees(at) - to);
      if (off < 1) return;
      if (speed === 0.1) throw e;
      continue;
    }
    return let_loose();
  }
}
