// Moving the arm's hand: one way after another, with nothing in the way.
import { back, length, minus, plus, radians, rotated, times } from "../sums/geometry.ts";

/** Which way the hand points when it hangs straight down. All that is said of the hand's own ways is seen from there. */
export const POINTS: Vector = [0, 0, -1];

const MIDDLE: Vector = [2.4, 1.9, 1.1];

export interface Going { touch?: string[]; level?: Pointing[]; near?: [number, number]; speed?: number }

/** Finds a way through these places, goes it, and waits until the hand is still. Wrong if there is none. */
export function go_through(aims: Aim[], how: Going = {}): void {
  robot.follow(robot.way({ aims, ...how }));
  robot.arrive();
}

/** The first of several ways to do something that can be done. */
export function first_that_goes<T>(ways: T[], go: (way: T) => void): T {
  let wrong: unknown = new Error("there is no way to try");
  for (const way of ways) {
    try {
      go(way);
      return way;
    } catch (e) {
      if (`${e}`.includes("stopped")) throw e;
      wrong = e;
    }
  }
  throw wrong;
}

/** Does something that begins where the hand is, and if it cannot be done from there, once more from the middle of the room. */
export function from_here_or_middle(go: () => void): void {
  try {
    go();
  } catch (e) {
    if (`${e}`.includes("stopped")) throw e;
    try {
      go_through([{ at: MIDDLE, keep: [[POINTS, [0, 0, -1]]] }], { level: held_level() });
    } catch {
      throw e;
    }
    go();
  }
}

/** The hand goes to a place, pointing some way if it is said. */
export function go_to({ at, points, speed = 0.8 }: { at: Vector; points?: Vector; speed?: number }): void {
  doing("Go");
  go_through([{ at, keep: points ? [[POINTS, points]] : [] }], { speed, level: held_level() });
}

/** Out of the way, in the middle of the room. */
export function rest({ at = MIDDLE }: { at?: Vector } = {}): void {
  doing("Rest");
  go_through([{ at, keep: [[POINTS, [0, 0, -1]]] }], { level: held_level() });
}

/** Places from one to another, at most so far apart: the hand then goes straight. */
export function line(from: Vector, to: Vector, step = 0.03): Vector[] {
  const way = minus(to, from), count = Math.max(1, Math.ceil(length(way) / step));
  return Array.from({ length: count + 1 }, (_, k) => plus(from, times(way, k / count)));
}

/** Something in the room as the hand sees it: a way, or a place seen from its middle. */
export const seen_by_hand = (way: Vector): Vector => rotated(back(world.body("hand").turn), way);

/** What must not be tipped, if something loose is held: its upright way stays upright. */
export function held_level(): Pointing[] {
  const name = world.holds();
  return name && !world.body(name).part_of ? [[seen_by_hand([0, 0, 1]), [0, 0, 1]]] : [];
}

/** A way along the floor, so many degrees round from x, and so many down. */
export const heading = (round: number, down: number): Vector => {
  const [a, b] = [radians(round), radians(down)];
  return [Math.cos(a) * Math.cos(b), Math.sin(a) * Math.cos(b), -Math.sin(b)];
};

/** Holds still where it is for a while. */
export function wait({ seconds }: { seconds: number }): void {
  run(seconds);
}
