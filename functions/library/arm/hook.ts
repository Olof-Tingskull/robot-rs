// Doors opened without holding on: the fingers behind the handle as a hook, and a pull the way the door goes round.
import { degrees, length, minus, plus, rotated, times, turned } from "../sums/geometry.ts";
import { handle_of } from "./doors.ts";

const KNUCKLES = 0.0685;     // DRAWN: from where the arm holds the hand to the fingers' first joints
const IN = 0.05;             // GUESS: so far out on the fingers the handle lies
const OFF = 0.1;             // GUESS: from so far beside the handle the fingers come in

const dot = (a: Vector, b: Vector) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const everything = () => world.names().flatMap((part) => part.bodies);

/**
 * Opens a door to an angle (degrees). The straight fingers go in behind the handle from the door's free side, the pads towards the room:
 * bent backwards no further than their stops, they pull as hard as the arm does. `follows`: how much the hand turns round with the door.
 */
export function hook_open({ door, to = 90, follows = 0.95, speed = 0.4 }: { door: string; to?: number; follows?: number; speed?: number }): void {
  doing("Open");
  const { at, along, out } = handle_of(door), { through, axis } = world.joint(door), stand = world.body(`${door}/stand_1`);
  const from_hinge = minus(at, through), across = minus(minus(from_hinge, times(out, dot(from_hinge, out))), times(along, dot(from_hinge, along)));
  const free = times(across, 1 / length(across));
  robot.wind("fingers_base", 0);
  robot.wind("fingers_tips", 0);
  robot.turn("thumb_lift", 0);
  // The middle of the room between the handle and the door.
  const behind = plus(at, times(out, dot(minus(stand.at, at), out)));
  const hand = plus(behind, times(free, KNUCKLES + IN)), keep: Pointing[] = [[[1, 0, 0], out], [[0, 0, -1], times(free, -1)]];
  robot.follow(robot.way({ aims: [plus(hand, times(free, OFF)), hand].map((at) => ({ at, keep })), touch: [door, `${door}/handle`, `${door}/stand_1`, `${door}/stand_2`], near: [0.001, 0], speed }));
  robot.arrive();
  const now = degrees(world.joint(door).at), count = Math.ceil(Math.abs(to - now) / 5), sign = Math.sign(world.joint(door).stops?.[1] ?? 1);
  const aims = Array.from({ length: count + 1 }, (_, k): Aim => {
    const open = (to - now) * k / count, round = turned(sign * open, axis), hands = turned(sign * open * follows, axis);
    const bar = plus(through, rotated(round, minus(behind, through)));
    return { at: plus(bar, rotated(hands, minus(hand, behind))), keep: keep.map(([own, way]): Pointing => [own, rotated(hands, way)]) };
  });
  robot.follow(robot.way({ aims, touch: everything(), near: [0, -1], free: [0, -1], speed }));
  robot.arrive();
  // Out from behind it, the way it came in.
  const { at: is, turn } = world.body("hand"), back = plus(is, times(rotated(turn, [0, 0, 1]), OFF));
  robot.follow(robot.way({ aims: [is, back].map((at) => ({ at, keep: keep.map(([own]): Pointing => [own, rotated(turn, own)]) })), touch: everything(), near: [0, -1], free: [0, -1], speed }));
  robot.arrive();
}
