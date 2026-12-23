// Just for fun: wrecking a kitchen with the whole robot. The fingers hold by friction and nothing else, as hard as their motors pull.
import { after, length, minus, plus, radians, rotated, times, turned, up } from "../sums/geometry.ts";
import { PALM, palmTo } from "../hand/grip.ts";

const THUMB = 0.017;          // MEASURED: from the palm's middle to the thumb's inside when its root is at its stop
const GAP = 0.006;            // GUESS: so far from the edge the palm stops
const CLEAR = 0.012;          // GUESS: so far off the board the thumb comes in
const LEAN = 0.004;           // GUESS: so far into the board the thumb is sent, so that it rests on it
const FINGERS = ["index", "middle", "ring", "little"];
const ANY: [number, number] = [0, -1];       // what the arm carries may hit anything

const dot = (a: Vector, b: Vector) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a: Vector, b: Vector): Vector => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const unit = (a: Vector) => times(a, 1 / length(a));
const flat = (a: Vector) => unit([a[0], a[1], 0]);
const everything = () => world.names().flatMap((part) => part.bodies);
const whole = (thing: string) => world.body(thing).part_of ?? thing;

/** The turn that brings x and z to these two ways. */
function facing(x: Vector, z: Vector): Turn {
  const first = turned(Math.acos(Math.max(-1, Math.min(1, x[0]))) * 180 / Math.PI, Math.abs(x[0]) > 0.999 ? [0, 0, 1] : unit(cross([1, 0, 0], x)));
  const is = rotated(first, [0, 0, 1]);
  return after(turned(Math.atan2(dot(cross(is, z), x), dot(is, z)) * 180 / Math.PI, x), first);
}

/** How hard the fingers and the thumb press on a thing (N). */
export const pressing = (thing: string) => FINGERS.concat("thumb").map((finger) => world.press(finger, whole(thing)));

/**
 * Takes a board by its edge, the fingers on one side and the thumb on the other: a chair's back from above, a table's top from beside
 * it. `over`: out through that edge. `thumb`: the side of the board where the thumb and the wrist are.
 */
export function seize({ thing, over = [0, 0, 1], thumb = [0, 0, 1], pull = 600, tips = 320 }: { thing: string; over?: Vector; thumb?: Vector; pull?: number; tips?: number }): void {
  doing("Approach");
  const { at, corners, shape } = world.body(thing), out = (way: Vector) => Math.max(...corners!.map((c) => dot(minus(c, at), way)));
  const reach = shape.startsWith("Cylinder") ? length(minus(corners![1], corners![0])) / 2 : out(over);       // a round top's edge
  const edge = plus(at, times(over, reach + PALM + GAP)), palm = plus(edge, times(thumb, out(thumb) - THUMB - LEAN));
  robot.wind("fingers_base", 0.95);
  robot.wind("fingers_tips", 0);
  robot.turn("thumb_lift", radians(90));
  robot.turn("thumb_swing", 0);
  palmTo(plus(plus(palm, times(over, 0.12)), times(thumb, CLEAR + LEAN)), { turn: facing(times(over, -1), thumb) });
  run(1);                               // the box swings a little after a long way
  palmTo(plus(palm, times(thumb, CLEAR + LEAN)), { m_s: 0.1 });
  palmTo(palm, { m_s: 0.1 });
  doing("Close");
  robot.pull("fingers_base", pull);
  robot.pull("fingers_tips", tips);
  run(2.5);                             // so long the motors wind before they pull their hardest
  if (Math.min(...pressing(thing)) < 1) throw new Error(`the fingers have no grip of ${thing}`);
}

const AXES: Vector[] = [[1, 0, 0], [0, 0, -1]];

/** Brings the hand along these places in one go, whatever is in the way. */
function sweep(places: { at: Vector; turn: Turn }[], speed: number): void {
  const aims = places.map(({ at, turn }) => ({ at, keep: AXES.map((axis): Pointing => [axis, rotated(turn, axis)]) }));
  robot.follow(robot.way({ aims, touch: everything(), near: ANY, free: ANY, speed }));
}

/** Tips what is held over its far feet, the hand going round with it, and then lifts it `rise`. */
export function tip({ thing, deg = 30, rise = 0, speed = 0.3 }: { thing: string; deg?: number; rise?: number; speed?: number }): void {
  doing("Lift");
  const hand = world.body("hand"), name = whole(thing), away = flat(minus(world.body(name).at, hand.at));
  const legs = world.names().flatMap((part) => part.bodies).filter((body) => body.startsWith(`${name}/leg_`));
  const far = Math.max(...legs.flatMap((leg) => world.body(leg).corners!).map((c) => dot(c, away)));
  const foot = plus(hand.at, times(away, far - dot(hand.at, away))), pivot: Vector = [foot[0], foot[1], 0], about = cross([0, 0, 1], away);
  const round = (share: number) => {
    const turn = turned(deg * share, about);
    return { at: plus(pivot, rotated(turn, minus(hand.at, pivot))), turn: after(turn, hand.turn) };
  };
  sweep(Array.from({ length: 13 }, (_, k) => round(k / 12)), speed);
  try { robot.arrive(); } catch { rise = 0; }          // what is tipped far enough goes over by itself, and takes the hand with it
  if (rise > 0) {
    const { at, turn } = round(1);
    sweep([0, 0.5, 1].map((share) => ({ at: plus(at, up(rise * share)), turn })), speed);
    robot.arrive();
  }
}

/** Swings what is held back and then forwards as fast as the arm goes, and opens the hand on the way. */
export function hurl({ way, swing = 0.9, share = 0.6, backwards = 0.25, rise = 0.1 }: { way: Vector; swing?: number; share?: number; backwards?: number; rise?: number }): void {
  doing("Carry");
  const towards = flat(way), hand = world.body("hand"), start = hand.at;
  const go = (from: Vector, to: Vector, speed: number) =>
    sweep(Array.from({ length: 13 }, (_, k) => ({ at: plus(from, times(minus(to, from), k / 12)), turn: hand.turn })), speed);
  const behind = plus(start, times(towards, -backwards));
  if (backwards > 0) { go(start, behind, 0.4); run(0.9); }
  go(behind, plus(plus(behind, times(towards, swing)), up(rise)), 1);
  until(() => dot(minus(world.body("hand").at, behind), towards) > share * swing, 4, 0.01);
  open_hand();
  run(1.5);
}

/** A fist through everything that stands between two places. */
export function wipe({ from, to, high = 0.25, speed = 0.8 }: { from: Vector; to: Vector; high?: number; speed?: number }): void {
  doing("Go");
  robot.turn("thumb_lift", 0);
  robot.pull("fingers_base", 300);
  robot.pull("fingers_tips", 160);
  const down = [1, 0.5, 0].map((share) => plus(from, up(high * share)));
  const along = Array.from({ length: 16 }, (_, k) => plus(from, times(minus(to, from), (k + 1) / 16)));
  robot.follow(robot.way({ aims: down.concat(along).map((at) => ({ at })), touch: everything(), near: ANY, speed }));
  try { robot.arrive(); } catch { /* something stood in the way */ }
}

/** Draws the open hand off what it held, and hangs free in the middle of the room again. */
export function step_back({ to = [2.4, 2.1, 1.1] }: { to?: Vector } = {}): void {
  doing("Go");
  open_hand();
  run(0.5);
  const { at, turn } = world.body("hand"), out = rotated(world.body("palm").turn, [-0.15, 0, 0]);
  sweep([0, 0.5, 1].map((share) => ({ at: plus(at, times(out, share)), turn })), 0.4);
  try { robot.arrive(); } catch { /* something lies in the way */ }
  robot.follow(robot.way({ aims: [{ at: to }], touch: everything(), near: ANY, free: ANY, speed: 0.8 }));
  try { robot.arrive(); } catch { /* it swings on */ }
}

/** Draws what is held along the floor. */
export function drag({ by }: { by: Vector }): void {
  doing("Carry");
  const { at, turn } = world.body("hand");
  sweep([0, 0.25, 0.5, 0.75, 1].map((share) => ({ at: plus(at, times(by, share)), turn })), 0.3);
  robot.arrive();
}

/** Lets go of everything at once. */
export function open_hand(): void {
  doing("Release");
  robot.pull("fingers_base", 0);
  robot.pull("fingers_tips", 0);
  robot.turn("thumb_lift", 0);
}
