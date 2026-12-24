// Just for fun: wrecking a kitchen with the whole robot. The arm is flung through postures and does not stop between them. Only what is
// thrown is gripped: a table is heaved over by the hand as a hook, and what stands on a top is swept off with the forearm.
import { after, degrees, length, minus, plus, radians, rotated, times, turned, up } from "../sums/geometry.ts";
import { form, measure, PALM } from "../hand/grip.ts";
import { wrap } from "./side.ts";

const THUMB = 0.017;          // MEASURED: from the palm's middle to the thumb's inside when its root is at its stop
const GAP = 0.006;            // GUESS: so far from the edge the palm stops
const CLEAR = 0.012;          // GUESS: so far off the board the thumb comes in
const HAND = 0.026;           // MEASURED: from the palm's middle back to where the arm holds the hand
const CLEAR_OF: Vector = [2.5, 2.1, 0];             // GUESS: the middle of the floor, where nothing stands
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
 * Brings the hand to these places in one swing that slows down at the first: from whatever it was last among up and clear, over the
 * middle of the floor. `keep`: how the hand points there. `apart`: how long from each place to the next (s).
 */
function come(places: Vector[], keep: Pointing[], apart: number[]): void {
  // Turned as the hand is to point there: then neither the wrist nor the forearm has to twist far.
  const [, [, points]] = keep, turn = degrees(Math.atan2(points[1], points[0])), [x, y] = world.body("body").at;
  const clear = 0.8 + Math.max(1.2, length(minus(CLEAR_OF, [x, y, 0])) / 0.9, Math.abs(turn - degrees(world.joint("turn").at)) / 110);
  fling([{ box: [x, y, 2.15], joints: [degrees(world.joint("turn").at), 0, 0, 40, 0, 30, 0], at: 0.8 }, { box: [CLEAR_OF[0], CLEAR_OF[1], 2.1], joints: [turn, 0, 0, 40, 0, 30, 0], at: clear }]);
  run(clear - 0.6);
  const find = () => places.map((_, n) => robot.way({ aims: places.slice(0, n + 1).map((at) => ({ at, keep })), touch: everything(), near: ANY, free: ANY }));
  // Too near something as it swings by: a little further on it goes.
  let ways: Way[] | undefined;
  for (let tries = 1; !ways; tries++) {
    try { ways = find(); } catch (e) { if (tries > 4) throw e; run(0.3); }
  }
  const held = ways.map(({ postures }) => postures[postures.length - 1]).map(({ body, joints }) => ({ box: body, joints: joints.map(degrees) }));
  const there = Math.max(1.6, 1.2 * ways[0].every_s * ways[0].postures.length);
  const at = apart.reduce((all, long) => [...all, all[all.length - 1] + long], [there]);
  fling(held.map((is, n) => ({ ...is, at: at[n], slow: n === 0 })));
  run(at[at.length - 1] + 0.2);
}

/**
 * Takes a board by its edge, the fingers on one side and the thumb on the other: a chair's back from above, a table's top from beside
 * it. `over`: out through that edge. `thumb`: the side of the board where the thumb and the wrist are.
 */
export function seize({ thing, over = [0, 0, 1], thumb = [0, 0, 1], pull = 900, tips = 320 }: { thing: string; over?: Vector; thumb?: Vector; pull?: number; tips?: number }): void {
  doing("Approach");
  for (let tries = 1; ; tries++) {
    const { at, corners, shape } = world.body(thing), out = (way: Vector) => Math.max(...corners!.map((c) => dot(minus(c, at), way)));
    const reach = shape.startsWith("Cylinder") ? length(minus(corners![1], corners![0])) / 2 : out(over);       // a round top's edge
    const edge = plus(at, times(over, reach + PALM + GAP)), palm = plus(edge, times(thumb, out(thumb) - THUMB - LEAN));
    const hand = plus(palm, times(thumb, HAND));
    const beside = plus(hand, times(thumb, CLEAR + LEAN)), places = [plus(beside, times(over, 0.12)), beside, hand];
    robot.wind("fingers_base", 0.95);
    robot.wind("fingers_tips", 0);
    robot.turn("thumb_lift", radians(90));
    robot.turn("thumb_swing", 0);
    come(places, [[[1, 0, 0], times(over, -1)], [[0, 0, 1], thumb]], [1.4, 0.4]);
    doing("Close");
    robot.pull("fingers_base", pull);
    robot.pull("fingers_tips", tips);
    run(1.5);                           // so long the motors wind before they pull their hardest
    if (Math.min(...pressing(thing)) >= 1) return;
    if (tries === 3) throw new Error(`the fingers have no grip of ${thing}`);
    doing("Approach");                  // it feels that it has none, and takes it again where it stands now
    open_hand();
  }
}

/** The whole arm as it is held: where its box hangs, and its seven joints in degrees, from the shoulder outwards. */
interface Held { box: Vector; joints: number[]; at: number; slow?: boolean }
const JOINTS = ["turn", "shoulder", "upper_twist", "elbow", "fore_twist", "wrist_bend", "wrist_side"];

/**
 * Throws the arm through these postures in one go, never stopping on the way. `at`: when it is to be there (s). Looks at nothing:
 * what is in the way is run into. Does not wait for the arm to hang still afterwards.
 */
export function fling(postures: Held[]): void {
  // It begins in the speed it has: what it was doing goes over into this.
  const BEFORE = 0.05, t0 = world.time(), then = Math.max(0, t0 - BEFORE);
  const is = (t: number) => [...world.body("body", t).at, ...JOINTS.map((name) => world.joint(name, t).at)];
  const now = is(t0), was = is(then), moves = now.map((at, n) => t0 > then ? (at - was[n]) / (t0 - then) : 0);
  const all = [{ at: 0, is: now, slow: false }, ...postures.map(({ at, box, joints, slow }) => ({ at, slow, is: [...box, ...joints.map(radians)] }))], last = all.length - 1;
  // Through every posture at the speed between its neighbours; still at the end, and where it is to be slow.
  const speed = all.map(({ is, slow }, k) => k === 0 ? moves : is.map((_, n) => k === last || slow ? 0 : (all[k + 1].is[n] - all[k - 1].is[n]) / (all[k + 1].at - all[k - 1].at)));
  const every_s = 0.05, count = Math.ceil(all[last].at / every_s);
  const way = Array.from({ length: count + 1 }, (_, n) => {
    const t = Math.min(n * every_s, all[last].at), k = Math.max(1, all.findIndex(({ at }) => at >= t)), [a, b] = [all[k - 1], all[k]];
    const long = b.at - a.at, s = (t - a.at) / long;
    const is = a.is.map((from, n) => (2 * s ** 3 - 3 * s ** 2 + 1) * from + (s ** 3 - 2 * s ** 2 + s) * long * speed[k - 1][n]
      + (3 * s ** 2 - 2 * s ** 3) * b.is[n] + (s ** 3 - s ** 2) * long * speed[k][n]);
    return { body: is.slice(0, 3) as Vector, joints: is.slice(3) };
  });
  robot.follow({ every_s, postures: way });
}

const UPPER = 0.46, SHOULDER = 0.2415;                   // DRAWN: shoulder to elbow, and how far the shoulder is under the box's middle

/**
 * Lays the whole forearm across a table or a worktop and draws it along, with all that stands there. `from`, `to`: the elbow, over the
 * top. `points`: which way the forearm lies.
 */
export function sweep_off({ from, to, points, high = 0.09, elbow = 90, wrist = -10, seconds = 1.6 }: { from: Vector; to: Vector; points: Vector; high?: number; elbow?: number; wrist?: number; seconds?: number }): void {
  doing("Go");
  open_hand();
  const turn = degrees(Math.atan2(-points[1], -points[0]));
  const over = (at: Vector, more: number): Omit<Held, "at"> => ({ box: plus(at, up(UPPER + SHOULDER + high + more)), joints: [turn, 0, 0, elbow, 0, wrist, 0] });
  // Folded up first, so that nothing hangs down on the way there.
  const [x, y] = world.body("body").at, folded = over([x, y, from[2]], 0.38);
  const there = 1.2 + Math.max(1.8, length(minus([from[0], from[1], 0], [x, y, 0])) / 0.9);       // the box goes some 1 m/s
  fling([{ ...folded, at: 1.2 }, { ...over(from, 0.35), at: there, slow: true }, { ...over(from, 0), at: there + 0.8 }, { ...over(to, 0), at: there + 0.8 + seconds }, { ...over(to, 0.35), at: there + 1.8 + seconds }]);
  run(there + 1.5 + seconds);
}

const KNUCKLES = 0.533;                                  // DRAWN: elbow to the fingers' first joints, the hand straight

/** The arm's box where the knuckles are here, the hand leaning so far (degrees) out from what it hooks, `out`, and the upper arm so far back. */
function hanging(knuckles: Vector, out: Vector, lean: number, back: number): Omit<Held, "at"> {
  const ways = (deg: number) => plus(times(out, Math.sin(radians(deg))), up(-Math.cos(radians(deg))));
  const shoulder = minus(minus(knuckles, times(ways(lean), KNUCKLES)), times(ways(-back), UPPER));
  return { box: plus(shoulder, up(SHOULDER)), joints: [degrees(Math.atan2(-out[1], -out[0])), -back, 0, lean + back, 0, 0, 0] };
}

/**
 * Turns a table over without holding it: the hand hangs outside its edge as a hook, the fingers bent in under the top, and heaves.
 * `over`: out through that edge.
 */
export function heave({ thing, over, deg = 100, seconds = 2.2, pull = 900, into = 0.06, below = 0.06 }: { thing: string; over: Vector; deg?: number; seconds?: number; pull?: number; into?: number; below?: number }): void {
  doing("Approach");
  const { at, corners } = world.body(thing), out = flat(over), across = length(minus(corners![1], corners![0])) / 2;
  const under = Math.min(...corners!.map((c) => c[2]));
  const edge = plus([at[0], at[1], under - below], times(out, across + PALM - into));
  robot.pull("fingers_base", pull);
  robot.wind("fingers_tips", 0);
  robot.turn("thumb_lift", 0);
  const [x, y] = world.body("body").at, high = (place: Vector) => ({ ...hanging(place, out, 0, 0), box: [place[0], place[1], 2.17] as Vector });
  const outside = plus(edge, times(out, 0.11));
  fling([{ ...high([x, y, 0]), at: 1.5 }, { ...high(outside), at: 4 }, { ...hanging(outside, out, 0, 0), at: 5 }, { ...hanging(edge, out, 0, 0), at: 5.7 }, { ...hanging(edge, out, 0, 0), at: 6.3 }]);
  run(6.3);
  doing("Lift");
  // Round its far feet, slowly at first and then with all it has.
  const legs = world.names().flatMap((part) => part.bodies).filter((body) => body.startsWith(`${thing}/leg_`));
  const far = Math.min(...legs.flatMap((leg) => world.body(leg).corners!).map((c) => dot(minus(c, edge), out)));
  const pivot: Vector = [edge[0] + out[0] * far, edge[1] + out[1] * far, 0], about = cross(out, [0, 0, 1]);
  fling([0.1, 0.35, 0.65, 1].map((share) => {
    const lean = deg * share;
    return { ...hanging(plus(pivot, rotated(turned(lean, about), minus(edge, pivot))), out, lean, 1.3 * lean), at: seconds * Math.sqrt(share) };
  }));
  run(seconds);
}

/** Snatches a thing that stands on something: the palm against it from `ahead`, the fingers round it, and away with it out into the room, `out`. */
export function snatch({ thing, ahead, out, newtons = 8, pull = 700, tips = 120 }: { thing: string; ahead: Vector; out: Vector; newtons?: number; pull?: number; tips?: number }): void {
  doing("Approach");
  for (let tries = 1; ; tries++) {
    const grip = measure({ take: thing, from: "side", move: [0, 0, 0] }), side = cross([0, 0, 1], ahead);
    form({ base: 0, tips: 0, thumb: 90, swing: 5 });
    // The thumb just beside it, the palm close before it.
    const palm = plus(minus(grip.middle, times(ahead, grip.deep / 2 + PALM + 0.004)), times(side, grip.width / 2 - 0.007)), hand = plus(palm, times(side, HAND));
    const before = minus(hand, times(ahead, 0.08));
    come([plus(before, plus(times(side, 0.15), up(0.1))), before, hand], [[[1, 0, 0], ahead], [[0, 0, 1], side]], [0.9, 0.5]);
    wrap(grip, { newtons, settle: 0, at_most: 1.5 });
    robot.relax();                        // from here on as hard as said, whatever the thumb feels: it is to be swung
    robot.pull("fingers_base", pull);
    robot.pull("fingers_tips", tips);
    run(0.4);
    if (world.press("thumb", thing) > 1) break;
    if (tries === 3) throw new Error(`the hand has no grip of ${thing}`);
    open_hand();                        // it feels that it has none, and takes it again where it stands now
  }
  doing("Lift");
  const { at } = world.body("body"), joints = JOINTS.map((name) => degrees(world.joint(name).at));
  fling([{ box: plus(at, up(0.12)), joints, at: 0.5 }, { box: plus(plus(at, up(0.2)), times(flat(out), 0.5)), joints, at: 1.2 }]);
  run(1);
}

/**
 * Throws what the hand holds, `way`: the arm swings back, then the box, the shoulder and the elbow all go forward at once, and the hand
 * opens on the way. `from`: where the box hangs as it begins. `seconds`: the swing forward. `opens`: how much of it has gone by then.
 */
export function throw_far({ way, from, seconds = 1.7, opens = 0.6, up_deg = -15, swing = 0.5 }: { way: Vector; from: Vector; seconds?: number; opens?: number; up_deg?: number; swing?: number }): void {
  doing("Lift");
  // The short way round, as far as the arm can turn.
  const ahead = flat(way), near = degrees(world.joint("turn").at), to = degrees(Math.atan2(-ahead[1], -ahead[0]));
  const turn = Math.min(180, Math.max(-180, to + 360 * Math.round((near - to) / 360))), begins = 0.8 + Math.abs(turn - near) / 60;
  // What hangs from the hand hangs as it was taken until the swing forward, and not turned hard even then: the fingers hold it by its edge and lose it.
  const tilt = ["shoulder", "elbow", "wrist_bend"].reduce((sum, name) => sum + degrees(world.joint(name).at), 0);
  const at = (along: number, shoulder: number, elbow: number, flung: number, t: number): Held =>
    ({ box: plus(from, times(ahead, along)), joints: [turn, shoulder, 0, elbow, 0, Math.max(-60, Math.min(85, tilt + flung - shoulder - elbow)), 0], at: t });
  const back = begins + 1.6, there = back + seconds;
  fling([at(0, 0, 50, 0, begins), at(-0.3 * swing, -35 * swing, 50, 0, back), at(0.4, 60, 70, up_deg, there), at(0.5, 65, 75, up_deg, there + 0.6)]);
  run(back + seconds * opens);
  doing("Release");
  open_hand();
  run(seconds * (1 - opens) + 0.2);        // still on its way: the next piece takes over from there
}

/** Lets go of everything at once. */
export function open_hand(): void {
  doing("Release");
  robot.pull("fingers_base", 0);
  robot.pull("fingers_tips", 0);
  robot.turn("thumb_lift", 0);
}
