// Understanding what happened, afterwards: how things moved, and the moments that mattered. Changes nothing.

import { after, back, degrees, length, minus, rotated } from "../sums/geometry.ts";

const TOUCHES_N = 0.05;     // GUESS: less than this is no touch
const LASTS_S = 0.05;       // GUESS: what is over sooner did not happen
const MOVES_M_S = 0.005;    // GUESS: slower than this stands still
const SLIDES_MM = 2, TILTS_DEG = 3;     // GUESS: told of each time it has slid or tilted so much more in the hand

/** Where a body is at a time, seen from another one. */
function seen(name: string, from: string, t: number) {
  const body = world.body(name, t);
  if (!from) return { at: body.at, turn: body.turn, body };
  const other = world.body(from, t), away = back(other.turn);
  return { at: rotated(away, minus(body.at, other.at)), turn: after(away, body.turn), body };
}

/** The robot's hand: the one with fingers, or the ball at the end of the arm. */
const hand_of = () => world.names().some(part => part.bodies.includes("palm")) ? "palm" : "hand";

const angle = (a: Turn, b: Turn) => 2 * degrees(Math.acos(Math.min(1, Math.abs(after(back(a), b)[0]))));

/**
 * How a body moves, a row for every moment: how far it has come since the first (`x`, `y`, `z`, mm), how far it has turned (`tilt`,
 * degrees), its speed (`mm_s`) and spin (`deg_s`), and how hard the thumb and the fingers press on it (N). For `table` and `chart`.
 * `against`: seen from another body: "palm" shows how it slides in the hand.
 */
export function track(name: string, { from = 0, to = 1e9, every = 0.05, against = "" } = {}) {
  const times = world.times({ from, to, every }), first = seen(name, against, times[0]);
  return times.map(t => {
    const { at, turn, body } = seen(name, against, t), [x, y, z] = minus(at, first.at).map(v => v * 1000);
    const press = (...by: string[]) => by.reduce((sum, one) => sum + world.press(one, name, t), 0);
    return {
      t, doing: world.doing(t), x, y, z, tilt: angle(first.turn, turn), mm_s: length(body.speed) * 1000, deg_s: degrees(length(body.spin)),
      thumb: press("thumb"), fingers: press("index", "middle", "ring", "little"),
    };
  });
}

/**
 * The moments that mattered for a thing: what began and stopped touching it, when it began to move and stood still, and when it
 * slid or tilted in the hand. Look closer at one with `pictures`, some steps before it and some after.
 */
export function happened(of: string, { from = 0, to = 1e9 } = {}): { t: number; what: string }[] {
  const told: { t: number; what: string }[] = [];
  const is = new Map<string, boolean>(), turns = new Map<string, number>();
  // Something is true from now on, if it stays so for a while. It is told of with the time it began.
  const now = (t: number, what: string, on: boolean, begins: string, ends: string) => {
    if (on === (is.get(what) ?? false)) return turns.delete(what);
    const since = turns.get(what) ?? t;
    turns.set(what, since);
    if (t - since < LASTS_S) return;
    is.set(what, on);
    turns.delete(what);
    told.push({ t: since, what: on ? begins : ends });
  };
  const palm = hand_of(), hand = new Set(world.names().find(part => part.bodies.includes(palm))!.bodies), touched = new Set<string>();
  let doing = "", held: { at: Vector; turn: Turn } | null = null, slid = 0, tilted = 0;
  for (const t of world.times({ from, to })) {
    if (world.doing(t) !== doing) told.push({ t, what: `begins: ${doing = world.doing(t)}` });
    const { at, turn, body } = seen(of, palm, t);
    const by = new Set(body.touches.filter(touch => touch.press > TOUCHES_N).map(touch => touch.by));
    by.forEach(name => touched.add(name));
    for (const name of touched) now(t, name, by.has(name), `${name} touches`, `${name} no longer touches`);
    now(t, "moves", length(body.speed) > MOVES_M_S, "it begins to move", "it stands still");
    // In the hand: only the hand touches it.
    if (!by.size || [...by].some(name => !hand.has(name))) { held = null; continue; }
    if (!held) [held, slid, tilted] = [{ at, turn }, 0, 0];
    const slides = length(minus(at, held.at)) * 1000, tilts = angle(held.turn, turn);
    if (slides > slid + SLIDES_MM) told.push({ t, what: `it has slid ${(slid = slides).toFixed(1)} mm in the hand` });
    if (tilts > tilted + TILTS_DEG) told.push({ t, what: `it has tilted ${(tilted = tilts).toFixed(1)} degrees in the hand` });
  }
  return told.sort((a, b) => a.t - b.t);
}
