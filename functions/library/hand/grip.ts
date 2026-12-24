// A thing about to be taken, measured from its corners, and how the hand stands to it. Nothing goes by the thing's name.

import { clamp, degrees, length, minus, plus, radians, times } from "../sums/geometry.ts";

export const THIN = 0.029;    // SIM: thinner, the fingers stand still as a wall and the thumb leans in; else the other way round
export const PALM = 0.0125;   // MEASURED: half the palm's thickness
const GRIPS = 1.2;            // SIM: the friction between the skin and a thing
const SAFE = 2.5;             // GUESS: how many times harder to press than what just holds
const HEAVY = 11.8;           // PHYSICS: gravity and what lifting adds to it (m/s²)

export interface Grip {
  thing: string;
  from: "side" | "above" | "edge";
  kg: number;
  /** Across the narrowest way it can be taken, the other way, and which way along the floor the narrow one goes (degrees). */
  width: number; deep: number; way: number;
  middle: Vector;
  high: number;
  /** Up to where it is as wide as it gets: its top, or its middle if it is round or a cylinder lying down. */
  widest: number;
  /** Where it is to stand in the end, and how turned. */
  goal: { at: Vector; turn: Turn };
  /** The fingers stand still and the thumb closes, not the other way round. */
  wall: boolean;
  /** From the fingers to the thumb, along the floor. */
  side: Vector;
  /** From above: the room between the thumb and the fingertips. */
  room: number;
  /** How the hand stands when it is open for this thing. */
  open: Hand;
}

/** How far the two strings of the fingers are wound (0 open, 1 closed), and the thumb's two motors (degrees). */
export interface Hand { base: number; tips: number; thumb: number; swing: number }

/** Measures the thing that is to be taken, the scene's own if no other is said. The grip is what every other function is given. */
export function measure({ take: thing, from, move }: { take: string; from: Grip["from"]; move: Vector } = world.task()): Grip {
  const body = world.body(thing), { at, turn, shape } = body;
  const corners = body.corners!;
  const middle = times(corners.reduce(plus), 1 / 8), high = Math.max(...corners.map(c => c[2]));
  const round = /^(Sphere|Ellipsoid)/.test(shape) || shape.startsWith("Cylinder") && Math.abs(turn[1]) + Math.abs(turn[2]) > 0.1;

  // From one of the lowest corners to the two next to it.
  const low = [...corners].sort((a, b) => a[2] - b[2]).slice(0, 4);
  const sides = low.slice(1).map(c => ({ long: length(minus(c, low[0])), way: alongFloor(low[0], c) })).sort((a, b) => a.long - b.long).slice(0, 2);
  if (sides[1].long - sides[0].long < 0.001) {
    // As wide both ways: the way that needs the least turning. From the side the hand is turned already.
    sides.sort((a, b) => Math.abs(a.way) - Math.abs(b.way));
    if (from === "side") sides.reverse();
  }
  return {
    thing, from, kg: body.kg!, width: sides[0].long, deep: sides[1].long, way: sides[0].way, middle, high,
    widest: round ? middle[2] : high, goal: { at: plus(at, move), turn }, wall: false, side: [1, 0, 0], room: 0,
    open: { base: 0, tips: 0, thumb: 0, swing: 0 },
  };
}

/** Which way a line along the floor goes, from just over -90 to 90 degrees. */
function alongFloor(a: Vector, b: Vector) {
  const JUST = 1e-3;          // a hair under 90 and a hair over -90 are the same way: call it 90
  const way = degrees(Math.atan2(b[1] - a[1], b[0] - a[0])) + 90 - JUST;
  return ((way % 180) + 180) % 180 - 90 + JUST;
}

/** How hard to press to hold it, but within these. */
export const enough = (grip: Grip, least: number, most: number) => clamp(SAFE * grip.kg * HEAVY / (2 * GRIPS), least, most);

/** Holds the hand so, as hard as it goes. */
export const form = (hand: Hand) => {
  robot.wind("fingers_base", hand.base);
  robot.wind("fingers_tips", hand.tips);
  robot.turn("thumb_lift", radians(hand.thumb));
  robot.turn("thumb_swing", radians(hand.swing));
};

/** Waits until the thumb feels so many `newtons`, and does not lose half of it again at once: a bump is no grip. */
export const pressed = (grip: Grip, newtons: number, at_most: number) => {
  const LASTS = 0.1;
  let since = Infinity;
  return until(() => {
    const feels = world.press("thumb", grip.thing);
    if (feels < newtons / 2) since = Infinity;
    else if (feels >= newtons) since = Math.min(since, world.time());
    return world.time() - since >= LASTS;
  }, at_most, 0.02);
};

/** Sends the palm somewhere, and waits until it is there. */
export const palmTo = (to: Vector, how: { turn?: Turn; m_s?: number; rad_s?: number } = {}) => {
  robot.go({ to, ...how });
  robot.arrive();
};
