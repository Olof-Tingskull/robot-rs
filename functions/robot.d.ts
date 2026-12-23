/**
 * All that a function can reach. Lengths in metres, angles in radians, forces in newtons, times in seconds.
 * z is up, and z = 0 is what things stand on: the floor, or the top of the table if there is one (the floor is then 72 cm down). Time stands still until something lets it go on: run, until, robot.arrive.
 */

/** x, y, z */
type Vector = [number, number, number];
/** How something is turned: w, x, y, z. */
type Turn = [number, number, number, number];

interface Touch { by: string; at: Vector; force: Vector; press: number }
interface Body {
  /** Its middle. */
  at: Vector; turn: Turn; speed: Vector; spin: Vector;
  /** For example "Box { half: ... }" or "Cylinder { radius: ..., half_height: ... }". */
  shape: string;
  /** The eight corners of the box that just holds it, turned as it is. */
  corners: Vector[] | null;
  kg: number | null; friction: number;
  /** What it is fastened to and moves with: a handle's door. */
  part_of: string | null;
  touches: Touch[];
}
interface Joint {
  at: number; speed: number; effort: number; stops: [number, number] | null;
  /** It slides along its axis (a drawer), or turns about it. The axis goes through this point. */
  slides: boolean; through: Vector; axis: Vector;
}
interface String_ { pulls: number; strongest: number; /** 0 open, 1 closed */ wound: number; told: number; may_pull: number }
interface Tighten {
  /** "pull": how hard a string may pull (N). "wind": how far it is wound in (0 to 1). "turn": a motor's angle. */
  what: "pull" | "wind" | "turn";
  name: string;
  /** So much more every second (less, if negative), but not past `until`. */
  a_second: number; until: number;
}

/** A way of the arm's hand, as it is when it hangs straight down ([0, 0, -1] is the way it points), and which way that is to be in the room. */
type Pointing = [hand: Vector, room: Vector];
/** Where the arm's hand is to be. */
interface Aim {
  at: Vector;
  /** What of the hand is to be there, seen from its middle as it hangs straight down: for example the middle of what it holds. */
  of?: Vector;
  /** One leaves the hand free to turn about that way, two say it all, none leaves it free. */
  keep?: Pointing[];
  /** How far open doors and drawers are by then (radians, metres). */
  open?: Record<string, number>;
  /** Share of the speed on the way here: something is set down slower than it is carried. */
  speed?: number;
}
/** Postures of the arm, so far apart in time: where its box hangs, and its joints. */
interface Way { every_s: number; postures: { body: Vector; joints: number[] }[] }

/** Looking: everything can be seen, nothing can be changed. With `t`: as it was at that time. */
declare const world: {
  time(): number;
  /** Every name there is, part by part. */
  names(): { part: string; bodies: string[]; joints: string[]; motors: string[]; strings: string[] }[];
  /** What is to be done: take this thing, coming from there, and set it down this far away. */
  task(): { take: string; from: "side" | "above" | "edge"; move: Vector };
  /** What is to be done when it is an errand for the arm: [thing, place], and doors and drawers that are to be shut. */
  errand(): { words: string; put: [string, string][]; shut: string[] };
  body(name: string, t?: number): Body;
  joint(name: string, t?: number): Joint;
  string(name: string, t?: number): String_;
  /** What the arm's hand holds, and what was pulled out of it since it was last told to hold on. */
  holds(): string | null;
  lost(): string | null;
  /** The angle a motor was told to hold. */
  motor(name: string, t?: number): number;
  /** How hard bodies whose names begin so press on a body: "thumb" is the whole thumb. */
  press(by: string, on: string, t?: number): number;
  /** What was being done: "Lift", "Carry" ... */
  doing(t?: number): string;
  /** The moments that are remembered since the world began, 60 a second for the hand and 20 for the arm, or at least `every` seconds apart. */
  times(span?: { from?: number; to?: number; every?: number }): number[];
};

/** Ordering the robot: the hand (`wind` to `relax`) or the arm (`way` to `still`), whichever is in this world. An order stays until it is ordered otherwise. */
declare const robot: {
  /** Winds a string to a share of its way (0 open, 1 closed), pulling at most this hard. */
  wind(string: string, share: number, newtons?: number): void;
  /** A string pulls this hard, as far as it goes. */
  pull(string: string, newtons: number): void;
  /** A motor turns its joint to an angle. */
  turn(motor: string, radians: number): void;
  /** The palm goes to a place and a turn. What is not said stays as it is. Does not wait: robot.arrive does. */
  go(palm: { to?: Vector; turn?: Turn; m_s?: number; rad_s?: number }): void;
  /** Lets time go on until the palm stands still where it was sent. */
  arrive(): void;
  /**
   * An instinct: from now on, whenever the bodies whose names begin with `by` feel less than so many newtons of the thing, the
   * hand tightens, by itself, whatever else is done. It never loosens. Off with robot.relax.
   */
  hold(thing: string, by: string, newtons: number, tighten: Tighten[]): void;
  /** All instincts off. The strings and motors stay as they are. */
  relax(): void;
  /**
   * A way for the arm's hand: freely to the first aim, then from each to the next, near enough straight (put them a few cm apart). It
   * keeps clear of everything, but the hand may touch what is in `touch`. `free` and `near`: how far to keep off (m), the robot and what
   * it holds, on the free way and after the first aim. `level`: what must not tip on the way. Orders nothing. Wrong if there is no way.
   */
  way(wanted: { aims: Aim[]; touch?: string[]; level?: Pointing[]; free?: [number, number]; near?: [number, number]; speed?: number }): Way;
  /** The arm goes that way by its instincts, and stays at its end. Does not wait: robot.arrive does. */
  follow(way: Way): void;
  /** The arm's hand holds on to a thing, if it touches it. Round a handle ("fridge_door/handle") it can turn. */
  grab(thing: string): void;
  drop(): void;
  /** The arm's instinct to still its box, on or off. */
  still(on: boolean): void;
};

/** Lets time go on. */
declare function run(seconds: number): void;
/** Lets time go on until something is true, at most so long, looking `every` so often. Says whether it came true. */
declare function until(is_true: () => boolean, at_most: number, every?: number): boolean;

/** The arm's are the last ones. */
type Doing = "Go" | "Take" | "Put" | "Open" | "Shut" | "Rest" | "PreOpen" | "Approach" | "Close" | "Lift" | "Carry" | "Lower" | "Release" | "Retract" | "Done";
/**
 * Says what is being done, for the film and for the test that judges it. The test looks for them in this order. A function says
 * it first thing; what the functions it calls say does not count.
 */
declare function doing(what: Doing): void;
/** Shows something to whoever wrote the script. */
declare function print(...what: unknown[]): void;
/** Prints rows as a table (CSV). */
declare function table(rows: Record<string, unknown>[]): void;
/**
 * Shows curves of rows, for example of `track`: every column of numbers, or those in `panels`, one panel under another, each with its
 * own scale: [["thumb", "fingers"], "tilt"]. `marks`: upright lines with a word, for example what `happened` gives.
 */
declare function chart(rows: Record<string, unknown>[], how?: { along?: string; panels?: (string | string[])[]; title?: string; marks?: { t: number; what: string }[] }): void;
type Side = "side" | "other_side" | "front" | "back" | "top" | "below" | "corner" | Vector;
/**
 * Shows a sheet of pictures, at most 40: every side in `from` (a row each) at every time in `t` (a column each). Few at a time are large,
 * many are small. `from`: which way it is seen from: "front" is from +x, "side" from -y, or a direction of your own.
 * `at`: a place, or a body, which is then followed (else the thing that is taken). `away`: from how far (m): 0.25 is near.
 * Red lines are forces, 4 mm a newton. `speed`: bodies that get a blue line, as far as they go in 0.1 s. `trail`: bodies whose way so
 * far is drawn in purple. `hide`: bodies left out, by how their names begin. `say`: words of your own over each picture.
 */
declare function pictures(what: { at?: Vector | string; from?: Side | Side[]; away?: number; t?: number | number[]; say?: (t: number) => string; hide?: string[]; trail?: string[]; speed?: string[]; forces?: boolean }): void;
/** Kept from one script to the next, until the world is reset. Only plain values. */
// deno-lint-ignore no-explicit-any
declare const memory: Record<string, any>;
