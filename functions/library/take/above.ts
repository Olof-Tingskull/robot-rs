// Taking a thing from above, between the thumb and the fingers. Every number is GUESS or found by trying (SIM) if nothing else is said.

import { after, plus, radians, rotated, turned } from "../sums/geometry.ts";
import { enough, form, type Grip, PALM, palmTo, pressed, THIN } from "../hand/grip.ts";
import { lift } from "./held.ts";

// MEASURED in the simulation: how to stand to have this much room between the thumb and the fingertips, both near the floor.
const SHAPES = [
  // room mm, palm turned, base string, tips string, thumb's root; then from the palm to the thumb's inside: across, along, down (mm)
  [15, 90, 1.00, 0.10, 75, -2.0, -31.8, 101],
  [22, 90, 1.00, 0.10, 80, 5.0, -27.2, 103],
  [26, 90, 1.00, 0.00, 75, -2.0, -31.8, 101],
  [33, 90, 1.00, 0.00, 80, 5.0, -27.2, 103],
  [41, 90, 1.00, 0.00, 85, 12.1, -22.4, 105],
  [45, 90, 1.00, 0.00, 90, 17.0, -17.0, 106],
  [48, 87, 0.64, 0.05, 90, 21.8, -17.0, 105],
  [61, 87, 0.58, 0.05, 90, 21.8, -17.0, 105],
  [67, 87, 0.55, 0.05, 90, 21.8, -17.0, 105],
  [72, 84, 0.49, 0.10, 90, 25.7, -18.3, 105],
  [84, 84, 0.43, 0.10, 90, 25.7, -18.3, 104],
  [90, 81, 0.40, 0.05, 90, 29.6, -18.3, 104],
  [103, 78, 0.28, 0.15, 90, 33.3, -18.3, 102],
  [112, 78, 0.25, 0.10, 90, 33.3, -18.3, 102],
];
const KNUCKLES_MM = 56;       // MEASURED: the room between the thumb and the fingers up at the palm
const FLOOR = 0.0014;         // how near the floor the ends come

/** The shape for this much room, between the two nearest measured ones. */
function shapeFor(room: number) {
  const mm = Math.max(room * 1000, SHAPES[0][0]), next = SHAPES.findIndex((shape, i) => i > 0 && mm <= shape[0]);
  if (next < 0) throw new Error(`${mm.toFixed(0)} mm is more than this hand opens`);
  const a = SHAPES[next - 1], b = SHAPES[next], u = (mm - a[0]) / (b[0] - a[0]);
  return a.map((v, i) => v + (b[i] - v) * u);
}

/**
 * Opens for the thing's width and some `room` beside it. `wall`: the fingers will stand still and the thumb lean in, as for thin
 * things, or the other way round. `swing`: the thumb turned in under the fingers' middle (degrees).
 */
export function open_to(grip: Grip, { wall = grip.width < THIN, room = wall ? 0.013 : 0.009, swing = wall ? 10 : 0 }: { wall?: boolean; room?: number; swing?: number } = {}) {
  doing("PreOpen");
  const [, , base, tips, thumb] = shapeFor(grip.width + room);
  Object.assign(grip, { wall, room: grip.width + room, open: { base, tips, thumb, swing } });
  form(grip.open);
  run(0.8);
}

/**
 * Straight down with the thing between the thumb and the fingers. `high`: stop this much sooner; if not told, a thin thing with
 * upright sides is taken some way up, where the thumb comes free of its top edge. `along` and `off`: this far aside, along the
 * thing and across it. `share` of the room is at the thumb.
 */
export function come_down(grip: Grip, { high = grip.wall && grip.widest === grip.high ? 0.3 * grip.high : 0, along = 0, off = 0, share = 0.55 } = {}) {
  doing("Approach");
  const [room, turn, , , thumb, thumbAcross, thumbAlong, down] = shapeFor(grip.room);
  const swung = grip.open.swing * (0.1 + (90 - thumb) * 0.031);       // MEASURED: how far that brings the thumb's end (mm)
  const across = off + grip.width / 2 + share * (room / 1000 - grip.width) - thumbAcross / 1000;

  // The fingers slant outwards from the palm: how far down there is room for the thing between them.
  const fits = room > KNUCKLES_MM ? Math.max(0, (grip.width * 1000 + 2 - KNUCKLES_MM) / (room - KNUCKLES_MM)) * down / 1000 : 0;
  const z = Math.max(down / 1000 + FLOOR + high, grip.high + PALM + 0.004, grip.widest + fits);

  const round = turned(grip.way, [0, 0, 1]);
  grip.side = rotated(round, [1, 0, 0]);
  const [x, y] = plus(grip.middle, rotated(round, [across, along - (thumbAlong + swung) / 1000, 0]));
  palmTo([x, y, z + Math.max(0.05, grip.high)], { turn: after(round, turned(turn, [0, 1, 0])) });
  palmTo([x, y, z]);
}

/**
 * The side that does not stand still closes until the thumb feels so many `newtons`, and keeps it so until put_down. The fingers'
 * ends curl in meanwhile, at most to `curl`; the thumb leans in by `lean` degrees at a time.
 */
export function squeeze(grip: Grip, { newtons = enough(grip, 0.6, 5), curl = 0.32, lean = 0.15, at_most = 2.5 } = {}) {
  doing("Close");
  if (grip.wall) {
    robot.hold(grip.thing, "thumb", newtons, [{ what: "turn", name: "thumb_lift", a_second: -50 * radians(lean), until: 0 }]);
  } else {
    robot.wind("fingers_base", 1, 0);
    robot.hold(grip.thing, "thumb", newtons, [
      { what: "pull", name: "fingers_base", a_second: 150, until: 60 },
      { what: "wind", name: "fingers_tips", a_second: 0.2, until: curl },
    ]);
  }
  // What it could not feel by now it will not feel by pulling harder.
  if (!pressed(grip, newtons, at_most)) robot.relax();
}

/** Up and away. */
export function leave(grip: Grip) {
  doing("Retract");
  lift(grip);
  doing("Done");
  run(0.6);
}
