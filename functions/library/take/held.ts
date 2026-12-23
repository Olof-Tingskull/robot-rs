// What is alike however a thing is taken. Every number is GUESS or found by trying (SIM) if nothing else is said.

import { after, back, degrees, length, minus, plus, radians, rotated, times, turned, up } from "../sums/geometry.ts";
import { form, type Grip, palmTo } from "../hand/grip.ts";

const LIFT = 0.095;
const LOST = 0.2;               // further from the palm than that, besides its own size, it is not held any more
const FAR = 0.4;                // further than that a way is found round what there is

/** Slides the hand until the side that will stand still feels the thing: the thumb, or the wall of fingers. */
export function lean_against(grip: Grip) {
  doing("Approach");
  const still = grip.wall ? ["index", "middle", "ring", "little"] : ["thumb"];
  robot.go({ to: plus(world.body("palm").at, times(grip.side, grip.wall ? 0.02 : -0.02)), m_s: 0.03 });
  until(() => still.reduce((sum, finger) => sum + world.press(finger, grip.thing), 0) > 0.05, 0.7);
  robot.go({});
}

/** Straight up. */
export function lift(_grip: Grip, { high = LIFT } = {}) {
  doing("Lift");
  palmTo(plus(world.body("palm").at, up(high)), { m_s: 0.12 });
}

/** Moves until the thing is so `high` over where it is to stand, turned as it is to stand. */
export function carry(grip: Grip, { high = LIFT } = {}) {
  doing("Carry");
  const thing = world.body(grip.thing), over = plus(grip.goal.at, up(high));
  if (length(minus(over, thing.at)) < FAR) return bring(grip, high, 0.15);
  // Across the room: it stays upright, and may come to stand turned about.
  const hand = world.body("hand"), seen = (way: Vector) => rotated(back(hand.turn), way);
  const upright: Pointing = [seen([0, 0, 1]), [0, 0, 1]];
  robot.follow(robot.way({ aims: [{ at: over, of: seen(minus(thing.at, hand.at)), keep: [upright] }], level: [upright], touch: [grip.thing], speed: 0.7 }));
  robot.arrive();
  // From here on the hand's ways are as it stands now.
  const [w, , , z] = after(world.body("hand").turn, back(hand.turn)), round = degrees(2 * Math.atan2(z, w));
  grip.way += round;
  grip.side = rotated(turned(round, [0, 0, 1]), grip.side);
  grip.goal.turn = world.body(grip.thing).turn;
}

/** Down until the thing stands where it is to stand. */
export function put_down(grip: Grip) {
  doing("Lower");
  robot.relax();               // the floor is about to carry it: the hand feels less, and shall not press harder for that
  bring(grip, 0, 0.12);
}

/** The hand goes, and turns about the upright, so that it is the thing that comes right, however it sits in the hand. */
function bring(grip: Grip, high: number, m_s: number) {
  const thing = world.body(grip.thing), palm = world.body("palm");
  if (length(minus(thing.at, palm.at)) > LOST + grip.high + grip.deep) throw new Error(`the ${grip.thing} was lost on the way`);
  const left = after(grip.goal.turn, back(thing.turn)), angle = degrees(2 * Math.atan2(left[3], left[0]));
  const round = turned(((angle + 180) % 360 + 360) % 360 - 180, [0, 0, 1]);
  const to = plus(plus(grip.goal.at, rotated(round, minus(palm.at, thing.at))), up(high));
  palmTo(to, { turn: after(round, palm.turn), m_s, rad_s: radians(30) });
}

/** Lets go: at once, or first ever more gently for so many `seconds`, as one does from the side. */
export function let_go(grip: Grip, { seconds = grip.from === "side" ? 0.3 : 0 } = {}) {
  doing("Release");
  robot.relax();
  const { open } = grip, base = world.string("fingers_base"), tips = world.string("fingers_tips").told, thumb = world.motor("thumb_lift");
  const steps = Math.round(seconds / 0.02);
  for (let step = 1; step <= steps; step++) {
    const u = step / steps;
    robot.turn("thumb_lift", thumb + (radians(open.thumb) - thumb) * u);
    robot.wind("fingers_tips", tips + (open.tips - tips) * u);
    if (!grip.wall) robot.wind("fingers_base", base.told, base.may_pull * (1 - u));
    run(0.02);
  }
  form(open);
  run(0.5);
}
