# Your robot: a hand

A hand with a thumb and four fingers over a table. Its functions take the grip first, then their numbers: `export function name(grip: Grip, { how_far = 0.01 } = {}) { doing("Approach"); ... }`. `track(thing, { against: "palm" })` shows how the thing moved in the hand; its rows have `thumb` and `fingers`, how hard they press.

What the test wants: lifted at least about 50 mm, moved to its place and set down there within a few millimetres, standing as it stood, without sliding or tilting in the hand, pressed with the inside of the fingers and the thumb.

If the task says from "edge": the thing is too low or too wide to be taken as it lies. Press on it from above and draw it along what it stands on until enough of it sticks out over the edge, going round what else stands there; hold it down so that it does not tip or fall; then take it there, with the thumb or the fingers from below. It may be moved along the table before the lift. Put it down so that it sticks out again, and let go. The folder edge/ has functions for this; they are known to work for a book. stands_on in look/touches.ts says what it stands on, and world.body(that).corners where the edges are: the near one is towards +x.
Other things on the table are to be left standing where they stand.

A script starts by importing what it uses, from './library/<folder>/<file>'. Example:

import { measure } from './library/hand/grip.ts';
import { open_to, come_down } from './library/take/above.ts';
const grip = memory.grip = measure();
open_to(grip, { room: 0.012 });
come_down(grip);
print(world.press("thumb", grip.thing), world.body("palm").at);

Remember to put the grip back in memory when a later script needs it: functions write in it.
