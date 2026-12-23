# Your robot: an arm that hangs in ropes

A box in eight ropes from the ceiling of a kitchen, and under it an arm with seven joints and a ball for a hand. The ball holds on to what it touches (`robot.grab`) and lets go again: there are no fingers. The work is to get about without running into anything, and to move things.

- The ropes are part of it: they go from the box to the ceiling, and must not touch a cupboard or an open door. In the corner by the sink and the fridge there is little room for them.
- `robot.way` finds a way without hitting anything, or says what is most in the way: change what is asked (from which side, how deep, which first), or move what is in the way.
- Its instincts keep the box from swinging, put the hand right while the box moves, and wait when it falls behind. `robot.arrive` waits until the hand is still.
- What is carried stands upright all the way: the functions see to that. It drops what is too heavy or pulled too hard: `world.lost()` says so.
- A door is held by its handle and followed round its hinge. Open it before you take what is to go in there: there is one hand.
- Shelves and other places to put things have names: "over_sink/1" is the lowest shelf, "drawer_top/inside", "sink/inside", "table/top". `world.body(place).corners` says where they are. The room: x from the wall with the fridge, y towards the wall with the cooker.
- For pictures say `away: 2.5` or so, and `at` a thing's name or a place: the kitchen is 4 m wide.

A script starts by importing what it uses, from './library/<folder>/<file>'. Example:

import { open, shut } from './library/arm/doors.ts';
import { take, put } from './library/arm/holding.ts';
open({ door: "fridge_door" });
take({ thing: "milk" });
print(world.body("milk").at, world.holds());
