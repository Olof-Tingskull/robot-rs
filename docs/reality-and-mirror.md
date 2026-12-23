# Reality and the mirror (the next step; not built)

The owner's idea, 2026-12-24, "my thought just now". There are to be two worlds.

| | **Reality** | **The mirror** |
|---|---|---|
| what it is | today's simulation, made much more real | what the robot believes the world looks like |
| physics | yes | none: things only stand where they were last seen |
| looks | as real as it can: dark, hard light, textures, details | plain shapes, as now |
| the robot may | take pictures, only from its cameras: three or four fixed in the room, and one that sits on the robot and can be turned | measure anything, and take pictures from anywhere |
| can it be wrong | no, it is what is so | yes, a little off |

- **What is fixed is known beforehand**: walls, worktops, cupboards. The robot mostly lives in the same room, so the owner can measure some of it once, and there the mirror is right.
- **A language model sets up the rest** from the cameras' pictures, as a part of the harness: what there is, what stands still and what can move. Each thing gets a
  name and an id.
- **Quicker AI models then follow the loose things**, not the language model. The cup moves, the cameras know it again, and the same cup is moved in the mirror.
- **The mirror is simple**: a glass may be just a cylinder there.
- **The errors of seeing come by themselves**, from real-looking pictures and what the models make of them. They need not be made up.
- **Reality is drawn with really good graphics**, ray tracing if need be. No AI filter over it (thought of and dropped).
- Later the first world is changed for the real kitchen. The mirror, the functions and the harness stay as they are.

## What follows from it (proposed, not decided)

- **The functions measure only in the mirror.** Today they read the simulation (`look` in `runner/src/live.rs`): that is the one place to cut.
- **Touch has to do much more** (the owner). The cameras will sit high up, so the hand easily hides the thing. "I touch it now, so I know about where it is; I moved so many millimetres, so it is about there."
  What the hand feels, and how far it has moved, puts the mirror right as the cameras do.
- **New ways of behaving**: moving the hand out of the way to look, feeling its way to a thing.
- **The language model draws up the mirror and looks in now and then.** It measures in the mirror, and knows that other systems move things there by themselves. It is told when something moved. It can
  look at the cameras' pictures itself, and put the mirror right if it has gone quite wrong.
- **What the robot feels does not go through the cameras**: its motors' angles, how hard its strings pull. Functions that today ask how hard a finger presses on a thing have to manage with that.
- **What the hand holds is hidden by the hand.** The mirror lets it go along with the hand until a camera sees it again.
- **The drawing is what costs.** The cameras look all the time, so pictures are needed all the time: five cameras, ten times a second, are over 2000 pictures for one thing carried across the
  kitchen. At 2 seconds a picture that is more than an hour, at 20 ms under a minute. So two ways of drawing the same room: a quick one for the cameras' loop, and a slow, finest one for single pictures
  and for the page. The world can stand still while a picture is drawn, so slow drawing makes a run take longer but changes nothing in it.
- **Look seldom when little happens**: a camera needs few pictures of a room that stands still.
- **The benchmarks judge reality**, never the mirror. How far apart the two are is a number of its own for every run.

## In this order (proposed)

1. Two worlds, and the mirror exact. Every run has to come out just as before.
2. Reality drawn as real as it can be, from the cameras.
3. The language model sets up the mirror from the pictures.
4. Quick models follow the things in the pictures. The errors come from here.
5. Touch: what the hand feels and how far it moved puts the mirror right where the cameras cannot see.

Before 2, perhaps, one evening with the mirror moved some millimetres on purpose: it tells how good the seeing has to be, before the models are chosen.
