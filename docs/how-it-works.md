# How it works

In one line: **a language model calls functions, functions give the robot orders, the robot moves in the physics, and everything is saved and shown.**

```
 a language model, or a list of calls
        |  "pick up the can"
        v
 functions (TypeScript)        open_wide, come_in, wrap, lift, carry, put_down ...
        |  orders: wind a string, turn a motor, go there, hold on
        v
 +--- every step, half a millisecond to one ---------------------+
 |  instincts    keep the grip pressed, still the swinging       |
 |  hardware     strings, motors and winches, with their faults  |
 |  physics      weights, contacts, friction                     |
 +---------------------------------------------------------------+
        |  pictures of where everything is
        v
 a saved run  ->  the benchmarks judge it  ->  the page shows it
```

## The words

- A **part** (`runner/parts`): bodies and joints. A can, a door, the kitchen. The robot is one too (`robot/config`).
- A **scene** (`runner/scenes`): parts put together, a task, and where the robot begins. In folders: `physics`, `hand`, `arm`, `hand_and_arm`, and `mine`
  for those made on the page; `kitchen` is the empty room. The kitchen stands round every one. z = 0 is what the scene stands on: the table, the worktop or the floor.
- A **system** (`runner/src/systems`): what gets its turn every step. Which ones, and what the robot is made of, is said in `runner/systems/<name>.toml`.
- A **setting**: which motors, how wrong they are, how unlike the world is. Said when the run is started (`docs/running.md`).
- A **function** (`functions/library`): something the robot can do. A **recipe** (`functions/recipes.toml`, `functions/recipes/`): which functions take a thing, in
  which order, and the thing's own numbers if it needs any.
- A **run**: a scene, run once. `data/<scene>/<when>_<robot>/` with what happened (`run.json.gz`), what ran (`about.json`), every call (`calls.jsonl`) and copies of
  the files it was set up from.

## The runner

`runner/src/lib.rs`. It builds the world from a scene and lets each system have its turn, over and over. `live.rs` is a world that waits: time stands still until
a function lets it go on. That is what lets a model think for as long as it likes. It can go back to an earlier moment and be done again from its orders,
exactly, since nothing is left to real chance.

## Who may do what

| | what it is | may look at | may change | changed while a world lives |
|---|---|---|---|---|
| the physics, the scene | what is given | | | no |
| `hardware` | the robot as it is built: an arm with a hand, an arm, or a hand | | the world, by its strings, motors and winches | no |
| `instincts` | what the robot does by itself, all the time ("keep it pressed") | everything | only what the hardware is told | no: a new version |
| functions | open, squeeze, lift; they call each other | everything | only what the hand is told, and which instincts are on | yes |

Setting a force on a thing, or moving it, is cheating: only the hand can move a thing.

## Versions

Four things have a version: the **function runner**, the **instincts**, the **hardware** and the **physics**. A version is made of the system's own code (and for the hardware, the
robot's file), and gets the next number when that changes (`data/versions.json`). Two things never give a new version: the functions, which are the function
runner's content, and the settings, which are its input. Both are saved with the run.

## The functions

TypeScript, run by QuickJS inside the same program as the physics, so that a new one can be written while the world goes on. All that a function can reach is in
`functions/robot.d.ts`: look at anything, order only the robot. `library/` is a tree of folders, and each says in `about.md` what belongs in it. They call
each other, and at the bottom are always the same few orders. A run can be done again from those orders alone.

**The code is to grow slower than what the robot can do.** So: no function for one single thing, a thing's own numbers go in its recipe, and the aim is that it needs none.

## From simulation to reality

`robot/` cannot reach the simulation; the build does not let it. Of the systems, `physics` goes away on the real robot, and `hardware` drives real motors. **One thing is
not so yet:** the functions see where everything is, exactly, straight from the simulation. On a real robot a camera takes that place.

**What the robot sees and what is so** are kept apart in two places already, and a camera that sees a little wrong belongs beside them. Weights and friction: `runner/src/unlike.rs`
remembers what is thought of a thing (`state.thought`), and `runner/src/live.rs` (`look_at_body`) tells the functions that. The arm's own hand: seen up to 2 mm beside where it
is (`eye_mm` in `runner/faults.toml`). A place that is seen wrong has to be the same wrong for the functions, the arm's planning (`runner/src/live/arm.rs`) and the model's pictures; the
benchmarks go on judging what is so.
