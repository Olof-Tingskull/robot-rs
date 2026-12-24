# robot-rs

![The robot wrecks a simulated kitchen: it sweeps the table, turns it over, throws the chairs and a mug, and sweeps the worktop](docs/rampage.gif)

*The rampage, just for fun, in the simulation, at three times the speed. Its motors and the physics are wrong on purpose.*

**A kitchen robot at home, built in simulation first.** It hangs in ropes from the ceiling, with one arm and one hand, and does the ordinary things: fetches the milk, sets
the table, puts things away. When it does them in the simulation, with room to spare, it is built for real.

## The idea

**First a very good simulation, and everything goes out from it.** In it a robot can try a thing a thousand times, day and night, with nothing broken and nothing bought. So
the simulation has to be right where it matters, and a little worse than reality everywhere else. A language model then builds up the robot's ability inside it: it
tries, sees what happened, and writes the functions that are missing. What grows is a **library of functions**, and that library, not a finished program and not a
trained network, is what the robot can do. The same library is then to run on the real robot.

1. **A language model sits in the driver's seat.** It is told what to do, looks at the world, and calls functions: take, carry, open, put down.
2. **Functions are how it learns.** Small, general, calling each other; at the bottom always the same few orders to the motors. When something does not work
   the model writes or mends a function, while the world goes on. How a thing is taken is saved as a list of calls, so that it can be done again.
3. **Instincts are what it does all the time without being told**: keep the grip pressed, stop the swinging.
4. **The code is to grow slower than what the robot can do.** After each new thing: what can be used again?
5. **Everything is shown on one page**, where a person watches the runs, and talks with the model while it works.

Later, perhaps: a neural network that learns from all the runs and takes over what the functions do.

## From simulation to reality

- The robot's own code never reaches the simulation. The motors and the senses are changed for real ones, and the rest stays.
- **The simulation is made worse than reality, on purpose**, so that what works here works there: motors that are late, weak, uneven and a little wrong, things heavier and
  more slippery than thought. Three levels; the hardest is what counts. The motors are bad, but nothing breaks.
- The sizes of all these faults are guesses until something real has been measured.

## What is done

- A physics engine, the owner's kitchen from measurements in their film, 44 things to take, and a run and a verdict for each.
- The hand, the arm on eight ropes, and both in one, which carries things between the table and the worktop.
- The functions, a list of calls for nearly every thing (not a chopstick or a table knife), and the page with its chat (Claude or Gemini).
- The real robot reckoned through and drawn: forces, motors, prices.

## What comes next

1. **Reality and the mirror**: the robot sees the world only through cameras, and measures in its own picture of it, which may be a little wrong. Until now it knows exactly
   where everything is. The greatest step left. `docs/reality-and-mirror.md`
2. Take the 44 things at the hardest level. The dead zone and the errors by chance are what costs most now.
3. Several tries a thing, each with its own errors, so that luck does not decide. Weight that sits askew, sizes a little off.
4. The errands with the whole robot: the cupboards, the plates, the pot.
5. A simpler, cheaper, lighter robot as a fourth hardware. The one drawn weighs about 40 kg.
6. **The first real thing: one finger, one motor and a string on a table.** It gives the first measured numbers in place of the guesses.

## The parts

| folder | what it is |
|---|---|
| `simulation/` | The physics. Knows nothing about the robot. |
| `robot/` | What the robot works out by itself: a grip, a way through the room, the ropes' lengths. Cannot reach the simulation. |
| `runner/` | Puts a world together, runs it step by step, and saves the run. The scenes and the systems are here. |
| `functions/` | What the robot can do, in TypeScript, and the list of calls for each thing. |
| `harness/` | The page: the runs as films, and a chat where a language model steers the robot in a living world. |
| `scripts/` | Reads saved runs: judges them, tells them in words, draws them. |
| `math/` | Vectors and turns, used by all. |
| `data/` | The runs and the conversations. Not in git. |

## Try it

```bash
cargo run --release --bin page                                        # then open http://localhost:8782
cargo run --release --bin take -- hand_and_arm/from_side/cylinders/can  # the robot takes a can, and the run is saved
cargo test --release
```

## Read on

- `docs/how-it-works.md`: how it all hangs together. Begin here.
- `docs/running.md`: running, judging, and making the world worse on purpose.
- `docs/robots.md`: the hand, the arm on ropes, and their versions.
- `docs/harness.md`: how a language model steers it.
- `docs/reality-and-mirror.md`: the next step.
- `docs/the-real-robot.md`: forces, motors, prices and what is still a guess, for building it.
- `docs/results.md`: how each thing went last time.
- `docs/lessons.md`: what we found out, and what bites.
- `CLAUDE.md`: how we work here.
