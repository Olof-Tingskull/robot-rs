# robot-rs

Where it is going: `VISION.md`.

- `simulation/`: the physics. Knows nothing about the robot. Its interface is `simulation/src/api.rs`.
- `robot/`: the robot's own code: plans a grip and closes by feel. Cannot reach the simulation. Its interface is `robot/src/hand.rs`.
- `runner/`: puts a world together, runs it, and saves the run. Start in `runner/src/lib.rs`.
- `functions/`: what the robot can do, in TypeScript (`library/`), run by QuickJS in the same program as the physics. What a
  function can reach is said in `robot.d.ts`. `recipes.toml` and `recipes/` are how each thing is taken: which functions, in
  which order, and the thing's own numbers if it needs any.
- `harness/`: the page: the saved runs, and a chat where Claude or Gemini steers the robot in a living world while one watches.
- `scripts/`: reads saved runs: puts tags on them, tells them in words. Gets the saved run and nothing else.
- `data/`: the runs. Not in git: they can be made again.
- `math/`: vectors and turns, used by all.

## A run

- A **part** (`runner/parts`) is bodies and joints: a floor, a can, a door. The robot is one too: the hand (`robot/config/hand3.toml`) or
  the arm (`robot/config/arm.toml`). A scene has one of them.
- A **scene** (`runner/scenes`) is parts put together, the task for a robot in it, and where the robot
  stands. Scenes lie in folders: `physics`, `hand` (the hand alone), `arm` (the arm with a ball for a hand),
  `hand_and_arm` (both: the hand's things once more, carried between the table and the worktop, said in one file), `kitchen` (nothing but the room); those made on the page in
  `mine`. The kitchen is round every one of them. `on` says what a scene stands on (`runner/parts/kitchen/stands.toml`: the table, the
  worktop, the floor), and z = 0 is there.
- **Systems** (`runner/systems`) say what runs in the scene: nothing, the physics, the hand and its instincts; and what the
  robot is made of (`hardware`). Each name in them is a file in `runner/src/systems`, and every one must say its version.
- A **run** is a scene with some systems: `data/<scene>/<when>_<systems>/`, with what happened (`run.json.gz`), what ran
  (`about.json`), and copies of the files it was set up from.
- A **benchmark** (`scripts/src/benchmarks`, its limits in a file beside it) reads a saved run and puts a tag on it.
  Two: `grip` for the hand, `errand` for the arm. The runner lets the benchmarks read every run when it is saved.

```bash
cargo run --release --bin runner -- hand/from_side/cylinders/can robot_instinct
cargo run --release --bin runner -- hand robot_instinct       # every scene in a folder
cargo run --release --bin page                                # then open http://localhost:8782
cargo run --release --bin page -- --tailscale                 # and also from your own devices on Tailscale
cargo run --release --bin scripts -- judge                       # tag every saved run anew, after a limit was changed
cargo run --release --bin scripts -- tell data/<scene>/<run>     # one run told in words and numbers
cargo test --release
```

## Who may do what

| | what it is | may look at | may change | changed while a world lives |
|---|---|---|---|---|
| the physics, the scene | what is given | | | no |
| `hardware` | the robot as it is built: an arm with a hand, an arm, or a hand | | the world, by its strings, motors and winches | no |
| `instincts` | what the robot does by itself, all the time ("keep it pressed") | everything | only what the hardware is told | no: a new version |
| functions | open, squeeze, lift; they call each other | everything | only what the hand is told, and which instincts are on | yes |

The first three are systems in Rust, each with a version, and so is what runs the functions. The functions are its content: a changed
one gives no new version. They are TypeScript, so that a new one can be written and run
while the world goes on. Nothing but the hand can move a thing.

## Steering it with functions

```bash
cargo run --release --bin take -- hand/from_above/boxes/phone    # takes the phone by its recipe, and saves the run
cargo run --release --bin take -- hand                           # every thing in the folder, six at a time
cargo run --release --bin again -- data/<scene>/<run>            # does a run again from its orders alone
```

Every call is saved with the run (`calls.jsonl`): the functions, what they called in their turn, and at the bottom the orders,
which are all the hand and its instincts ever hear.

## The other robot: an arm on ropes

`runner/parts/kitchen/room.toml` is the owner's kitchen, measured in their film: about 3 cm right along the walls, 1 to 2 cm on the cupboards. The robot there is a box hanging in
eight crossing ropes, with an arm of seven joints and a ball for a hand, which holds what it touches. It is about getting about without
running into anything, not about fingers.

- `robot/src/arm/` is what it can work out by itself: how long each rope must be, where the arm can hang without tipping (`ropes.rs`), and a
  way for box and joints that touches nothing (`way.rs`). It is handed what stands in the room and knows nothing of the simulation.
- Its instincts (`runner/src/systems/instincts/arm.rs`) damp the swinging and wait until it hangs still.
- Its functions are in `functions/library/arm`: take, put, open, shut, go to.

```bash
cargo run --release --bin take -- arm                            # the errands, a ball for a hand
cargo run --release --bin take -- hand_and_arm                   # the whole robot takes the things
cargo run --release --bin take -- arm/evening shuffles=6         # the same with everything loose a little elsewhere, six ways; not saved
```

The kitchen's own robot is `robot/config/arm_real.toml`: the same arm with the weights, sizes and motors of the robot that is drawn to be built. `robot/config/arm_hand.toml` is that arm with the hand of `hand3.toml` on it instead of the ball; `robot.go` then makes the arm carry the palm (`take -- hand_and_arm`). `arm.toml` is the first, light one.

`robot/config/arm_three.toml` is the same arm in three ropes, which swings: it leans as its weight will have it, and `robot/src/arm/calm.rs` works
out how to let ropes out and in so that a swing dies. Any scene can be run with another robot than its own:

```bash
cargo run --release --bin take -- arm/mug@arm_three
```

Its motors can be others than the drawn ones, and wrong on purpose. Both are said after the robot's name, as many as one likes:

```bash
cargo run --release --bin take -- arm/mug@arm_real+lean             # smaller motors where the arm turns about itself
cargo run --release --bin take -- hand_and_arm@arm_hand+geared+normal  # belts in shoulder and elbow, and every fault at once (light, normal, rough)
cargo run --release --bin take -- arm/mug@arm_real+drawn+late unsaved
```

`robot/config/builds.toml` has the versions of the hardware (each motor's strength at each speed, weight, price), `runner/faults.toml` the faults: late orders,
weak motors, friction, play, uneven turning, angles read wrong, ropes of the wrong length, a dead zone, a little wrong by chance. Nothing breaks. `runner/src/systems/hardware/motors.rs`
does them. `+physics=rough` (`runner/physics.toml`, `runner/src/unlike.rs`) makes weights, friction and the fingertips' skin other than the robot thinks. They are the run's settings (`settings` in `about.json`, with the faults' sizes under `motors`): they go into the systems and give no system a new
version. The run then says how hard each motor worked, in percent of what it bears for ever and of its most. The functions are never told what is wrong.
Left out: the motors' own rotors, how the heat goes away, a voltage that drops.

What it leaves out: without a fault asked for the arm's senses are exact; ropes pass through things and are only kept clear of them by the planning; the ball holds
anything it touches, up to a limit; there is no water; the lamps in the ceiling are missing.

## Letting a model do it

On the page, open the chat and pick a scene, or the other way round. Write what it is to do, or give it a test as its task and say
what you settle for: then it is told what the test found after every try, and goes on until it is good enough.

Who steers is picked under the chat (`harness/models.toml`): Claude through Claude Code (`claude`), or Gemini through Google's
Antigravity (`agy`). Both run on the subscription you are signed in to; no key is given to them. They have five tools and nothing
else: run a script, write a function, read one, start the world anew, and finish. They cannot reach files or a
terminal, and cannot change a function that was there before. Antigravity reads files without asking, so it is started in a cage
(macOS `sandbox-exec`) where yours cannot be read: elsewhere than on a Mac, Gemini is refused.

They cannot see the film. In a script they can look at all that has happened since the world began, as often as they like: `pictures`
(a sheet: many sides at many times), `track` and `chart` (how something moved, turned and was pressed, as rows and as curves), and
`happened` (what touched, let go, slid and tilted, and when). See `functions/robot.d.ts` and `functions/library/look/see.ts`.

Finish does the whole list from the start in a new world. If that is good enough, and better than the way there was, it is saved in
`functions/recipes/` for that scene. New functions stay in `functions/library/`: a tree of folders, where each folder says in
`about.md` what belongs in it and each file in its first line what it is for. The model is shown the tree and reads how the
functions are called when it needs them; it cannot make a file or a folder without saying what it is for. The types of what is written are checked with
`deno`, if that is installed.

Every conversation is kept in `data/talks/` (`harness/src/checkpoint.rs`) after each thing that is done: what was said, and the
orders the world has been given, from which it is done again exactly. When the page is started again it goes on where it was, and
earlier conversations are listed in the chat, to be taken up again.
