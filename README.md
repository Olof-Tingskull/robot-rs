# robot-rs

- `simulation/`: the physics. Knows nothing about the robot. Its interface is `simulation/src/api.rs`.
- `robot/`: the robot's own code: plans a grip and closes by feel. Cannot reach the simulation. Its interface is `robot/src/hand.rs`.
- `runner/`: puts a world together, runs it, saves the run, and shows it. Start in `runner/src/lib.rs`.
- `data/`: the runs. Not in git: they can be made again.
- `workbench/`: the older tools (the test of all 50 things, its grading and its viewer), and the bridge between the hand
  and the world, which the runner uses.
- `math/`: vectors and turns, used by all.

## A run

- A **part** (`runner/parts`) is bodies and joints: a floor, a can, a door. The hand is one too (`robot/config/hand3.toml`).
- A **scene** (`runner/scenes`) is parts put together, and the task for a robot in it. Scenes lie in folders.
- **Systems** (`runner/systems`) say what runs in the scene: nothing, the physics, the robot with a chosen brain.
  Each name in them is a file in `runner/src/systems`.
- A **run** is a scene with some systems: `data/<scene>/<when>_<systems>/`, with what happened (`run.json`), what ran
  (`about.json`), and copies of the files it was set up from.
- A **benchmark** (`runner/src/reading/benchmarks`, its limits in `runner/benchmarks`) reads a saved run and puts a tag on it.
  So far one: `grip`. Everything that reads a saved run lies in `runner/src/reading`, and gets nothing but the run.

```bash
cargo run --release --bin runner -- grip/from_side/cylinders/can robot_instinct
cargo run --release --bin runner -- grip robot_instinct       # every scene in a folder
cargo run --release --bin page                                # then open http://localhost:8782
cargo run --release --bin read -- judge                       # tag every saved run anew, after a limit was changed
cargo run --release --bin read -- tell data/<scene>/<run>     # one run told in words and numbers
cargo test --release
```

The older tools:

```bash
cargo run --release --bin bench_grip -- --use-recipes
cargo run --release --bin viewer -- --serve-only              # http://127.0.0.1:8781
```
