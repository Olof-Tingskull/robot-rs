# Running

```bash
cargo run --release --bin take -- hand_and_arm/from_above/boxes/phone    # takes the phone by its list of calls, and saves the run
cargo run --release --bin take -- hand_and_arm                           # every scene in the folder, six at a time
cargo run --release --bin take -- arm                                    # the errands, a ball for a hand
cargo run --release --bin take -- arm/evening shuffles=6                 # everything loose a little elsewhere, six ways; not saved
cargo run --release --bin again -- data/<scene>/<run>                    # does a run again from its orders alone
cargo run --release --bin runner -- hand/from_side/cylinders/can robot_instinct   # with other systems than the functions
cargo run --release --bin page                                           # the page, http://localhost:8782
cargo run --release --bin page -- --tailscale                            # and from your own devices on Tailscale
cargo run --release --bin scripts -- judge                               # judges every saved run anew, after a limit was changed
cargo run --release --bin scripts -- tell data/<scene>/<run>             # one run where a thing is taken, told in words and numbers (not the errands)
cargo test --release
```

`unsaved` at the end keeps nothing. `come_down.high=0.003` gives a function another number, for this run only.

## Another robot, and a worse world

What stands after `@` is the robot, and after each `+` a setting:

```bash
cargo run --release --bin take -- arm/mug@arm_three                                  # another robot
cargo run --release --bin take -- hand_and_arm@arm_hand                              # nothing wrong
cargo run --release --bin take -- hand_and_arm@arm_hand+picked+rough+physics=rough   # the hardest
cargo run --release --bin take -- arm/mug@arm_real+drawn+late+play unsaved           # single faults
```

| setting | what it changes | where |
|---|---|---|
| `picked`, `drawn`, `lean` ... | which motors the arm has | `robot/config/builds.toml` |
| `light`, `normal`, `rough` | every motor fault at once: late, weak, uneven, stiff, loose, dead zone, a little wrong by chance, angles and ropes read wrong, the hand seen up to 2 mm beside where it is | `runner/faults.toml` |
| `late`, `play`, `dead` ... | one of them alone | the same |
| `physics=light`, `normal`, `rough` | things' weights, friction and the fingertips' skin are not what the robot thinks | `runner/physics.toml` |

`-2` after a word (`rough-2`) is the second lot of what is drawn by chance; the same lot is the same every time. The functions are never told what is wrong. The
motors are bad, but nothing breaks. The scenes in `hand_and_arm` have the hardest as their own robot (`runner/scenes/hand_and_arm.toml`).

**Not there yet:** a camera that sees the things a little beside where they are, weight that sits askew, sizes a little off.

## Making one thing better

Say the marker. `T=hand_and_arm/from_above/cylinders/marker`.

1. `target/release/take $T` runs it with the hardest faults, and saves it. `target/release/scripts tell data/$T/<run>` says what happened; the page shows the film.
2. How it is taken: `functions/recipes.toml`, `[ways]` says which functions, `[things]` its own numbers, if any. A `functions/recipes/hand_and_arm/<...>.json`, if there is one, goes before that. The
   functions for taking from above are in `functions/library/take/above.ts`, what is common in `held.ts`, how a thing is measured in `library/hand/grip.ts`.
3. Try: `target/release/take $T come_down.high=0.003 unsaved`, and other lots: `@arm_hand+picked+rough-2+physics=rough-2`.
4. Before it is kept: the things that use the same functions, then all of `hand_and_arm`, against `docs/results.md`.

## Judging

A saved run is read by the benchmarks (`scripts/src/benchmarks`), each with its limits in a file beside it. `grip` for things that are taken: lifted, not pushed,
not slipping, the fingers' insides against it, set down in its place. `errand` for the arm: everything where it should be, nothing else moved, bumped or set down
hard. **Clean** means that no limit was passed.

Say always what a number means: who steered, which test, which faults, how many tries. One try can be luck.
