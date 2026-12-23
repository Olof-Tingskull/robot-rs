# CLAUDE.md

How we work in this repository. What it is for: `README.md`. How it hangs together: `docs/how-it-works.md`. What bites: `docs/lessons.md`. Read those three first.

## In short

We build a very good simulation of a kitchen and a robot, and let a language model learn to do things in it. The model works in a harness: it looks, tries, and writes small functions
that call each other. That library of functions is what the robot can do, and it is to be moved to a real robot one day. So there are three things to make better, and
every task is about one of them:

1. **The simulation**, so that what works here works for real.
2. **The library of functions** (and the instincts under it), so that the robot can do more, without the code growing as fast.
3. **The harness**, so that a model can understand what happened and do more by itself.

## Where it stands (2026-12-24; change this when it changes)

- The 44 things carried across the kitchen by the arm with the hand (`take -- hand_and_arm`: the functions steer, the chosen motors, every motor fault and the physics at the
  hardest level, one try each, the things' places known exactly): **9 of 44 clean**. With motors that were a little less wrong it was 11, and 27 before the motors had a
  dead zone and went a little wrong by chance.
- How each went: `docs/results.md`. The folder has a 45th scene, the rampage, which is not one of the things.
- Not working: the errand with the plates, the pot, and the rampage (no way is found).
- Next: `README.md`, "What comes next".

## The rules

- **The code grows slower than what the robot can do.** Before writing something new, look for what is there. No function, rule or number for one single thing where a
  general one would do; what a thing must have of its own goes in its recipe. After each new thing the robot can do: what can be taken out or joined?
- **Little code.** Short files, small functions, few words. No layer, option or fallback that nothing uses. A comment says why, not what.
- **Rust and TypeScript, no Python.** Many tries have to be fast.
- **`robot/` never reaches the simulation**, and `simulation/` knows nothing of the robot.
- **Only the hand moves a thing.** A force set on a thing is cheating.
- **Only the functions may change while a world lives.** Everything else is a new build.
- **Every number in a config file**, with a word on where it is from: `GUESS`, `SIM` (found by trying), or measured. (A few still stand at the top of `library/hand/grip.ts` and `motors.rs`, with the same words.)
- **The same run is the same every time.** Chance only from a numbered lot. No clock in the simulation.
- **Motors are bad, but nothing breaks.** Faults are what working motors do. The hardest level is what counts.
- **Settings and functions give no system a new version.** Only the system's own code does.

## The usual things

- Build: `cargo build --release --offline`. Test: `cargo test --release --offline` (a minute or more).
- See if a change helped: run the things it may touch, before and after, with the same lot: `target/release/take <folder or scene>@<robot+settings> unsaved`. Then all of `hand_and_arm`.
- One function: edit it in `functions/library` and run; no build is needed. The first line of the file says what it is for, and a new folder needs an `about.md`.
- What a function can reach is `functions/robot.d.ts`. Change that and `functions/src` together.
- The page has to be started again after a build. **Not while a conversation on it is at work**; `harness/web/page.html` alone is read afresh each time.
- At most six runs at a time: the computer runs hot. While runs are going, do not change `functions/`, `robot/config/`, `runner/scenes/` or the settings' files: each run reads them as it starts.

## Telling what came of it

- The big picture first, in plain words: what the hand and the thing did. No names from the code.
- **Never a bare number.** Who steered (the functions, or a model), which test, which motors and faults, how many tries of how many, and which things failed.
- Say what the simulation leaves out, and what was not tried.
- A change to how things work goes into `docs/` at once, a finding into `docs/lessons.md`. Keep them short: change what is there rather than adding.

## Leave alone

- This repository is public. No films, pictures or recordings from the home, and nothing private. `data/` stays out of git; `data/talks` are the conversations, not to be thrown away.
- The motors' and the drawing's sums are in the older project beside this one (`../robot/docs/build.md`, `../robot/sim/build`), with what was tried before. Nothing here needs it to run.
- Commit and push only when asked.
- Download nothing without asking, but do ask for an ordinary tool rather than build one.
