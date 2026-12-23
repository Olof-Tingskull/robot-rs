# The robots

There is one robot, which can be run whole or in part: **arm with hand**, **arm** (a ball for a hand, which holds what it touches), or **hand** (it floats, and goes
where it is told). A fourth, simpler and cheaper, is to come.

## The hand

A thumb and four fingers, pulled by strings (`robot/config/hand3.toml`). It is told how far a string is wound or how hard it pulls, and what angle a motor
holds. `robot/src/grip.rs` is an older grip in Rust alone, which the `robot_instinct` system runs.

## The arm on ropes

`runner/parts/kitchen/room.toml` is the owner's kitchen, measured in their film: about 3 cm right along the walls, 1 to 2 cm on the cupboards. The robot there is a box hanging in
eight crossing ropes, with an arm of seven joints and a ball for a hand, which holds what it touches. It is about getting about without
running into anything, not about fingers.

- `robot/src/arm/` is what it can work out by itself: how long each rope must be, where the arm can hang without tipping (`ropes.rs`), and a
  way for box and joints that touches nothing (`way.rs`). It is handed what stands in the room and knows nothing of the simulation.
- Its instincts (`runner/src/systems/instincts/arm.rs`) damp the swinging and wait until it hangs still.
- Its functions are in `functions/library/arm`: take, put, open, shut, go to.

The kitchen's own robot is `robot/config/arm_real.toml`: the same arm with the weights, sizes and motors of the robot that is drawn to be built. `robot/config/arm_hand.toml` is that arm with the hand of `hand3.toml` on it instead of the ball; `robot.go` then makes the arm carry the palm (`take -- hand_and_arm`). `arm.toml` is the first, light one.

`robot/config/arm_three.toml` is the same arm in three ropes, which swings: it leans as its weight will have it, and `robot/src/arm/calm.rs` works
out how to let ropes out and in so that a swing dies.

## The motors

`robot/config/builds.toml` has the versions of the arm's motors: strength at each speed, weight, price. `drawn` are those in the drawing, `picked` the same with a
cheaper one where the whole arm turns: the ones chosen. Why these: `docs/the-real-robot.md`. The hand and the winches keep theirs. How to run with others: `docs/running.md`.

## What is left out

Without a fault asked for the arm's senses are exact; ropes pass through things and are only kept clear of them by the planning; the ball holds
anything it touches, up to a limit; there is no water; the lamps in the ceiling are missing.
The motors' own rotors, how their heat goes away, and a voltage that drops. The fingertips' friction (1.2) is higher than real rubber's on something wet.
