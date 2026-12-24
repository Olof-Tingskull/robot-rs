# What we found out, and what bites

## Trying things

- **One change at a time.** Two at once made good motors look bad.
- **Shuffle before believing.** Every errand was clean as set, and up to half failed when things stood 1.5 cm elsewhere. Each failure was a real fault.
- **A change that helps the arm can cost the hand alone.** Run both.
- **Read a run before looking at it**: `scripts -- tell`. And measure the box and the hand side by side before turning any number.
- **The force of a blow says little**, how fast a thing was going when it met something says much.

## The sums

- **Things creep in the fingers when the steps are long**: at 1 ms two to three times as far as at half of that. It was the sums, not the hand.
- **What lies exactly in another's middle is a special case**: an egg fell straight through the round table. There is a test for it.

## The hand

- **A string wound in is not a string that pulls.** `robot.wind` goes to a place, `robot.pull` pulls as hard as asked.
- **After a long carry the hand is turned about**: what a function remembers of directions has to turn with it.
- **A bump is no grip**: the thumb knocks an egg, feels enough for a moment, and lifts without it.
- **Pressing harder on the way does not help**: small round things are squeezed out.
- **The simulated fingers are stickier than real ones** (1.2; rubber on wet glass about 0.3 to 0.45).

## The arm on ropes

- **Whether the ropes can hold the box level** decides where the arm can work, more than its reach. Ropes only pull: too light a box is tipped by its own arm.
- **The hand sways because the box does.** Stiffer motors made it worse; winches that brake the box's own movement made it better.
- **Sharp starts set the box swinging**, and in three ropes a pendulum is not stopped by pulling harder but by letting rope out and in.
- **Plan from where the hand is**, not from where it was sent.
- **While it holds a door the arm is tied to it**, and has to go on from the posture it has.
- **An errand that goes well only once in a while**: the plates and the evening hang on a narrow way past an open cupboard door. Change
  the robot, and their calls may have to be found again.
- **A flowing motion is flung, not sent piece by piece** (`functions/library/take/rough.ts`): the arm goes through a few postures in one curve, and the next piece begins
  in the speed the arm already has. What made the rampage jerk was that every piece ended at rest and waited for the arm to hang still.
- **Do not grip what can be hooked or pushed.** The table goes over with the hand as a hook under its edge, pressed a few centimetres in towards it; the fridge opens with
  straight fingers behind the handle, the hand turning round with the door (if it lags, the fingers wedge between handle and door).
- **A chair held by its back slips if the swing is hard**: what breaks the grip is turning it and changing direction, not the speed. A long, even swing throws it further.

## Motors that are a little wrong

- **Orders that come late make it shake**, since braking that comes late pushes. It is the braking of the turning that does it.
- **Play and friction were the worst of the steady faults.** The arm holds its joints like springs and does not add up what is left over.
- **Nothing feels its way to a drawer's handle yet**: the hand has to be within 5 mm.
- **An instinct must not wait for an exactness it cannot see.**

## The page

- **A scene that is changed no longer fits its old films.**
- **Look at it over a slow line** and on a phone, not only on the computer it runs on.
