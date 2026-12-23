# The real robot: the forces, the speeds and the motors

Worked out in December 2026 for the arm on eight ropes with the hand on it, four of the hand's servos in the forearm, and a 2 kg bottle to lift. Every number the sums
start from is in `the-real-robot.toml`, each with where it is from. How the sums go is said at the end.

**What was chosen:** the motors in the table below, but the RS00 where the whole arm turns (`picked` in `robot/config/builds.toml`, 1205 dollars for the arm's seven and not
1305). The winches and the hand keep theirs. The first thing to build is one finger, one servo and a string on a table.

**Nothing here is built or measured.** The sums say what the motors have to bear, and compare it with what their makers say they bear.

## What it adds up to

- **A 2 kg bottle of olive oil can be lifted**, also where it is slippery (friction 0.3): gripped round with nearly three times what it takes at the least,
  for as long as one likes; pinched between fingertips and thumb with a third to spare. That takes stronger servos and longer levers than first drawn.
- **Four of the hand's six servos go in the forearm**, their strings through sheaths past the wrist. The hand becomes a third lighter. The strings lose
  a sixth of their pull in the sheaths. In the upper arm they would lose two fifths, and up to three fifths at the worst bends.
- **The arm holds 1 kg in every posture** with at least 2.9 times the strength it needs, 2 kg with 2.3 times. Straight out level the shoulder gets too
  warm after about five minutes with 1 kg, just under two with 2 kg, and 50 seconds with 3 kg.
- **The wrist: not with the motors we had chosen, yes with the next size up.** The small ones hold 1 kg out level for about 15 seconds and 2 kg not at
  all. The larger ones hold 1 kg for as long as one likes, 2 kg for about 3 minutes, 3 kg for 20 seconds (the pot should hang straight down).
- **No cycloidal gear is worth it anywhere.** A larger motor of the same kind costs 15 to 65 dollars more, and has less play.
- **The tight spot is the shoulder, by heat and not by strength.** It has nearly twice the strength it needs with 3 kg, but its long-time figure is
  measured on an aluminium plate 35 by 35 cm, which it will not have.
- **The winches are right as they are**, but the motors have no brake: without a catch on each drum the box falls if the power goes.
- **All motors and servos: about 3,500 US dollars**, before freight, customs and VAT.

## The motors

Five of the seven joints had to have a larger motor. The turn got one too, for doors that stick: weight costs nothing there.

| joint | was | now | weighs | for ever, turning | at most |
|---|---|---|---|---|---|
| turn (whole arm about the upright line) | RS02 | **RS03** | 0.88 kg | 20 N·m | 60 N·m |
| shoulder | RS04 | RS04 | 1.42 kg | 40 N·m | 120 N·m |
| upper arm's twist | RS02 | **RS03** | 0.88 kg | 20 N·m | 60 N·m |
| elbow | RS06 | **RS03** | 0.88 kg | 20 N·m | 60 N·m |
| forearm's twist | RS05 | **RS00** | 0.31 kg | 5 N·m | 14 N·m |
| wrist, forwards and back | RS05 | **RS00** | 0.31 kg | 5 N·m | 14 N·m |
| wrist, to the sides | RS05 | **RS00** | 0.31 kg | 5 N·m | 14 N·m |
| eight winches | RS06 | RS06 | 0.62 kg each | 11 N·m | 36 N·m |

All are RobStride's: motor, gear and electronics in one. The arm under the box then weighs 7.1 kg with the hand (5.6 in the simulation now).

**A motor that holds still gets hotter than one that turns at the same load**: the maker says it draws 1.41 times as much. So "for ever" while
holding still is only 0.7 of the figure above: 28 N·m for the shoulder, 14 for the elbow, 3.5 for the wrist, 7.8 for a winch. Our robot
stands still a great deal, so all times below are counted that way.

## Each joint at its worst

The arm stretched out level (for the twists: the next part bent square out, level). The hand weighs 0.48 kg, the servos in the forearm 0.42 kg with
what belongs to them, 12 cm below the elbow. The thing is held 20 cm below the wrist. "Moving" is from still to the simulation's full speed in half a second.

Holding still / moving, in N·m:

| joint | empty | 1 kg | 2 kg | 3 kg | has at that speed |
|---|---|---|---|---|---|
| turn | 0 / 5 | 0 / 8 | 0 / 11 | 0 / 15 | 60 |
| shoulder | 24 / 28 | 33 / 41 | 43 / 53 | 53 / 66 | 120 |
| upper arm's twist | 6 / 7 | 12 / 14 | 17 / 20 | 22 / 27 | 60 |
| elbow | 6 / 7 | 12 / 13 | 17 / 20 | 22 / 26 | 60 |
| forearm's twist, both wrist joints | 0.7 / 0.8 | 2.7 / 2.9 | 4.6 / 5.1 | 6.6 / 7.2 | 14 |

How long it can be held still like that:

| joint | empty | 1 kg | 2 kg | 3 kg |
|---|---|---|---|---|
| turn | for ever | for ever | for ever | for ever |
| shoulder | for ever | about 5 min | 1 min 50 s | 49 s |
| upper arm's twist, elbow | for ever | for ever | about 3 min | 2 min 20 s |
| forearm's twist, both wrist joints | for ever | for ever | about 3 min | 21 s |

- **Speed is never the trouble.** The joints need 13 to 23 turns a minute; the motors do 200 to 315.
- **The old motors**: the elbow (RS06) would have borne 2 kg for 25 seconds, the upper arm's twist (RS02) 1 kg for 17 seconds and 2 kg not at all, the
  wrist (RS05) 1 kg for 16 seconds and 2 kg not at all.
- **The pot by its handle**, 20 cm from the hand to the pot's middle: 5.9 N·m across the wrist. The new wrist bears that for about 40 seconds;
  the old one could not hold it still at all.
- **A door that sticks**, pulled with 30 N with the arm stretched out: 30 N·m at the turn, 16 at the elbow, 6 at the wrist. This is why the turn
  has a larger motor: the old one gave 17 at the most.

## The errands gone through again

The saved errands from the simulation (mug, milk, plates, pot, table, the whole evening; the arm steered by its own functions, senses exact, nothing
wrong, one run each) were gone through picture by picture: how did every part move, and what must each joint have carried with the new weights?
Nothing was simulated anew; the movements are the simulation's, with its longer forearm, the loads those of the shorter one. As a check, with the old weights the sums give the shoulder 48 N·m at most in the pot errand and a mean of 44; the
simulation had measured 53, and 43 over its worst ten seconds.

| joint | most | mean, as heating counts | for ever |
|---|---|---|---|
| shoulder, the pot | 49 N·m | **46** | 40 |
| shoulder, all the other errands | under 36 | 24 to 27 | 40 |
| elbow, the pot | 13 | 11 | 20 |
| upper arm's twist | 6 | 3 | 20 |
| forearm's twist and wrist | 3.3 | 1.4 | 5 |
| turn | 4 | 1 | 20 |

- **Only the shoulder is over its long-time figure, and only with the pot.** One pot errand uses about a sixth of the time it may be
  overloaded; several in a row without a rest would stop it.
- **If everything it carried in these errands weighed 2 kg**, nothing fails; the wrist's sideways joint comes closest, with the plates, which are held
  out from the hand (9 N·m, two thirds of the time it bears). At 3 kg each it fails there: 13 N·m of 14, and too hot.
- **But the figure of 40 is for a cooling plate 35 by 35 cm** (35 N·m on one 22 by 20). Our shoulder will have far less than that. How much less it
  then bears is not known. So: the shoulder's bracket of aluminium and as large as it can be, a small fan on it, the motor's own thermometer read all
  the time, and the arm never left to wait stretched out. Hanging straight down costs nothing.
- **All motors must sit on aluminium, not on printed plastic**, for the same reason.

What it leaves out: the forces from doors and drawers, friction, play, and the motors' own turning parts.

## The winches

Drum 60 mm across. The same errands, with the new weights:

- The ropes pull 51 to 162 N on average, each in its place, and at most 318 N (the simulation allows 250 and shares it out a little otherwise).
- That is 10 N·m at the drum. The motor has 36 at full speed (0.6 m/s, 191 turns a minute): 3.6 times as much. In the errands no rope went
  faster than 0.32 m/s.
- The heating mean is at most 6.5 of 11 N·m. No winch gets too hot, even if it never rests on its catch.
- **The catch.** A steel ratchet wheel on the drum and a steel pawl that a spring pushes in and an electromagnet pulls out, so that it catches when
  the power goes. About 230 N on a tooth at rest; count on 700 N when it catches a turning drum (a guess: three times). The rope has to be drawn in a
  little before the pawl can be pulled out. A ready-made spring brake would do the same but weighs 1.5 to 1.9 kg and costs about 205 pounds each before VAT.
- **The rope.** One shop says 1.5 mm Dyneema breaks at 2250 N; a knot takes about half. That is only 3.5 times the hardest pull, with 37 kg
  hanging over people's heads. Take 2 mm, and splice it instead of knotting it.

## Why no cycloidal gear

- A gear helps where a motor is weak but has speed to spare. Ours all have: the elbow uses a twelfth of its speed.
- But the next motor size already does it, ready made: the elbow costs 15 dollars more, the wrist's motors 15 each.
- A cycloidal gear printed at home was measured by its builder at 1.7 N·m with 55 % of the force getting through. Our shoulder needs 53 N·m with the pot.
  (Better ones exist; none that we found was shown to bear that in ordinary printed plastic.)
- It also adds play just where the hand has to be still.
- If the shoulder turns out too hot, a toothed belt that gears it down two or three times is the next step, and the only place where any gear pays.

## The hand

**What it must do** (the owner, 2026-12-23): lift a bottle of olive oil, 2 kg, with a friction of 0.3 between finger and glass. Pressed from two sides that
is 33 N a side at the least; with half as much again to spare, **49 N a side**, held for as long as carrying takes.

### Is 0.3 right?

| rubber against | friction | measured by |
|---|---|---|
| dry glass | 1.9 after 2 seconds, 3 after 10 minutes | a tyre researcher, a rubber block (read off his curve) |
| wet glass | 0.3 to 0.45 after 2 seconds, 0.6 after 10, 1.2 after 10 minutes | the same |
| dry steel | 0.9 to 2.0 | a glove maker's patent, nitrile rubber |
| steel with water | 0.7 to 1.8 | the same |
| steel with oil, smooth rubber | **0.06** | the same |
| steel with oil, crinkled rubber | 0.13 | the same |
| steel with oil, ridges and pits | 0.26 | the same |

- **0.3 is right for wet glass just taken hold of.** After ten seconds of holding it is twice that. The simulation's 0.8 is right for dry or clean things, on the careful side.
- **For an oily bottle 0.3 is too kind unless the finger pads have a pattern.** With smooth pads 2 kg would take 160 N a side: no hand here does that. In a
  Japanese test of soft fingertips the smooth ones could not grip with oil at all, and those with slits across the slipping, 1.5 to 2 mm apart, could.
- So: soft rubber pads **with slits**, and wipe the bottle. We found no measurement of our own case, silicone on glass with olive oil; it is easy to make.

### Where the servos sit

Two stay in the palm (the thumb round the palm, the fingers' spread). The four that pull hard move. The braided string in a Teflon-lined sheath loses by
how much it is bent, not by how long it is; the friction in there, 0.075, was measured by others on the same kind of string and lining.

| the four servos in | the palm | **the forearm** | the upper arm |
|---|---|---|---|
| the hand weighs | 0.75 kg | **0.48 kg** | 0.48 kg |
| shoulder, straight out, empty / 2 kg | 23.6 / 43.3 N·m | **23.6 / 43.2** | 22.2 / 41.8 |
| elbow | 7.0 / 17.6 | **6.3 / 16.9** | 5.8 / 16.4 |
| wrist | 1.0 / 5.0 | **0.7 / 4.6** | 0.7 / 4.6 |
| of the pull, arrives after the sheath: at work / worst bends | all | **0.84 / 0.74** | 0.59 / 0.38 |

- **The forearm is right, but for room in the hand and for the wrist, not for the shoulder**: what the hand loses comes back as spools, plate and sheaths a little
  higher up (0.12 kg, a guess). The shoulder feels no difference.
- **The upper arm would spare the shoulder only 1.4 N·m of 43**, and its strings must pass the elbow (150 degrees) and the forearm's twist, which may
  turn a whole turn each way and winds the sheaths round itself.

### How the strings are driven

**Found since (24 December): the sheaths past the wrist bend more than counted here.** About 0.76 of the pull arrives with the wrist at rest and 0.68 at worst while
closing, where the sums below have 0.84 and 0.74, so the grip figures are about a tenth too high until the numbers are put right.

The servos first proposed for the forearm (two strong, two weak, short levers) hold a 2 kg bottle pinched for only a short while: 1.7 kg for long, with nothing to
spare. **What to build instead:** four of the strong one, Feetech STS3250, all alike, and longer levers.

| string | levers at the joints | on the way | spool, radius | string travels | servo turns |
|---|---|---|---|---|---|
| the four fingers' first joints | 9 mm | a running block in the palm halves the pull in the sheath | 6 mm | 28 mm | 270 degrees |
| the fingers' outer joints | 7 and 5 mm | the same | 10 mm | 38 mm | 217 degrees |
| the thumb in and out | a pulley of 16 mm radius | straight | 5 mm | 28 mm | 320 degrees |
| the thumb's bending | 8 and 6 mm | straight | 5 mm | 22 mm | 252 degrees |

What that gives, the fingers a little bent, the bottle 75 mm thick:

| | as first proposed | **to build** |
|---|---|---|
| four fingertips together: for long / for seconds | 29 / 41 N | **47 / 70 N** |
| each fingertip | 7 / 10 N | **12 / 17 N** |
| the thumb's tip | 27 / 39 N | **44 / 65 N** |
| pinch, friction 0.3: carries at the very most | 1.7 / 2.4 kg | **2.7 / 4.0 kg** |
| pinch, friction 0.8 | 4.4 / 6.3 kg | **7.2 / 10.7 kg** |
| round a bottle: all presses added up | 115 / 168 N | **184 / 275 N** |
| round a bottle, friction 0.3 | 3.5 / 5.1 kg | **5.6 / 8.4 kg** |
| round a bottle, friction 0.8 | 9.3 / 13.7 kg | **15 / 22 kg** |

The kilograms have no margin in them. Above about 3 kg it is the arm that says stop, not the hand.

- **"About 6 kilos, thumb and fingers"**, as we once reckoned: yes for seconds (about 7 and 6.5 kilos), and about 4.5 for as long as one likes.
- **2 kg pinched at 0.3**: the servos can hold it for ever with 1.35 times to spare; with 1.5 times to spare they stand at 96 to 111 % of
  what they bear for ever.
- **2 kg gripped round**, the way one takes a bottle: only a little over half of what they bear for ever, with 1.5 times to spare. **So a heavy bottle is to be
  gripped round, not pinched.** By where in the palm it lies the presses add up to 117 to 203 N; 98 are needed.
- **While closing the friction in the sheaths works against us, while holding it does not.** Closing on 49 N takes 2.6 to 3.0 N·m of the servo's 4.9 (up to 3.3 with the
  wrist fully bent). Once closed the servo should ease off to what it needs without losses, 1.5 to 1.7 N·m; the string does not run back.
  The table's "for long" counts it so. If the losses had to be fought all the time, only 0.6 of it would be left.
- **Closing takes 0.5 to 0.7 seconds with nothing in the way, 0.5 to 0.9 until it presses 49 N** (the simulated hand 0.2 to 0.4). The thumb is the slowest.
- **The strings give**: 3 to 7 mm at that press, string and sheath together, which the servo has to take up. So the servo's angle does not tell exactly
  where the finger is; the finger joints need their own angle sensors.
- **The grips we have** ask far less: in 43 saved clean grips in the simulation (friction 0.8, things up to 1.2 kg) at most 64, 46 and 63 N on the strings, and 1.0 N·m at the
  thumb's root. The new drive gives 513, 304 and 304 N, and 4.9 N·m, for long.
- The string: 1.5 mm Dyneema, up to 450 N while closing, a fifth of what it breaks at, two fifths with a knot. The sheath: a bicycle's brake housing
  with a Teflon lining, no bend tighter than 40 mm, its ends in metal cups that bear 800 N.

### Other ways, for the hardest string (the thumb in and out, 49 N)

| motor | weighs | costs | of its most, to close | of "for ever", to hold | closed and pressing in |
|---|---|---|---|---|---|
| ST3215 | 69 g | 22 | 92 % | 162 % | 1.7 s |
| **STS3250** | 74 g | 110 | 55 % | 101 % | 0.9 s |
| two STS3250 | 149 g | 220 | 28 % | 50 % | 0.9 s |
| STS3095 | 194 g | 139 | 29 % | 72 % | 2.2 s |
| RobStride RS05 | 191 g | 110 | 49 % | 140 % | 0.1 s |
| RobStride RS00 | 310 g | 125 | 19 % | 45 % | 0.2 s |

- **If the servos turn out too hot**, the way out is an RS00, the wrist's own motor, for the thumb and for the fingers' first joints: 15 dollars more each,
  0.47 kg more in the forearm, 2.7 N·m more at the shoulder.
- **A drive that holds by itself without current is not worth it.** A screw takes about 11 seconds to close. A worm wastes about half, and then the servo is too weak
  to close hard. A pawl as on the winches can only be let go by squeezing harder first, which an egg does not survive.
- **When the power goes the elastic cords open the hand and it drops what it holds.** Nothing here prevents that.

## What it costs

US dollars, before freight, customs and VAT. Prices as shops showed them in December 2026; they differ a good deal between shops.

| | each | together |
|---|---|---|
| shoulder, RS04 | 255 | 255 |
| turn, upper arm's twist, elbow, RS03 | 225 | 675 |
| forearm's twist, wrist, RS00 | 125 | 375 |
| winches, 8 RS06 | 210 | 1,680 |
| hand, 4 STS3250 and 2 ST3215 | 110 and 22 | 484 |
| **all** | | **3,469** |

Not in it: the catches, power supply, computer, cables, bearings, aluminium, plastic.

## How they are fastened

From the makers' drawings, in mm. Screws may not go deeper than the thread. "Face" is the side that turns.

| motor | size | on the face that turns | on the house |
|---|---|---|---|
| RS04 | 120 across, 39 long, then a cap 94 across, 13.2 long | 9 M5, 6.5 deep, on a circle of 36, and 3 pins of 6 | 10 M4 on 106, 5 deep in front, 6 behind |
| RS03 | 106 across its ears, 39.5 long, then a cap 79.5 across; 54.1 in all, and a collar of 70 standing out 2.5 | 6 M4, 6 deep, on 30.36, and 3 holes for pins of 4 | 8 M4, 8 deep, on 98 |
| RS06 | 88 across its ears, 33 long, then a cap 70 across; 49 in all, and a collar of 52 standing out 1.5 | 6 M4, 6 deep, on 24, and 3 holes for pins of 4 | 8 M3, 8.5 deep, on 82 |
| RS00 | 57 across, 51 long | 6 M3, 5 deep, on 24.46, and 3 holes for pins of 3 | 6 M3 on 50 in front; 4 M3, 4 deep, on 38 behind |

## What is still a guess

- **How much worse the motors bear heat without the maker's plate.** The most important one. Measure it: hold a known weight still and watch the motor's own
  thermometer.
- **That holding still costs 1.41 times as much.** It is the maker's own rule of thumb, but the manual we read shows no table measured that way.
- What the brackets, tubes, palm, fingers, spools and sheaths weigh (2.5 kg of the arm's 7.1), and the box's 30 kg.
  The forks and blocks are now being drawn in aluminium and may weigh more than counted here: each 100 g too much at the elbow costs the shoulder
  0.5 N·m, at the wrist 0.8.
- **How long the hand's servos really bear their "for ever" standing still.** The makers say one number and not for how long, nor how it was measured; the sister servo
  lets go at 70 degrees, and after 2 seconds over 80 % of its most. The most important one for the hand. Measure it on one servo before buying four.
- That the string stays tight when the servo eases off, also while the wrist moves; that three tenths are lost in the hand's own pins and pulleys; how much a
  sheath gives.
- The bottle in the palm is a flat drawing: four fingers alike, sharing alike, the bottle 75 mm.
- How much pull the ropes lose at the pulley.
- The jolt when a catch takes hold, and how much a knot takes from a rope.
- How hard a door sticks.
- The hand's weight and where its middle lies (15 cm below the wrist): the wrist's answer hangs on it.
- **Prices**: they came from shop pages and searches and were not all seen on the shop's own page (RS04, RS02, RS03 and RS06 least surely). None was
  asked for as an offer.
- ST3215 weighs 55 or 69 g depending on who one asks, and the RS04 may bear 60 N·m for 2 minutes or for 10: its table and its curve disagree. The
  table, the sterner one, is used.

## Where the figures come from

- The motors' strength, speed, how long they bear an overload, weights and drawings: the makers' manuals as copied by a shop:
  [RS00](https://wiki.aifitlab.com/robstride-docs/robstride-00-instruction-manual),
  [RS02](https://wiki.aifitlab.com/robstride-docs/robstride-02-instruction-manual),
  [RS03](https://wiki.aifitlab.com/robstride-docs/robstride-03-instruction-manual),
  [RS04](https://wiki.aifitlab.com/robstride-docs/robstride-04-instruction-manual),
  [RS05](https://wiki.aifitlab.com/robstride-docs/robstride-05-instruction-manual),
  [RS06](https://wiki.aifitlab.com/robstride-docs/robstride-06-instruction-manual). The maker's own files, with 3D models, are at
  [RobStride's page](https://github.com/RobStride/Product_Information); they were not opened, and there are newer editions there.
- Prices: [RS00](https://www.seeedstudio.com/Robostride-00-Actuator-p-6664.html), [RS03](https://aifitlab.com/collections/robstride-motor/products/robstride-03-motor),
  [RS04](https://robstride.com/), [RS06](https://www.seeedstudio.com/Robostride-06-Actuator-p-6668.html).
- The hand's servos: [ST3215](https://www.waveshare.com/product/accessories/motors-servos/st3215-servo.htm),
  [STS3250](https://aifitlab.com/collections/servo-motor/products/feetech-sts3250-servo-motor), and
  [its weight and speed](https://actuatorlist.com/actuators/feetech-sts3250).
- The strings' friction in a Teflon-lined sheath: [a test with braided Dyneema](http://www.cs.cmu.edu/~cga/c/0273.pdf); a hand with its motors 1 m away, 33 N at a
  fingertip with a short sheath and 25 with a long one: [MM-Hand](https://arxiv.org/abs/2604.17245). How much the string gives:
  [AmSteel](https://www.westmarine.com/samson-rope-amsteel-dyneema-as-78-single-braid-sold-by-the-foot-P014895700.html), a thicker rope.
- Rubber's friction: [on glass](https://www.nature.com/articles/srep27951),
  [on steel, dry, wet and with oil](https://patents.google.com/patent/US20140115750A1/en), [fingertips with slits](https://zkks.w3.kanazawa-u.ac.jp/papers/RAL_IROS2017m.pdf).
- The servo's own safety stops: [ST3215's sister](https://core-electronics.com.au/attachments/uploads/sts3215-smart-servo-datasheet-translated.pdf); STS3095:
  [one shop](https://openelab.io/products/feetech-st3095-c002-serial-servo).
- The brake: [Kendrion](https://www.kendrion.com/en/productfinder/group/product/brakes/bfk457-08-1),
  [a price](https://uk.rs-online.com/web/p/electromagnetic-brakes/1946347). The rope:
  [one shop](https://ibspot.com/products/kanirope-dyneema-rope-pro-1-5-mm-100-m-black-12-fold-braided-sk78-stretched-coated).
- The printed cycloidal gear: [its builder's measurement](https://www.hackster.io/sci123/3d-printed-cycloidal-gear-box-4276f7).

## Versions of the arm's motors (2026-12-23, night; simulated, nothing built)

The owner after the table below: **the dear motors stay** (winches RS06, shoulder, elbow, wrist, fingers); saving is only for what turns along the arm. So the
winches' row below is not followed.

16 things carried across the kitchen (those that went clean before) and 4 errands, one try each, functions steer. "Faults": everything wrong at once, each half as
bad as by itself (now called `normal`), first lot (second lot in brackets where run).

| version | turn, shoulder, upper twist, elbow, forearm twist | whole robot, USD | weight | clean, nothing wrong | clean, faults |
|---|---|---|---|---|---|
| drawn | RS03, RS04, RS03, RS03, RS00 | 3,470 | - | 20 of 20 | 10 of 20 (11) |
| **picked** | **RS00**, RS04, RS03, RS03, RS00 | 3,370 | -0.6 kg | 20 of 20 | 11 of 20 (12) |
| lean | RS02, RS04, RS02, RS03, RS05 | 3,325 | -1.1 kg | 20 of 20 | 13 of 20 |
| leanest | RS00, RS04, RS00, RS03, RS05 | 3,255 | -1.3 kg | 20 of 20 | 12 of 20 |
| geared 3:1 in shoulder and elbow | RS02, RS03, RS02, RS00, RS05 | 3,275 | -1.6 kg | 18 of 20 | 11 of 20 |

- **These counts are from before the arm put itself right**; the picked motors with a fresh lot of the normal faults then: 26 of 28 things
  and the errands mug, milk and table clean; with the plates the hand ran into something.
- 10 to 13 of 20 is no difference between versions: one try each, and the same things fail in all.
- **Heat** (mean over a whole run, against what the motor bears for ever): the turn has much to spare, 33 % with the smallest motor (90 % with faults). The upper
  arm's twist has not: 59 % as drawn, 197 % with the RS02 and 236 % with the RS00 (a can lying on its side). The RS02 bears that for about a minute. The forearm's
  twist reaches 120 % with the RS05, to save 15 dollars. The drawn shoulder motor reaches 101 % (the mug).
- **Speed**: the joints are asked for at most 140 degrees a second (23 turns a minute), the motors turn 200 to 480. A 3:1 gear leaves 67 to 105: fast enough. It
  saves about 50 dollars and 0.5 kg against the lean one, and adds play, which is the worst fault. Belt's price, weight and loss are guesses. Not worth it.
- **Each fault alone**, drawn motors, 10 runs each (8 things, mug, plates), clean: uneven turning 10, ropes 1 mm wrong 8, angles 0.2 degrees wrong 7, 20 % weaker
  motors 6, orders 10 ms late 4, friction 3, play of 0.2 degrees 3.

## Where money and weight can be saved (2026-12-23, evening)

The owner's conditions: things over 1 kg are carried for a short while and hanging nearly straight down, only the elbow lifting the forearm to set them on the
table; the finger servos need not hold for ever; nothing may get too slow; the eight winches are one kind, the four strong finger servos one kind. Calculated,
nothing measured. The loads are the arm's own sums with the upper arm hanging (or 20 degrees out) and the forearm up to level, the hand hanging down.

| group | drawn | proposed | why |
|---|---|---|---|
| 8 winches | RS06, 210 each | **RS00, 125 each, on a 40 mm drum** in place of 60 | the hardest pull, 318 N, is then 6.4 N·m of 14; the heating mean 4.3 of 5; 0.4 m/s with load (the errands used 0.32, the simulation allows 0.6) |
| shoulder | RS04, 255 | the same | 2 kg set on the table: 12 to 20 N·m, for ever; stretched out 43, under two minutes. An RS03 saves 30 and bears that 9 seconds |
| elbow | RS03, 225 | the same | 2 kg with the forearm level: 12 N·m, for ever. An RS06 saves 15 and bears it about 3 minutes |
| turn on the box | RS03, 225 | RS02, 160 | 4 N·m in the errands; the price is less to spare for a door that sticks (17 at most) |
| upper arm's twist | RS03, 225 | RS02, 160 | nothing with the forearm hanging or lifted in its own plane; 12 N·m for 1 kg held out sideways, for seconds only |
| forearm's twist, two in the wrist | RS00, 125 each | the same | the smaller RS05 saves 15 each and bears 1 kg with the hand level 16 seconds |
| 4 finger servos | STS3250, 110 each | the same, or two ST3215 side by side (44) | two small ones: 5.9 N·m at most against 4.9, but 45 turns a minute against 75, and 0.25 kg more in the forearm |
| 2 in the palm | ST3215, 22 each | the same | |
| **all** | **about 3,470** | **about 2,660** (2,400 with the small ones in pairs) | US dollars before freight, customs and VAT |

- The winches are where the money is: 680 of the 810, and 2.5 kg less in the box (a lighter box is tipped more easily by the arm).
- The finger strings need 217 to 320 degrees of their servo, less than one turn: no gearbox. Held to 180 degrees the spools would have to be up to 1.8 times
  larger, and the thumb would press 37 N for seconds and not 65: under the 6 kilos asked for.

## How the sums go

The program that did them stays behind: it read saved runs of an older kind. What each joint of the arm bears in a run is now said by the run itself (`motors` in `about.json`). To do the
rest again:

- **A joint at its worst**: the arm level. Holding = 9.81 x the sum of (weight x distance from the joint) for all that hangs outside it. Moving = that + the sum of (weight x distance squared) x the
  joint's full speed / 0.5 s. A motor lies at the joint it drives. For the turn, whose line is upright, holding is nothing.
- **How long a motor bears it**: read off `lasts`, between two points along a straight line in the logarithm of the time. Holding still counts 1.41 times the load.
- **Heat over a run**: the root of the mean of the squared load, holding still counted 1.41 times, against `rated`.
- **A string**: of its pull arrives e^(-0.075 x all the bends, in radians) x 0.7. Its pull at the hand = the servo's N·m x the number of servos x (2 with a running block) / the spool's radius,
  less 10 N for the elastic. For seconds: 0.8 of the servo's most, with the losses. For long: `rated`, without them, since holding does not fight the friction.
- **What it travels**: the sum of (lever x the joint's angle), twice that with a running block.
- **A pinch**: pressing P with the tips asks P x the distance from each joint to the line of the press (`finger_m`, `thumb_m`). It carries 2 x friction x P / 9.81 kg.
- **A box in ropes**: each rope in turn takes what it can of what is left of the weight and the tipping, over and over, never under 5 N: `robot/src/arm/ropes.rs`.
