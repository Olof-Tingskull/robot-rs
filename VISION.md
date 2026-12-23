# Where this is going

**A kitchen robot at home, built in simulation first.** It hangs in ropes from the ceiling, with one arm and one hand, and does the ordinary things: fetches the milk, sets
the table, puts things away. When it does them in the simulation, with room to spare, it is built for real.

## The idea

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
- The functions, a list of calls for every thing, and the page with its chat (Claude or Gemini).
- The real robot reckoned through and drawn: forces, motors, prices.

## What comes next

1. Take the 44 things at the hardest level. The dead zone and the errors by chance are what costs most now.
2. **A camera that sees a little wrong**: until now the robot knows exactly where everything is. The greatest step left before reality.
3. Several tries a thing, each with its own errors, so that luck does not decide. Weight that sits askew, sizes a little off.
4. The errands with the whole robot: the cupboards, the plates, the pot.
5. A simpler, cheaper, lighter robot as a fourth hardware. The one drawn weighs about 40 kg.
6. **The first real thing: one finger, one motor and a string on a table.** It gives the first measured numbers in place of the guesses.
