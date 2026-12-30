# Limits of the mechanism checks

The code notices most encoder and hub faults, but not all. This page has the numbers behind [Homing](TUNING.md#homing-the-lift-and-the-arm-move-down-at-start) and [When a mechanism switches itself off](TUNING.md#when-a-mechanism-switches-itself-off). You do not need it to set up a robot.

All numbers come from simulated mechanisms with the example constants. **Nothing here was measured on a real hub or a real robot**, and we do not know how fast a real hub starts again.

## When the hub starts again

After a power loss the hub counts from 0 again, wherever the mechanism is. A count near 0 therefore proves nothing. "Near" is about 2.5 in for the example lift, 30 degrees for the arm, and 15 degrees for the turret, and more when `KG` is high, when `KV` is low, or when it moves faster than planned.

**A healthy mechanism homes again without need.** After one single lost reading (the SDK waits a quarter of a second for it), a mechanism that moves goes on only when its count is far enough from 0. A mechanism that stood still and shows the same count goes on too. In healthy moves with one lost reading of 0.25 seconds and loops of 20 ms, 1 of 9 lifts and 1 of 5 arms homed again, and 1 of 8 turrets was switched off, half of them with their motors off during the reading. When the lost reading comes right after START, before the first good one, the code cannot tell at all: 64 of 100 lifts and 87 of 100 arms homed again.

**A restart that is not noticed.** When the hub starts again in a gap of 0.15 to 0.4 seconds while the OpMode runs, the code noticed it in every simulated run where the zero was off by more than 0.5 in or 5 degrees: at rest and in a move, with loops of 20, 50, and 100 ms. These moments are harder:

| When the hub starts again | How many kept a wrong zero | How wrong |
|---|---|---|
| Between STOP and the next INIT | 2 of 100 lifts and 1 of 100 arms. A lift that rests in the lowest 15% of its travel, with its zero at count 0: 8 of 100. | up to 3.5 in and 37 degrees |
| Between INIT and START | 1 to 2 of 100 lifts and 1 of 100 arms | up to 1.5 in and 20 degrees |
| In the first loop after START | 1 of about 38,000 lifts and 13 of about 38,000 arms | up to about 40 degrees, and in rare cases a few inches |

Every further STOP and INIT keeps such a zero. Holding rehome repaired all of them.

A restart that takes less than 0.1 seconds can go unnoticed close to zero, because the count then looks almost right. The zero is then a little wrong. For the example lift, arm, and turret it can be off by up to:

| | At rest | In a fast move |
|---|---|---|
| Loops of 20 ms | 1 in, 7 degrees, and 8 degrees | 3 in, 16 degrees, and 25 degrees |
| Loops of 100 ms | 4 in, 25 degrees, and 30 degrees | 12 in, 80 degrees, and 75 degrees |

These are the largest errors in our simulation, rounded up.

## When an encoder fails

- A lift or a turret whose encoder dies in the middle of its travel stops before its end stop. When the goal is close to the end stop, it can still roll into it, but it pushes there for a quarter of a second at most. Leave room between the soft limit and the end stop.
- An arm is harder, because past its highest point the weight pulls it down on the other side. With loops of 20 ms and a motor as fast as `KV` says, it stays on its side. With a motor 25% faster than `KV` says, with loops of 100 ms, or when the encoder dies just below the highest point, it can fall over. Tune `KV`, and keep loops short.
- A paused arm that may be close to its highest point does not try by itself. Look at the arm first. When something held it, press the button again: that gives a short push, at most three times. If its encoder died less than about 45 degrees below the highest point, the move and these pushes can still take it over the top.
- An arm that rests just past its highest point (125 to 130 degrees for the example arm) can ignore the next goal down, also when `KS` is right, and wait for that press, also in an auto. In our simulation that was 12 of 66 moves with 0.15 volts of friction. Do not put a goal there. An arm with more friction than `KS` says can pause there too, so set `KS` to its real friction.
- With loops of 250 ms, one loop is a whole try. A healthy lift or turret that something blocks for a moment can then stay where it is or be switched off: 3 of 80 lifts were switched off, and about 30 more moves stopped short. With more friction it is more. Hold rehome for 1 second (for the turret: set its zero again), and make your loops shorter.
- With loops of 100 ms, a turret that something blocks for a moment while a driver turns it with a stick is switched off more often: 17 to 22 of 80 runs, in which one push in four was blocked for 0.3 to 1.5 seconds. With loops of 20 ms it was 3 to 5 of 80.
- A turret that a driver turns with a stick is only watched above 3 volts. With a dead encoder it reached its stop in about 1 of 10 simulated runs, and it pushed there for up to 0.4 seconds.
- With `KI` above 0 and more friction than `KP` times the tolerance (0.4 volts for the example lift, 0.08 volts for the arm, and 0.15 volts for the turret), a short move can stop a little before its goal. Raise `KP` or `KS` first.
- A mechanism that weighs over 2.5 volts more than `KG` says sinks when it is paused. One that weighs less than that, but more than `KG` says, sinks slowly after 8 seconds. Tune `KG` with the game piece.
- With a high `KV` (1 volt for each inch per second) and a `KG` that is twice too high, a lift can stop up to 2 in above a goal near its bottom stop, with a `Mechanism note`.
- An encoder that counts backward is noticed only until it counted the right way once.

This is how long the example lift pushed on its top stop when the encoder failed in the middle of a move, in 216 simulated runs of 30 seconds for each fault, with loops of 20, 50, and 100 ms, and with the button pressed again every 2 seconds in half of them. The last column says how many of the 216 arms fell over their highest point. We ran two different simulations, and their numbers differ a lot, so the table shows both ends. The longest times end with the run: in runs of 2 minutes, a lift with a count that jumps at random pushed for the whole 2 minutes.

| What the encoder does | The lift pushes on its stop: average, longest | Arms that fell over |
|---|---|---|
| It stands still | 0 s, 0.2 s | 20 to 34 |
| It drifts by 1 to 5 counts per second, up or down | 0 s, 0.7 s | 21 to 145 |
| It drifts up by 10, 25, or 50 counts per second | 0.3 to 3.3 s, 10.5 s | 87 to 216 |
| It drifts down by 10, 25, or 50 counts per second | 2.8 to 16 s, 28 s | 120 to 216 |
| It flips between two values, 1 to 300 counts apart (one broken signal wire does that) | 0 to 0.1 s, 3.4 s | 0 to 150 |
| It jumps at random by up to 5 counts in each loop | 8 to 10 s, 31 s (all the time) | 203 to 216 |
| It jumps at random by up to 30 counts in each loop | 12 to 16 s, 31 s (all the time) | 213 to 216 |
| It drops out for 0.1 to 1 second, again and again (a cable with a loose contact) | 0 to 0.3 s, 2 s | 0 to 82 |
| It loses 10% to 90% of its counts | 0.1 to 0.5 s, 2.3 s | 21 to 205 |

So an encoder that drifts, shakes, or loses counts is still dangerous: the watch only makes the push shorter. With a fast drift or random jumps, most arms fall over. Repair a cable with a loose contact at once.
