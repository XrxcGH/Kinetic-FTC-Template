# Tuning

Kinetic measures the drivetrain and the mechanisms, then writes what it found into this project. Comments in `RobotConstants.java` mark each value: MEASURE means measure it on your robot before you trust it, and TUNE means find it with a Kinetic tuner.

## Where each value lives

| Value | Lives in | Found with |
|---|---|---|
| Drive motor directions (`Drive.*_DIRECTION`) | `RobotConstants.java` | Drive Tuning, Directions test |
| Wheel diameter and gear ratio | `RobotConstants.java` | A tape measure and your parts list. Drive Tuning's push test checks them. |
| Ticks per revolution and pod resolution | `RobotConstants.java`, as `0` until you or Drive Tuning writes a number | See [Zero means derive](START_HERE.md#zero-means-derive) |
| Pod offsets, pod directions, OTOS scalars, hub IMU facing (`Localizer.*`) | `RobotConstants.java` | Drive Tuning |
| Track width, wheelbase, top wheel speed, strafe multiplier | `TeamCode/src/main/assets/kinetic/kinetic.project.json` | Drive Tuning |
| Follower gains, feedforward (kS, which the file calls `kStatic`, kV, and kA), and path limits | `kinetic.project.json` | Drive Tuning and the Auto Builder |
| Mechanism gains, setpoints, and limits (`Mechanisms.*`) | `RobotConstants.java` | The Mechanisms page |
| Camera position and pose fusion (`Vision.*`) | `RobotConstants.java` | The Vision page |

The tuners write only to `RobotConstants.java` and `kinetic.project.json`. The Mechanisms page can also make a new class file, for a new mechanism. All of them are plain text, so you see every change in Git.

## Drive Tuning

The Drive Tuning page measures the drivetrain step by step and writes each result into the project. For this template it has its own entry in the drive library list, **Kinetic starter template**. Kinetic offers it when the project folder holds `TeamCode/src/main/assets/kinetic/kinetic.template.json`, the file that tells Kinetic which constant each measurement belongs to. It runs the same tests, in the same order, as the Kinetic follower: see [Drive Tuning](https://github.com/XrxcGH/Kinetic-Dashboard/blob/main/docs/drive-tuning.md) for what each test does and how much floor it needs.

Before you start:

- The robot is deployed with this code, and INIT shows no errors in the Setup report.
- The battery is charged. Tests do not start below 12.0 V.
- You did the steps in [Before anything moves](START_HERE.md#before-anything-moves): the wheels turned the right way on blocks, and everybody practiced STOP.
- You have clear floor, a tape measure, and the Driver Hub in your hand. The Driver Station's stop always works.

A usual first session, in order:

1. **Directions.** Flip any `Drive.*_DIRECTION` that the test says is wrong. A mecanum or X-drive has four motors to check, and a tank drive has two or four.
2. **The localizer's own steps.** A Pinpoint, an OTOS, or dead wheels each have their steps (the pushes, spin for offsets, or OTOS calibration). They write the pod offsets, the scalars, and the ticks. Drive encoders have no pods to measure: check the hub IMU's facings, then push the robot a measured distance by hand. If the pose is off, measure `Drive.WHEEL_DIAMETER_IN` again. On a mecanum or X-drive, the strafe multiplier corrects the sideways distance.
3. **Ramps and the feedforward check.** They write the drive's kS, kV, and kA into `kinetic.project.json`. A tank drive does not use these three: it drives with speed divided by the top wheel speed, and it does not correct for a low battery. For a tank, step 4 is the one that matters.
4. **Top speed and feedback tuning.** They set the top wheel speed and the follower's gains.

Press **Apply** to write the results to your files, then build and deploy. A measured number replaces a `0` in a ticks field. From then on the INIT report shows it as typed, and it wins over the derived value.

After a hardware change (new wheels, a different motor, a moved pod), run the affected tests again. After changing `Setup.DRIVE_MOTOR` or `Setup.ODOMETRY_POD`, set a ticks field back to `0` to use the new derived number, or measure it again.

## Live tuning

Every tunable constant carries `@KineticTunable`, so Kinetic shows its label, units, and range, and refuses a value outside the range. On the Tunables page you can:

- **Try (live)**: change a value on the running robot.
- **Keep on robot**: keep the value across restarts, on the robot's own storage.
- **Write to code**: write the value into `RobotConstants.java`, with a preview of every change, so the next deploy has it.

Geometry, gearing, and limits (the fields marked as not changeable while an OpMode runs) are refused while an OpMode is running. Stop the OpMode first. See [Tunables](https://github.com/XrxcGH/Kinetic-Dashboard/blob/main/docs/tuning.md#tunables-page) for the page itself.

Keep these rules in `RobotConstants.java` so the writer can find each value: one field per line, a plain literal on the right, and no `final` on a tunable field.

Before an event, write the values you keep into the code and revert the rest. Values saved on the robot still apply in competition mode. See [Competition and match day](COMPETITION.md).

## Mechanisms

Each example mechanism (lift, arm, flywheel, turret, intake, and claw) is off until you set its `ENABLED` constant to true. Robot builds only the enabled ones, so an unused example never needs a configured device. Names are in [HARDWARE.md](HARDWARE.md).

For each mechanism you use:

1. Set `Mechanisms.<Name>.ENABLED` to true, and set its hardware constants (directions, limit switch, second motor). Check its device names in the configuration.
2. Measure its geometry (ticks per inch, ticks per degree, travel limits) and type it in. These are marked MEASURE.
3. Open the Mechanisms page in Kinetic. Work down its steps: Devices, Calibrate, Check, Tune, and Save. Calibrate sets the zero and the limits, Check confirms each motor and encoder, Tune finds the gains with the game piece loaded, and Save writes the gains into `RobotConstants.Mechanisms.<Name>`.
4. Run the mechanism checks from the Test Day page. [TEST_DAY.md](TEST_DAY.md) has a step for each.

Mechanism gains are in volts, with the motors in `RUN_WITHOUT_ENCODER`. The Mechanisms page needs the robot on blocks, or the mechanism free to move. Keep hands away from it, and have one person ready to press STOP. See [Mechanisms](https://github.com/XrxcGH/Kinetic-Dashboard/blob/main/docs/mechanisms.md) for each step.

### Homing: the lift and the arm move down at START

The hub forgets how high the lift is when the robot restarts. So the first time you press START, the lift and the arm move slowly down until they reach their bottom stops. That is zero. Keep hands away when you press START. TeleOp keeps the zero from the Auto, so they usually do not home twice.

They home again when the old zero may be wrong:

- The encoder count does not fit: the hub lost power, the robot was restarted, or the mechanism moved more than 2 in (lift) or 10 degrees (arm) between the Auto and TeleOp. A raised lift that slides down after the Auto homes again when TeleOp starts.
- The count shows a height or an angle that is impossible.
- The hub did not answer for longer than 0.1 seconds, and the count does not prove that the hub kept its power. The Driver Station then shows `Mechanism note`. A mechanism that stood still and shows the same count goes on without homing. After one single lost reading (the SDK waits a quarter of a second for it), a mechanism that moves goes on too, but only when its count is far enough from 0: a hub that started again shows a count near 0, wherever the mechanism is. "Near" is about 2.5 in for the example lift, 30 degrees for the arm, and 15 degrees for the turret, and more when `KG` is high, when `KV` is low, or when it moves faster than planned.

So **one lost reading near the bottom can make a healthy lift or arm home again, and it switches a turret off that moves near its zero** until its zero is set again. In our simulation of healthy moves with one lost reading of 0.25 seconds and loops of 20 ms, that was 1 of 9 lifts, 1 of 5 arms, and 1 of 8 turrets, half of them with their motors off during the reading. A wrong zero would be worse. When it happens often, repair the hub's cable.

When the hub starts again in a gap of 0.15 to 0.4 seconds, the code noticed it in every simulated run where the zero was off by more than 0.5 in or 5 degrees: at rest and in a move, with loops of 20, 50, and 100 ms. Two moments are harder: between INIT and START, and in the first loop after START. There, 1 to 6 of 100 lifts and 1 to 3 of 100 arms kept a wrong zero, up to 3 in and 41 degrees. A restart that takes less than 0.1 seconds can go unnoticed close to zero, because the count then looks almost right. The zero is then a little wrong. For the example lift, arm, and turret it can be off by up to:

| | At rest | In a fast move |
|---|---|---|
| Loops of 20 ms | 1 in, 7 degrees, and 8 degrees | 3 in, 16 degrees, and 25 degrees |
| Loops of 100 ms | 4 in, 25 degrees, and 30 degrees | 12 in, 80 degrees, and 75 degrees |

These are the largest errors in our simulation, rounded up. Nothing here was measured on a real hub, and we do not know how fast one starts again. Hold rehome for 1 second to be sure (for the turret: set its zero again, as below).

A pressed limit switch also corrects a wrong zero, but only when the mechanism really comes down to it. A switch that stays pressed while the mechanism moves up is broken or wired the other way around (`LIMIT_PRESSED_STATE`), and the mechanism is switched off.

**The turret** has no stop to look for. It must face forward at the first INIT after the robot starts: that is 0 degrees. INIT shows its angle. If the angle is wrong, turn the turret to face forward and hold `OPERATOR_REHOME` for 1 second during INIT. In the Auto, that button is always on gamepad 2, because gamepad 1 picks the auto. When the count does not fit any more, the turret stays off, because it would turn to wrong angles.

To set its zero again in TeleOp, the turret must face forward and stand still. Then hold `OPERATOR_TURRET_ZERO` (D-pad up) for 1 second. A new INIT with the turret facing forward does the same. The code cannot check the angle: **only press the button when the turret really faces forward.** A zero set at the wrong angle is worse than a turret that is off. In a match, nobody may touch the robot, so the button helps only when the turret already faces forward. After one lost reading that is often almost so, because only a turret within about 17 degrees of forward loses its zero that way. Outside a match, turn it by hand and let go first. Nothing happens after a short press, while the turret turns, or while the encoder gives no reading. When its encoder is dead, the code cannot see that somebody still turns it. The turret then waits for the next button that moves it.

With `HAS_LIMIT_SWITCH`, the switch ends the homing. Without it, homing ends when the mechanism stands still. Homing fails after `HOME_TIMEOUT_S`, or after 1 second when neither the encoder nor the switch answers. The motor then stays off, and the Driver Station shows `Mechanism problem` with the reason.

### When a mechanism switches itself off

A lift that cannot count its own height is dangerous: it pushes until something stops it. So the lift, the arm, the turret, and the flywheel watch their encoders. When the motor pushes and the encoder keeps standing still or counts the wrong way, the motor gets no power any more, and the Driver Station shows `Mechanism problem` with the reason. Check, in this order:

1. The encoder cable, at the motor and at the hub. For "counts the wrong way": the motor's two power wires may be swapped.
2. Whether the mechanism is jammed, or the goal is past its end stop.
3. The gains, as below.

**A healthy mechanism can be switched off too, when it is much slower or much heavier than its constants say.** The code works out from `KV`, `KG`, and `KS` how far a push should move the mechanism. When it moves much less, that looks like a dead encoder. In our simulation this happened to a lift three times slower than `KV` says. So after every change of a motor, gear, spool, or load, tune the gains again (Mechanisms page, Tune, with the game piece loaded). When the encoder cable is good and nothing is jammed, change this in `RobotConstants.Mechanisms.<Name>`:

| What you see | What to change |
|---|---|
| It moves slower than planned | Raise `KV`: the volts it needs for each inch (or degree) per second. Lower `MAX_VELOCITY` when the motor cannot reach it. |
| It sinks while it is held, or does not leave its bottom stop | Raise `KG` until it holds still with the game piece. The turret has no `KG`. |
| It starts late or stops before its goal | Raise `KS` to the volts that just overcome its friction. |

Then rehome or press INIT, and try a short move first.

It stays off until the next INIT, or until the operator holds rehome (`OPERATOR_REHOME`) for 1 second. The lift and the arm then home again, so they move down. The flywheel can spin again. The turret needs `OPERATOR_TURRET_ZERO` or a new INIT, with the turret facing forward.

A mechanism whose code throws an exception is switched off the same way. An exception anywhere else in the robot's code stops the whole robot.

A raised lift or arm that is switched off only has the motor brake. The brake slows it, but a heavy one can still come down by itself. Keep hands out from under it.

**When something holds a mechanism.** The code cannot tell a dead encoder from a lift that a person or a game piece holds: in both cases the motor pushes, and the count stands still. So it does what is safe for both:

1. It works out how far the push would have moved the mechanism, without the volts that only overcome friction (`KS`). At 3/4 of the way to the goal, or at 6% of the whole travel, it pauses. The motor then only holds the weight, and the Driver Station shows `Mechanism note`.
2. It tries again with a short, weak push after 0.5, 1, and 2 seconds, and when you press the button again, but not sooner than half a second after the last try. When the encoder follows the motor, the move goes on.
3. When three tries in a row failed, no matter whether the clock or a button started them, and the mechanism still wants a hard push (3 volts or more), it is switched off, and the Driver Station shows `Mechanism problem`. That is about 5 seconds after the encoder stopped. With a smaller push it stays paused, because friction alone can hold a healthy mechanism that long. A lift or an arm that just homed is different: until its encoder has counted once, 0.3 volts are enough to switch it off. It still rests on its stop, so that does no harm. An arm close to its highest point stays paused too, because without power it falls.
4. After three failed tries, the same button does not start another push. **Check the encoder cable first. Then rehome or press INIT again.** A goal farther away than the ones that failed gets three tries of its own, and so does the first goal in the other direction. A push that `KI` made harder gets one more.
5. All pushes together never go farther than three quarters of the whole travel (a third when a driver turns the turret with a stick) while the count reaches no new ground, whoever asks for them. A count that shakes, or that goes back and forth, does not start this again. A count that goes on in the direction of the push does, and so does a rehome or the next INIT.
6. A mechanism that sinks while it is paused gets more volts, up to 2.5 volts more than `KG` says, and for 8 seconds in all until the next goal.

The limits of this, measured with simulated mechanisms and the example constants:

- A lift or a turret whose encoder dies in the middle of its travel stops before its end stop. When the goal is close to the end stop, it can still roll into it, but it pushes there for a quarter of a second at most. Leave room between the soft limit and the end stop.
- **The watch sees a count that stands still. It cannot see every count that is wrong.** A false count that goes on in one direction, or that jumps at random, can look like an encoder that works. The table below has the times.
- An arm is harder, because past its highest point the weight pulls it down on the other side. With loops of 20 ms and a motor as fast as `KV` says, it stays on its side. With a motor 25% faster than `KV` says, with loops of 100 ms, or when the encoder dies just below the highest point, it can fall over. Tune `KV`, and keep loops short.
- A paused arm that may be close to its highest point does not try by itself. Look at the arm first. When something held it, press the button again: that gives a short push, at most three times. If its encoder died less than about 45 degrees below the highest point, the move and these pushes can still take it over the top.
- An arm that rests just past its highest point (125 to 130 degrees for the example arm) can ignore the next goal down, also when `KS` is right, and wait for that press, also in an auto. In our simulation that was 12 of 66 moves with 0.15 volts of friction. Do not put a goal there. An arm with more friction than `KS` says can pause there too, so set `KS` to its real friction.
- With loops of 250 ms, one loop is a whole try. A healthy lift or turret that something blocks for a moment can then stay where it is or be switched off: 3 of 80 lifts were switched off, and about 30 more moves stopped short. With more friction it is more. Hold rehome for 1 second (for the turret: set its zero again), and make your loops shorter.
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

**Press STOP when a mechanism moves past its goal.** A turret that a driver turns with a stick is only watched above 3 volts. With a dead encoder it reached its stop in about 1 of 10 simulated runs, and it pushed there for up to 0.4 seconds. The intake has no such watch. None of this was tried on a real robot. Test it on yours, with the mechanism low and hands away: unplug the encoder, and press the score button.

## Vision

Turn on `Vision.ENABLED`, pick `Vision.BACKEND`, and measure the camera's position on the robot (`Vision.CAMERA_*`). The Vision page has a camera pose helper.

To check it, run the **Vision check** OpMode where the camera sees two tags. With only one tag, the measured heading can be far off:

1. Measure where the robot stands on the field, and compare it with the `Vision pose` line. They should agree within an inch or two, and the heading within a few degrees.
2. Press A on gamepad 1. That sets the odometry pose, which starts at 0, to the vision pose.
3. Push the robot 2 ft by hand, with the tags still in view. The two poses should still agree.

In this OpMode a Limelight measures the heading from the tags too (MegaTag1). In matches it gets the heading from the odometry (MegaTag2), which is steadier.

Turn on `Vision.FUSION_ENABLED` only after the camera position is right. With it off, vision never moves the localizer. The Kinetic app shows the fused pose beside the odometry pose, so you can compare them first. When the odometry pose is already right after a full practice match, leave fusion off: each camera frame brings its own error, and a good odometry pose alone is then steadier. After each good frame, fusion writes the whole fused pose to the localizer.

With fusion on and a webcam, the first tag also corrects the heading. A Limelight takes the heading from the odometry, so it cannot correct it: the robot must start at the pose its auto says. A driver who started TeleOp without an Auto keeps the forward direction from START. After an Auto, forward follows the corrected field.

## A tuning loop that works

1. Change one thing.
2. Test it on the robot with a short run.
3. Keep the change or undo it.
4. Write what you keep to the code, then commit it.
