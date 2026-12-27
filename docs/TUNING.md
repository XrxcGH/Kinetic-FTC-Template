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
- The hub did not answer for a while, and the count is not the same as before. The Driver Station then shows `Mechanism note`. A lift that did not move, and whose hub kept its power, goes on without homing.

A restart of the hub close to zero can go unnoticed, because the count then looks almost right. With a loop of 20 ms, the error can be up to 1 in (lift), 6 degrees (arm), or 7 degrees (turret). With a slow loop of 100 ms it can be up to 3 in, 21 degrees, or 27 degrees. Hold rehome for 1 second to be sure (for the turret: a new INIT, facing forward).

A pressed limit switch also corrects a wrong zero, but only when the mechanism really comes down to it. A switch that stays pressed while the mechanism moves up is broken or wired the other way around (`LIMIT_PRESSED_STATE`), and the mechanism is switched off.

**The turret** has no stop to look for. It must face forward at the first INIT after the robot starts: that is 0 degrees. INIT shows its angle. If the angle is wrong, turn the turret to face forward and hold `OPERATOR_REHOME` for 1 second during INIT. In the Auto, that button is always on gamepad 2, because gamepad 1 picks the auto. When the count does not fit any more, the turret stays off, and the Driver Station tells you to turn it forward and press INIT again.

With `HAS_LIMIT_SWITCH`, the switch ends the homing. Without it, homing ends when the mechanism stands still. Homing fails after `HOME_TIMEOUT_S`, or after 1 second when neither the encoder nor the switch answers. The motor then stays off, and the Driver Station shows `Mechanism problem` with the reason.

### When a mechanism switches itself off

A lift that cannot count its own height is dangerous: it pushes until something stops it. So the lift, the arm, the turret, and the flywheel watch their encoders. When the motor pushes and the encoder stands still or counts the wrong way, the motor gets no power any more, and the Driver Station shows `Mechanism problem` with the reason. Check, in this order:

1. The encoder cable, at the motor and at the hub. For "counts the wrong way": the motor's two power wires may be swapped.
2. Whether the mechanism is jammed, or the goal is past its end stop.
3. The gains. A lift much heavier than `KG` says cannot leave its bottom stop.

It stays off until the next INIT, or until the operator holds rehome (`OPERATOR_REHOME`) for 1 second. The lift and the arm then home again, so they move down. The flywheel can spin again. The turret needs a new INIT, with the turret facing forward.

A mechanism whose code throws an exception is switched off the same way. An exception anywhere else in the robot's code stops the whole robot.

A raised lift or arm that is switched off only has the motor brake. The brake slows it, but a heavy one can still come down by itself. Keep hands out from under it.

The watch has limits. Once the encoder has counted, a push of less than 2 volts more than before does not switch the motor off, because a heavy load looks the same. Instead, when the encoder stands still before the goal for half a second, the motor only holds the weight, and the Driver Station shows `Mechanism note`. If the mechanism then sinks, it was healthy and only needed the push. It gets the push back and is not stopped this way again in that OpMode, unless it stops very suddenly. With slow loops (100 ms), a mechanism whose encoder dies on the way can still touch its end stop before the push ends. **Press STOP when a mechanism moves past its goal.** A turret that a driver turns with a stick is only watched above 3 volts. The intake has no such watch. All of this was tested with simulated mechanisms, not on a real robot. Test it on yours, with the mechanism low and hands away: unplug the encoder, and press the score button.

## Vision

Turn on `Vision.ENABLED`, pick `Vision.BACKEND`, and measure the camera's position on the robot (`Vision.CAMERA_*`). The Vision page has a camera pose helper.

To check it, run the **Vision check** OpMode with a tag in view:

1. Measure where the robot stands on the field, and compare it with the `Vision pose` line. They should agree within an inch or two.
2. Press A on gamepad 1. That sets the odometry pose, which starts at 0, to the vision pose.
3. Push the robot 2 ft by hand, with a tag still in view. The two poses should still agree.

Turn on `Vision.FUSION_ENABLED` only after the camera position is right. With it off, vision never moves the localizer. The Kinetic app shows the fused pose beside the odometry pose, so you can compare them first.

With fusion on, the first tag also corrects the heading. A driver who started TeleOp without an Auto keeps the forward direction from START. After an Auto, forward follows the corrected field.

## A tuning loop that works

1. Change one thing.
2. Test it on the robot with a short run.
3. Keep the change or undo it.
4. Write what you keep to the code, then commit it.
