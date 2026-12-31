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

- **Try (live)**: change a value on the running robot. **A position, speed, or power that you change moves its mechanism at once while an OpMode runs, without a button.** Keep hands away, change it in small steps, and have one person ready to press STOP.
- **Keep on robot**: keep the value across restarts, on the robot's own storage. It then wins over the value in the code, also after a deploy, until you press **Revert**.
- **Write to code**: write the value into `RobotConstants.java`, with a preview of every change, so the next deploy has it.

Geometry, gearing, and limits (the fields marked as not changeable while an OpMode runs) are refused while an OpMode is running. Stop the OpMode first. See [Tunables](https://github.com/XrxcGH/Kinetic-Dashboard/blob/main/docs/tuning.md#tunables-page) for the page itself.

Keep these rules in `RobotConstants.java` so the writer can find each value: one field per line, a plain literal on the right, and no `final` on a tunable field.

Before an event, write the values you keep into the code and revert the rest. Values saved on the robot still apply in competition mode. See [Competition and match day](COMPETITION.md).

## Mechanisms

Each example mechanism (lift, arm, flywheel, turret, intake, and claw) is off until you set its `ENABLED` constant to true. Robot builds only the enabled ones, so an unused example never needs a configured device. Names are in [HARDWARE.md](HARDWARE.md).

> **STOP**: before the first **TeleOp** or **Auto** START with a lift or an arm turned on, pass **Check** (step 4 below), press **Preview the changes** and then **Write the values** on the **Save** step (or type the directions that the Devices step shows into `RobotConstants`), then build and deploy. Passing Check alone does not change your code. See [Homing](#homing-the-lift-and-the-arm-move-down-at-start).

For each mechanism you use:

1. Set `Mechanisms.<Name>.ENABLED` to true, and set its hardware constants (directions, limit switch, second motor). Check its device names in the configuration.
2. Measure its geometry (ticks per inch, ticks per degree, travel limits) and type it in. These are marked MEASURE.
3. Leave room between the soft limits and the end stops: a lift or a turret with a dead encoder rolls on a little before it stops. Do not put an arm goal just past the arm's highest point: the arm can ignore the next goal there, also in an auto.
4. Open the Mechanisms page in Kinetic. Work down its steps: Devices, Calibrate, Check, Tune, and Save. Calibrate sets the zero and the limits, Check confirms each motor and encoder, Tune finds the gains with the game piece loaded, and Save writes the gains and the motor directions into `RobotConstants.Mechanisms.<Name>`. The turret is different: type `Mechanisms.Turret.DIRECTION`, its limits, and its angles yourself. Its angles count from forward, and counterclockwise is positive, seen from above.
5. Run the mechanism checks from the Test Day page. [TEST_DAY.md](TEST_DAY.md) has a step for each.

Mechanism gains are in volts, with the motors in `RUN_WITHOUT_ENCODER`. The Mechanisms page needs the robot on blocks, or the mechanism free to move. Keep hands away from it, and have one person ready to press STOP. See [Mechanisms](https://github.com/XrxcGH/Kinetic-Dashboard/blob/main/docs/mechanisms.md) for each step.

### Homing: the lift and the arm move down at START

The hub forgets how high the lift is when the robot restarts. So the first time you press START, the lift and the arm move down until they reach their bottom stops. That is zero. Keep hands away when you press START. **An arm can come down fast**: homing gives fixed volts (`HOME_VOLTS`), and the arm's weight adds to them. With the example numbers that is about 110 degrees per second (calculated, not measured). Lower `HOME_VOLTS` in small steps when it is too fast. With too few volts it stops on the way, and without a limit switch the code takes that place as zero, so check after each step that it reaches its stop. TeleOp keeps the zero from the Auto, so they usually do not home twice.

> **STOP**: homing expects negative power to move down. With a wrong direction constant, the lift or the arm goes **up** at START, and an arm can swing over its top. Passing Check alone does not change your code: Check tests the direction in Kinetic's Devices list, not the one in `RobotConstants.java`. In Kinetic older than 1.9.40 the list starts at FORWARD for every motor, but this template's lift has `RIGHT_DIRECTION` at `REVERSE`. Before the first **TeleOp** or **Auto** START with a lift or an arm turned on, do these in order:
>
> 1. Pass **Check** on Kinetic's Mechanisms page: a nudge up must go up. Keep the names `Lift` and `Arm` there. With another name, Kinetic saves a class of its own and does not change `RobotConstants.java`.
> 2. On the **Save** step, press **Preview the changes**. It lists every direction that differs from the code, and only counts those that are the same. When Kinetic says that the code and the Devices list differ, write the values before you go on. Then press **Write the values**, which writes them into `RobotConstants.java`. Or type them in: set the direction constant of every motor of that mechanism to the direction that the Devices step shows (`Mechanisms.Lift.LEFT_DIRECTION`, and `RIGHT_DIRECTION` with a second motor, or `Mechanisms.Arm.DIRECTION`).
> 3. Build and deploy.
> 4. START.
>
> If it still goes up at START, press STOP, flip that constant, and deploy again. If that changes nothing, the robot keeps an older value of it: press **Revert** for that constant on Kinetic's Tunables page.

**The lift and the arm move at the same time**: at START, at rehome, and with every button or auto command that moves both. The example code has no order between them, and it does not know whether they can hit each other. If they can touch on your robot, enable only one of them until you have written your own order. The goals are sent in `Superstructure.apply()`. Homing runs in `Lift.update()` and `Arm.update()`, so an order in `apply()` alone does not change what happens at START and at rehome. [An example of an order](#an-order-for-the-lift-and-the-arm) is below.

They home again when the old zero may be wrong:

- The encoder count does not fit: the hub lost power, the robot was restarted, or the mechanism moved more than 2 in (lift) or 10 degrees (arm) between the Auto and TeleOp. A raised lift that slides down after the Auto homes again when TeleOp starts (with [an order for the lift and the arm](#an-order-for-the-lift-and-the-arm), only once the arm is in).
- The count shows a height or an angle that is impossible.
- The hub did not answer for longer than 0.1 seconds, and the count does not prove that the hub kept its power. In the first loop after START, any lost reading counts. The Driver Station then shows `Mechanism note`.

**After homing again, they go back to their last goal by themselves.** A lift that was in SCORE moves down, and then up again at its normal speed, without a button. The `Mechanism note` line is gone by then. Keep hands away until it stands still, or press STOP.

So **one lost reading near the bottom can make a healthy lift or arm home again, and it can switch off a turret** whose count is within about 15 degrees of 0, until its zero is set again. A wrong zero would be worse. When it happens often, repair the hub's cable.

**The code can miss a hub that starts again**, most of all between STOP and INIT, or between INIT and START. The mechanism then stops at the wrong height or angle. Hold rehome for 1 second to be sure (for the turret: set its zero again, as below). [LIMITS.md](LIMITS.md#when-the-hub-starts-again) says how often it happens and how wrong the zero can be.

A pressed limit switch also corrects a wrong zero, but only when the mechanism really comes down to it. A switch that stays pressed while the mechanism moves up is broken or wired the other way around (`LIMIT_PRESSED_STATE`), and the mechanism is switched off.

**The turret** has no stop to look for. It must face forward at the first INIT after the robot starts: that is 0 degrees. INIT shows its angle. If the angle is wrong, turn the turret to face forward and hold `OPERATOR_REHOME` for 1 second during INIT. In the Auto, that button is always on gamepad 2, because gamepad 1 picks the auto. When the count does not fit any more, the turret stays off, because it would turn to wrong angles.

To set its zero again in TeleOp, the turret must face forward and stand still. Then hold `OPERATOR_TURRET_ZERO` (D-pad up) for 1 second. The turret waits for the next button that moves it. **Only press the button when the turret really faces forward**, because the code cannot check that. A zero set at the wrong angle is worse than a turret that is off.

- In a match, nobody may touch the robot, so the button helps only when the turret already faces forward. Outside a match, turn it by hand and let go first.
- Nothing happens after a short press, while the turret turns, or while the encoder gives no reading.
- A turret that is not switched off refuses more than 30 degrees from the zero that INIT gave it, or that the first press gave it after it was switched off. Such a press was probably a mistake. Several small presses together cannot get past that either. In a match, steer it forward first, or leave it. When its zero is really wrong, also after a press at a wrong angle, press STOP, turn it to face forward, press INIT, and hold `OPERATOR_REHOME` for 1 second.
- With a dead encoder and a goal close by, the turret stays paused and is not switched off. The `Mechanism note` line then names the same way.
- A turret that is switched off takes any angle, also when something only blocked it and its encoder is good. The code cannot tell that from a dead encoder.
- A new INIT alone sets the zero only when the turret is switched off. Otherwise it keeps the zero it has.
- When the turret was switched off because its encoder did not count, repair the cable before you press. Each press starts it again, and with a dead encoder it can turn about 20 degrees farther each time.

With `HAS_LIMIT_SWITCH`, the switch ends the homing. Without it, homing ends when the mechanism stands still. Homing fails after `HOME_TIMEOUT_S`, or after 1 second when neither the encoder nor the switch answers. The motor then stays off, and the Driver Station shows `Mechanism problem` with the reason.

### An order for the lift and the arm

This example is for a robot whose arm may swing out only while the lift is up. The arm homes first, then the lift. For SCORE, the lift goes up, and then the arm swings out. For STOW and INTAKE, the arm comes in, and then the lift goes down. If your robot needs another order, change the example, and test it again.

1. Move `LiftArmOrder.java` from the test folder (`TeamCode/src/test/java/`, in the package of `Robot.java`) to the same package in `TeamCode/src/main/java/`. Its test, `LiftArmOrderTest.java`, stays where it is.
2. In `Robot.java`, in the class `HardwareParts`, add this field:

   ```java
   private final LiftArmOrder order = new LiftArmOrder(20, 20);
   ```

3. In the same class, replace `return new Lift(hardwareMap);` and `return new Arm(hardwareMap);` with these two lines:

   ```java
   return order.lift(new Lift.LiftIOHardware(hardwareMap));
   return order.arm(new Arm.ArmIOHardware(hardwareMap));
   ```

4. Measure the two numbers on your robot. With the arm below the first one (degrees), the lift must move freely. It must be a few degrees more than `Arm.STOW_DEG` and `Arm.INTAKE_DEG`. With the lift above the second one (inches), the arm must swing freely. It must be at least 1 to 2 in less than `Lift.SCORE_IN`, because the lift can stop a little below its goal with a game piece. The example's 20 is 2 in below the shipped `SCORE_IN` of 22.
5. Enable both (with only one enabled, nothing waits), and test START, SCORE, STOW, and rehome with the lift low, hands away, and one person ready to press STOP.

The lift then runs this instead of its own `update()`:

```java
public void update() {
    liftUp = false; // also when the lift's code fails below
    if (armIn && homeLater) {
        homeLater = false;
        super.stop(); // forgets the height it held
        super.rehome();
    }
    if (armIn && wanted != null && setpoint() != wanted) super.goTo(wanted);
    boolean homed = isHomed();
    if (homed) homing = false;
    else if (armIn) homing = true;
    if (homed || homing) super.update();
    else super.stop(); // it waits for the arm. Never just skip update(): the motor would keep its last power
    liftUp = homed && isHomed() && setpoint() == Setpoint.SCORE && position() > liftUpIn
            && control().velocity() > -5; // not on its way down
}
```

And the arm runs this. `allowed()` is the goal that was asked for, but it is STOW instead of SCORE while the lift is not up:

```java
public void update() {
    armIn = false; // also when the arm's code fails below
    if (wanted != null && setpoint() != allowed()) super.goTo(allowed());
    super.update();
    boolean known = isHomed() && !Double.isNaN(inputs().positionTicks);
    armIn = known && position() < armInDeg && control().velocity() < 10; // not on its way out
}
```

Keep these rules when you write your own:

- **`goTo(double)` has no order**: a height or angle of your own, such as `lift.goTo(5.0)`, moves at once, also when the other mechanism is in the way.
- **Never just skip `update()`. Call `stop()` instead.** A motor keeps the last power it got, and the encoder watch runs in `update()`. In our simulation, an arm whose `update()` was skipped after a lift fault pushed on its top stop until IDLE.
- **A mechanism that still waits is not at its target.** Otherwise SCORE sees the arm at its old goal and lets go of the piece while the arm is still down. That is why the example has its own `atTarget()`.
- **Ask whether the arm is below a safe angle, not whether it is at its target.** Friction can hold the arm just outside its tolerance. The lift would then never come down.

When something fails:

- **End every auto with `stow`.** After STOP, and in IDLE, both motors are off, so a raised lift can sink onto an arm that is still out. After an auto that ended without `stow`, or after IDLE with the arm out, press STOW first in TeleOp: the lift does not home by itself while the arm is out.
- When the lift goes up and the arm does not follow, the lift did not get above the second number.
- When the arm is missing from the configuration (`Mechanisms off`: Arm), the lift does not move at all. When the lift is missing, the arm stays in, and SCORE lets go of nothing. Set `ENABLED` to false for a part that you took off.
- When the lift loses its zero or is switched off, the arm comes in. A lift that can home again then does so, and both go on to their goals.
- When the arm is switched off, nobody knows where it is. The lift then holds its height, also after STOW. A lift that has not homed yet gets no power. Repair the arm, then rehome.
- The order trusts the encoders. While the lift's hub does not answer (`Hub problem`), a raised lift can sink with the arm out. An encoder that counts wrong can show a wrong angle or height.
- At START nobody knows how high the lift is. When the arm is out and the lift is down, the arm still swings in. So start with both down.

This was tested in a simulation with friction, not on a real robot.

### When a mechanism switches itself off

**Press STOP when a mechanism moves past its goal.** The code below cannot see every fault, and the intake has no such watch.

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
4. After three failed tries, the same button does not start another push. **Check the encoder cable first. Then rehome or press INIT again.** For a turret, press STOP, turn it to face forward, press INIT, and hold `OPERATOR_REHOME` for 1 second: INIT alone keeps the wrong angle. A goal farther away than the ones that failed gets three tries of its own, and so does the first goal in the other direction. A push that `KI` made harder gets one more. A paused arm that may be close to its highest point does not try by itself: look at it first, then press the button again.
5. All pushes together never go farther than three quarters of the whole travel (a third when a driver turns the turret with a stick) while the count reaches no new ground, whoever asks for them. A count that shakes, or that goes back and forth, does not start this again. A count that goes on in the direction of the push does, and so does a rehome or the next INIT.
6. A mechanism that sinks while it is paused gets more volts, up to 2.5 volts more than `KG` says, and for 8 seconds in all until the next goal.

**The watch sees a count that stands still. It cannot see every count that is wrong.** An encoder that drifts, shakes, or loses counts is still dangerous: the lift can push on its top stop for as long as you let it, and most arms fall over their highest point. Repair a cable with a loose contact at once. [LIMITS.md](LIMITS.md#when-an-encoder-fails) has the limits and the times.

None of this was tried on a real robot. Test it on yours, with the mechanism low and hands away: unplug the encoder, and press the score button.

## Vision

Turn on `Vision.ENABLED`, pick `Vision.BACKEND`, and measure the camera's position on the robot (`Vision.CAMERA_*`). The Vision page has a camera pose helper.

A Limelight does not read `Vision.CAMERA_*` for its pose. In its own web page, set up an AprilTag pipeline, put that pipeline's number in `Vision.PIPELINE`, and type the camera's place on the robot into LL Forward, LL Right, and LL Up (in **meters**) and LL Roll, LL Pitch, and LL Yaw (in degrees). Do not copy the angles from `Vision.CAMERA_*`: there, a level camera has pitch -90, which is the FTC SDK's way of counting. Check in the 3D model on that page that the camera sits and looks as it does on the robot.

**A webcam gives no robot pose on this season's field.** The FTC SDK 12.0.0 has no field position for the season's tags. The webcam sees them and measures the way to them, but `Vision pose` stays `none`, and fusion changes nothing. This season's tags are on the HIVE, which tips, so their place on the field changes during a match. That holds for a Limelight too: its field map is right only for one position of the HIVE. So **leave `Vision.FUSION_ENABLED` off this season, with both cameras**, and use the tags only to aim. The template does not aim by itself. In your own code, `robot.vision().hasTarget()` says whether the camera sees a tag, and `robot.vision().inputs().txDeg` is the direction to it in degrees, positive to the right. The steps below are for tags with a fixed place on the field: a Limelight with its own field map, or another season.

To check it, run the **Vision check** OpMode where the camera sees two tags. With only one tag, the measured heading can be far off:

1. Measure where the robot stands on the field, and compare it with the `Vision pose` line. They should agree within an inch or two, and the heading within a few degrees.
2. Press A on gamepad 1. That sets the odometry pose, which starts at 0, to the vision pose.
3. Push the robot 2 ft by hand, with the tags still in view. The two poses should still agree.

In this OpMode a Limelight measures the heading from the tags too (MegaTag1). In matches it gets the heading from the odometry (MegaTag2), which is steadier, once that heading is one on the field (see below). The `Vision` line then says `NO_HEADING` when the camera does not take it, and there is no pose. `OTHER_PIPELINE` means that the camera still sends pictures from another pipeline, for example after it restarted. They are not used, and the code asks about once a second for `Vision.PIPELINE`. When the line stays, that number has no pipeline on the camera: check it in the Limelight's web page.

Turn on `Vision.FUSION_ENABLED` only after the camera position is right. With it off, vision never moves the localizer. The Kinetic app shows the fused pose beside the odometry pose, so you can compare them first. When the odometry pose is already right after a full practice match, leave fusion off: each camera frame brings its own error, and a good odometry pose alone is then steadier. After each good frame, fusion writes the whole fused pose to the localizer.

With fusion on and a webcam, the first tag also corrects the heading. After an Auto, or once a pose is set, a Limelight gets the heading from the odometry, so fusion uses only its position, and only while the robot turns slower than 30 degrees per second. `FUSION_HEADING_STD_DEV_DEG` does nothing with it. The robot must start at the pose its auto says. A driver who started TeleOp without an Auto keeps the forward direction from START. After an Auto, forward follows the corrected field.

**Without an Auto, a Limelight measures the heading itself.** The odometry then counts from where the robot stood, so its heading is not one on the field, and the camera is not told it (MegaTag1, as in Vision check). With only one tag, that heading can be far off. This lasts until a pose is set: the pose that an Auto hands to TeleOp, an auto's start pose, or `robot.setPose()`. A camera pose alone does not end it. It starts again when you use the reset heading button after the position sensor was lost, because the robot may have turned meanwhile. With fusion on, the measured heading also corrects the robot's pose, so several wrong one-tag pictures in a row can move it several feet until good pictures come. `FUSION_HEADING_STD_DEV_DEG` counts then. With fusion off, the odometry pose still counts from where the robot stood.

## A tuning loop that works

1. Change one thing.
2. Test it on the robot with a short run.
3. Keep the change or undo it.
4. Write what you keep to the code, then commit it.
