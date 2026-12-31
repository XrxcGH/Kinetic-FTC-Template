# Test day checklist

A checklist for a practice session with this robot. Kinetic's Test Day page reads this file, turns each step into a button row next to the live robot, and saves your results. Open it from the project folder, or from the Test Day page. To use it in any other Markdown viewer, read it as it is: steps are `- [ ]` lines, and `____` is a blank to fill in.

Delete the steps for parts your robot does not have, and add steps of your own. An OpMode name in quotes (like "TeleOp") gets Run buttons on its step.

## 1. Before power

- [ ] **1.1** The battery is charged: ____ V (12.6 V or more is good)
  <!-- kinetic-check: battery-rest -->
- [ ] **1.2** Wires, connectors, and the battery strap are secure, and nothing rubs on a moving part
- [ ] **1.3** The robot is on blocks, and every drive wheel turns freely
  > **STOP** if anyone is unsure how to stop the robot. Use the Driver Station's stop, and practice it before the first drive.
- [ ] **1.4** Hands, hair, sleeves, and cables are away from the wheels and the mechanisms, and everybody knows that the robot will move
- [ ] **1.5** One person holds the Driver Hub, ready to press STOP, and does nothing else: ____

## 2. Connect and INIT

- [ ] **2.1** The Driver Station and the Control Hub are paired, and the active configuration is ____
  <!-- kinetic-check: config-name -->
- [ ] **2.2** Every device has the name in docs/HARDWARE.md (Hardware page, Name check)
  <!-- kinetic-check: device-names -->
  > **STOP** if a name is wrong. Fix the configuration or `RobotConstants.Hardware` before you drive.
- [ ] **2.3** Every hub reports, and the Kinetic app shows the robot as connected
  <!-- kinetic-check: hubs-responding -->
- [ ] **2.4** INIT "TeleOp". The Driver Station shows the Setup report with no error lines
  You should see: a `Setup:` section, then `Device status:`.
  If not: the report lists each problem and the constant to change. Fix them, then INIT again. The list counts, also when another line says `Status Ready. Press START to drive.`
- [ ] **2.5** The report matches the robot: drivetrain ____, drive motor ____, odometry ____
- [ ] **2.6** Any warning in the report is understood or fixed. Warnings: ____
- [ ] **2.7** The localizer's status under Device status has no error, with the robot held still (a Pinpoint reads READY): ____
  With drive encoders: roll the robot forward by hand until the status no longer names a wheel.

## 3. Drive

> **STOP** if a lift or an arm is turned on: before step 3.1, pass **Check** on Kinetic's Mechanisms page (a nudge up must go up), press **Preview the changes** and then **Write the values** on the **Save** step (or type the directions that its Devices step shows into `RobotConstants`), then build and deploy. Passing Check alone does not change your code. See [Homing](TUNING.md#homing-the-lift-and-the-arm-move-down-at-start).

- [ ] **3.1** On blocks: START "TeleOp" and push the left stick forward a little. Every wheel turns forward. Press STOP while they turn: they stop at once
  If a wheel turns backward: flip the matching `Drive.*_DIRECTION`, or run the Drive Tuning directions test. Do not put the robot on the floor yet.
  If a wheel stands still, or a mechanism moves with the stick, press STOP. Check that motor's cables, then its port and the name of that port in the Driver Station configuration, then the names in `RobotConstants.Hardware`.
  At START, an enabled lift or arm moves down by itself.
- [ ] **3.2** With drive encoders (`Localizer.TYPE` is `driveEncoders`), still on blocks: START "TeleOp" and hold the left stick half forward for 2 seconds, then half to the left for 2 seconds (a tank drive: only forward). The Localizer line shows no error: ____
  This finds swapped encoder cables and encoders that count backward. An auto on a diagonal path can drive up to 10 ft (an X-drive 17 ft) before it notices them.
  > **STOP** if it shows an error. Put every encoder cable on the same port number as its motor, press INIT, and do this step again. If all cables are right, see step 7 of [Before anything moves](START_HERE.md#before-anything-moves). Do not run an auto before it passes.
- [ ] **3.3** On the floor, with clear floor on every side: drive forward, back, left, and right slowly (a tank drive: only forward and back, because the left stick does nothing to the side)
  You should see: the robot goes where the left stick points.
  If not: press the reset heading button (Back by default) with the robot facing away from you, and try again. Then repeat step 6 of [Before anything moves](START_HERE.md#before-anything-moves), because two motors can be plugged into each other's ports. If step 6 passes, look at the wheels of a mecanum: seen from above, their rollers must form an [X](HARDWARE.md#mecanum-wheels).
- [ ] **3.4** Turn in place both ways: the right stick turns the robot the way it is pushed
  If not: repeat step 6 of [Before anything moves](START_HERE.md#before-anything-moves).
- [ ] **3.5** Slow mode (right trigger by default) makes the robot slower while it is held
- [ ] **3.6** Reset heading (Back by default) makes the robot's current heading forward, and field-centric drive follows it
- [ ] **3.7** The field-centric toggle (left stick button by default) switches between field-centric and robot-centric drive
- [ ] **3.8** STOP works from the Driver Station and from Kinetic
- [ ] **3.9** Drive Tuning was run with this battery set: yes or no ____

## 4. Localizer

- [ ] **4.1** INIT "TeleOp" again. Push the robot forward 24 in by hand, read x and y, then push it 24 in to its left, without turning it (slide a tank drive sideways; with `driveEncoders`, a tank drive skips this push). On the Driver Station, x rises to about ____ in, then y rises to about ____ in
  If not, with three dead wheels: if the heading changes while you push forward, first check whether the cable or the name of the wheel that rolls sideways (`PERP`) is swapped with the left or the right wheel. If not, flip (`FORWARD` or `REVERSE`) `Localizer.PAR_LEFT_DIRECTION` when the heading rose as you started to push, or `Localizer.PAR_RIGHT_DIRECTION` when it fell. If x reads about -24 and the heading stays near 0, both are wrong: flip both. If y falls in the push to the left, flip `Localizer.PERP_DIRECTION`. After a change, deploy and do 4.1 again.
  If not, with two dead wheels: if the push forward changes y and x stays near 0, the two wheels' cables or names (`PAR_LEFT` and `PERP`) are swapped: fix that first. If x falls in the push forward, flip `Localizer.PAR_LEFT_DIRECTION`. If y falls in the push to the left, flip `Localizer.PERP_DIRECTION`. After a change, deploy and do 4.1 again.
  If not, with a Pinpoint: if the push forward changes y and x stays near 0, the two pods' cables are swapped at the Pinpoint: fix that first. If x falls in the push forward, flip `Localizer.PINPOINT_X_DIRECTION`. If y falls in the push to the left, flip `Localizer.PINPOINT_Y_DIRECTION`. After a change, deploy and do 4.1 again.
- [ ] **4.2** Turn the robot a quarter turn to the left by hand, in about 1 second. The heading rises by about 90 degrees (after 180 it goes on at -180). It rose by ____
  > **STOP** if it falls, or stays about the same, or if the Localizer line shows an error. Do not run an auto. With three dead wheels, get 4.1 right first, and after any change do 4.1 and 4.2 again. With the hub IMU, check `Localizer.IMU_LOGO_FACING` and `Localizer.IMU_USB_FACING`. With three dead wheels, a heading that falls means that the cables or the names of the left and right wheels (`PAR_LEFT` and `PAR_RIGHT`) are swapped, or that `Localizer.PAR_LEFT_Y_IN` and `Localizer.PAR_RIGHT_Y_IN` have the wrong signs (left is positive). If only the number is wrong and 4.1 was right, check `Localizer.PAR_LEFT_Y_IN` and `Localizer.PAR_RIGHT_Y_IN`. With three dead wheels, a heading that stays near 0 means that one of `Localizer.PAR_LEFT_DIRECTION` and `Localizer.PAR_RIGHT_DIRECTION` is wrong: see 4.1. With another sensor, check how it is mounted.
- [ ] **4.3** Rest the robot for 5 seconds. The pose holds still: yes or no ____

## 5. Autonomous

- [ ] **5.1** Step 3.2 passed, if the robot uses drive encoders. Put the robot on the start point of the first path. INIT "Auto": the Driver Station shows the auto and alliance you mean
- [ ] **5.2** The way is clear, and one person is ready to press STOP. Run the auto Drive forward and park, then START: it drives 24 in and stops. It ended ____ in from the planned spot
- [ ] **5.3** Run the auto Square test: the robot finishes where it started (a tank drive ends near it, turned about 90 degrees; leave 12 in more floor on every side). It ended ____ in from the start
- [ ] **5.4** In the Auto Builder, press the other alliance above the field: each of your own autos starts and ends at that alliance's own zones. Then put the robot on the start point that you see there, pick that alliance, and run the auto: the robot ends where the screen shows it. Result: ____
  If not: set **The other alliance's version** (Project settings, Field tab) to the rule that fits this season's field. For BIOBUZZ, that is Rotate 180°. See [Alliance](AUTOS.md#alliance).
- [ ] **5.5** After an auto, INIT "TeleOp" within 30 seconds: field-centric forward is away from the alliance's wall, with no reset heading press
- [ ] **5.6** Competition mode picker: with competition mode on, gamepad 1's D-pad changes the auto, X picks blue, and B picks red
  You should see: the Auto and Alliance lines change on the Driver Station.
  Then turn competition mode off again (run Kinetic Competition Mode until it reads OFF). The steps below need Kinetic.

## 6. Vision

Skip this section when `Vision.ENABLED` is false.

- [ ] **6.1** Run "Vision check". The camera line reads OK, or NO_TAGS while no tag is in view: ____
  If it stays at OTHER_PIPELINE: `Vision.PIPELINE` is not the number of a pipeline on the Limelight.
- [ ] **6.2** Point the camera at a tag. Tags seen counts it, with its id when it has one of its own: ____
- [ ] **6.3** Skip this step with this season's tags: they move with the HIVE ([Vision](TUNING.md#vision)). With tags that have a fixed place, the vision pose matches the robot's place on the field, measured with a tape: ____ in off
  Then press A on gamepad 1 and push the robot 2 ft by hand. The odometry pose and the vision pose still agree within ____ in.
- [ ] **6.4** Pose fusion (`Vision.FUSION_ENABLED`) is off this season, because the tags move. With tags that have a fixed place, it is on only when the camera position was measured

## 7. Mechanism bring-up

For each mechanism the robot has: set its `ENABLED` constant to true, name its devices, and work through its section in the order the Mechanisms page uses: devices, calibrate, check, the mechanism checks, tune, and save. Start each one low and with nothing in it, keep hands out of its way and never under a raised lift or arm, and have one person ready to press STOP. When the lift and the arm are both enabled, they move at the same time, also at START: see [Homing](TUNING.md#homing-the-lift-and-the-arm-move-down-at-start). Skip the sections for mechanisms the robot does not have.

### 7.1 Lift

- [ ] **7.1.1** Every motor and limit switch of **Lift** has the name the code expects (Mechanisms page, Devices)
- [ ] **7.1.2** The zero and top marks of **Lift** are set, and the soft limits stay inside its travel (Mechanisms page, Calibrate)
- [ ] **7.1.3** A nudge moves **Lift** the right way, and you and the encoder agree (Mechanisms page, Check)
  > **STOP**: passing Check alone does not change your code. Before the first START with the lift turned on: pass Check (a nudge up must go up), press **Preview the changes** and then **Write the values** on the Save step (or type what the Devices step shows into `Mechanisms.Lift.LEFT_DIRECTION`, and `RIGHT_DIRECTION` with a second motor), then build and deploy. If it still goes up at START, press STOP and flip that constant. If that changes nothing, the robot keeps an older value of it: press **Revert** for that constant on Kinetic's Tunables page. See [Homing](TUNING.md#homing-the-lift-and-the-arm-move-down-at-start).
- [ ] **7.1.4** Run the mechanism checks for **Lift** from the Mechanism checks card: ____ passed, ____ failed
  On the card, pick this step and press Add to the step: the report and the gains are kept with it.
  > **STOP** if a check fails. Fix what its message says, then run the checks again.
- [ ] **7.1.5** **Lift** moves to each setpoint without overshoot, and it holds still at rest (Mechanisms page, Tune)
- [ ] **7.1.6** The gains of **Lift** are saved in the code, and the robot runs with them (Mechanisms page, Save)

### 7.2 Arm

- [ ] **7.2.1** The motor and limit switch of **Arm** have the names the code expects (Mechanisms page, Devices)
- [ ] **7.2.2** The zero, top, and horizontal marks of **Arm** are set, and the soft limits stay inside its travel (Mechanisms page, Calibrate)
- [ ] **7.2.3** A nudge moves **Arm** the right way, and you and the encoder agree (Mechanisms page, Check)
  > **STOP**: passing Check alone does not change your code. Before the first START with the arm turned on: pass Check (a nudge up must go up), press **Preview the changes** and then **Write the values** on the Save step (or type what the Devices step shows into `Mechanisms.Arm.DIRECTION`), then build and deploy. If it still goes up at START, press STOP and flip that constant. If that changes nothing, the robot keeps an older value of it: press **Revert** for that constant on Kinetic's Tunables page. See [Homing](TUNING.md#homing-the-lift-and-the-arm-move-down-at-start).
- [ ] **7.2.4** Run the mechanism checks for **Arm** from the Mechanism checks card: ____ passed, ____ failed
  On the card, pick this step and press Add to the step: the report and the gains are kept with it.
  > **STOP** if a check fails. Fix what its message says, then run the checks again.
- [ ] **7.2.5** **Arm** moves to each setpoint without overshoot, and it holds still at rest (Mechanisms page, Tune)
- [ ] **7.2.6** The gains of **Arm** are saved in the code, and the robot runs with them (Mechanisms page, Save)

### 7.3 Turret

Point the turret forward before the first INIT after the robot starts: that angle is 0 degrees.

- [ ] **7.3.1** The motor of **Turret** has the name the code expects (Mechanisms page, Devices)
- [ ] **7.3.2** The zero and far end marks of **Turret** are set, and the soft limits stay inside its travel (Mechanisms page, Calibrate)
- [ ] **7.3.3** A nudge moves **Turret** the right way, and you and the encoder agree (Mechanisms page, Check). Then type `Mechanisms.Turret.DIRECTION`, its limits, and its angles into `RobotConstants` yourself: Kinetic does not write them. Its angles count from forward, and counterclockwise is positive, seen from above.
- [ ] **7.3.4** Run the mechanism checks for **Turret** from the Mechanism checks card: ____ passed, ____ failed
  On the card, pick this step and press Add to the step: the report and the gains are kept with it.
  > **STOP** if a check fails. Fix what its message says, then run the checks again.
- [ ] **7.3.5** **Turret** moves to each setpoint without overshoot, and it holds still at rest (Mechanisms page, Tune)
- [ ] **7.3.6** The gains of **Turret** are saved in the code, and the robot runs with them (Mechanisms page, Save)

### 7.4 Flywheel

- [ ] **7.4.1** Every motor of **Flywheel** has the name the code expects (Mechanisms page, Devices)
- [ ] **7.4.2** When you turn **Flywheel** by hand, its encoder count changes (it needs no calibration: its speed is in encoder ticks per second)
- [ ] **7.4.3** A nudge spins **Flywheel** the right way, and you and the encoder agree (Mechanisms page, Check)
- [ ] **7.4.4** Run the mechanism checks for **Flywheel** from the Mechanism checks card: ____ passed, ____ failed
  On the card, pick this step and press Add to the step: the report and the gains are kept with it.
  > **STOP** if a check fails. Fix what its message says, then run the checks again.
- [ ] **7.4.5** **Flywheel** reaches its set speed and recovers after a shot (Mechanisms page, Tune)
- [ ] **7.4.6** The gains of **Flywheel** are saved in the code, and the robot runs with them (Mechanisms page, Save)

### 7.5 Intake

- [ ] **7.5.1** The motor or servos of **Intake** have the names the code expects (Mechanisms page, Devices)
- [ ] **7.5.2** When you turn **Intake** by hand, its encoder count changes. Skip this step for servos, or without an encoder cable
- [ ] **7.5.3** Intake in pulls a game piece in, and out pushes it out. If not, flip the direction constant
- [ ] **7.5.4** Run the mechanism checks for **Intake** from the Mechanism checks card: ____ passed, ____ failed
  On the card, pick this step and press Add to the step: the report and the gains are kept with it.
  > **STOP** if a check fails. Fix what its message says, then run the checks again.
- [ ] **7.5.5** With a piece sensor, the intake reports a held piece at the distance it is set for: ____ cm
- [ ] **7.5.6** The intake powers are saved in the code, and the robot runs with them

### 7.6 Claw

- [ ] **7.6.1** The servo of **Claw** has the name the code expects (Mechanisms page, Devices)
- [ ] **7.6.2** The range of **Claw** is found, and it stops short of anything it would push against (Mechanisms page, Calibrate)
- [ ] **7.6.3** When the position number goes up, **Claw** moves toward the higher position (Mechanisms page, Check)
- [ ] **7.6.4** Open and closed are where they should be, with a game piece: open ____, closed ____
- [ ] **7.6.5** The open and closed positions of **Claw** are saved in the code, and the robot runs with them

## 8. Superstructure

  > **STOP** if the lift and the arm can hit each other. From here on, all mechanisms move at the same time. Write your own order first: see [Homing](TUNING.md#homing-the-lift-and-the-arm-move-down-at-start). One person is ready to press STOP, and hands stay away.

- [ ] **8.1** With each enabled mechanism, press the operator's intake button: the mechanisms go to their intake positions
- [ ] **8.2** Press score: the mechanisms go to their score positions, and the claw opens once they are there (without a claw: your own release in Superstructure.release() runs)
- [ ] **8.3** Press stow: the mechanisms go to stow
- [ ] **8.4** Hold eject: the intake runs out, and releasing it stows
- [ ] **8.5** A mechanism that is off (disabled, or its device is missing) does not stop the others, and TeleOp lists it on the Mechanisms off line (except with [an order for the lift and the arm](TUNING.md#an-order-for-the-lift-and-the-arm))

## 9. Practice match

- [ ] **9.1** Run a full practice match on the Practice Match page. Total: ____ points
  Use the Practice Match button in the toolbar. When the match is saved, its summary is attached to this step.

## 10. Wrap up

- [ ] **10.1** Battery at the end: ____ V
- [ ] **10.2** Anything tuned today is written to the code and committed
- [ ] **10.3** Notes for the next session are written down, and the report is exported
