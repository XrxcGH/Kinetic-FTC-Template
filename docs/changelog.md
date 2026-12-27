# Changelog

## 1.1.0

Nothing in this version was tried on a real Control Hub or a real robot. It was tested with unit tests, simulated sensors and mechanisms, and builds on a laptop.

- **An auto stops when its position sensor drops out**: before, a Pinpoint or OTOS with a loose cable kept giving a wrong position, and the auto drove on with it, at full power if it had to. Now the auto stops the drive when the sensor stops answering, gives impossible numbers, or restarts, and when one odometry wheel or the gyro does not count, or counts the wrong way, while the auto drives. The Driver Station says why, and the auto ends with an error. It does not drive again by itself, even when the sensor comes back. In TeleOp the robot then drives robot-centric, except when only a Pinpoint's wheel is missing: its heading should still work then. Press the reset heading button to try the sensor again. The flywheel and the intake stop too, and a raised lift holds its height. When START comes while the sensor still calibrates, the auto waits up to a second for it. Tested with the SDK's sensor drivers on a laptop, not yet on a real robot.
- **A mechanism with a dead encoder is switched off**: before, a lift, arm, or turret whose encoder cable came loose pushed harder and harder until it hit its end stop. Now the motor gets no power once it has pushed for a moment while the encoder stands still, and the Driver Station says what to check. Homing stops after 1 second when neither the encoder nor the limit switch answers, instead of pushing for 5 seconds. A raised lift that is switched off only has the motor brake, so it can slide down: keep hands out from under it. Tested with a simulated mechanism, not yet on a real robot.
- **A wrong zero is noticed**: the hub counts from 0 again after a power loss or a restart. Before, a raised lift then drove into its top stop. Now the lift and the arm home again when the count does not fit (a restart close to the bottom, within about an inch, can go unnoticed), and a pressed limit switch corrects their zero. The turret stays off until the next INIT. INIT shows the turret's angle, and holding the rehome button there sets it to 0. Expect the lift to home again in TeleOp when it slid down after the Auto.
- **Encoders that count backward, and the flywheel**: a lift, arm, turret, or flywheel whose encoder counts the wrong way is switched off with a message. A flywheel with a dead encoder is switched off too; before, it sped up past its limit.
- **A hub that stops answering**: while a hub has no power or a loose cable, the SDK reads every encoder as 0 and every switch as `false`. Before, a raised lift could take that for its bottom stop, say that it was homed, and later drive into its top stop. Now nothing read from a silent hub is used: its mechanisms get no power, and the Driver Station shows `Hub problem`. When the hub answers again, a mechanism whose count is the same as before goes on. Otherwise the lift and the arm home again, and the Driver Station shows `Homing`. The turret stays off until the next INIT. Tested with simulated hubs, not yet on a real robot.
- **Motors come back after a power blip**: before, a motor whose power did not change stayed off after a hub lost power for a moment.
- **Top wheel speed**: INIT warns when the top wheel speed in `kinetic.project.json` is missing or far too low.
- **A broken mechanism does not hold up the auto**: when homing failed, the "stow" command waited forever, so both example autos never moved. Now "stow" and "score" go on with a warning when a mechanism is switched off. Every command, also an "intake" that missed its piece, gives up after `Auto.COMMAND_TIMEOUT_S` (5 seconds). "score" then keeps the piece. The Driver Station shows `Mechanism problem` with the reason.
- **Rehome button**: the operator's D-pad down (`Controls.OPERATOR_REHOME`), held for 1 second, stops every mechanism, then moves the lift and the arm down to find zero again.
- **An exception in the code stops the motors**: in the Auto, a mechanism whose code failed kept its last power until STOP. Now that mechanism is switched off, and the rest keeps working. An exception anywhere else in the robot's code stops the drive and every mechanism.
- **Setup check**: a mechanism whose ticks setting is 0 or less stays off, and INIT shows the reason. Before, a negative number drove the lift into its top stop. INIT also warns when the motor, gear ratio, or wheel does not fit the top wheel speed in `kinetic.project.json`, because autos would then drive too fast or too slowly.
- **Auto to TeleOp**: the Driver Station selects TeleOp by itself after the Auto. The drivers still press INIT and START.
- **Moving the robot during TeleOp INIT**: the pose from the Auto is set at INIT, not at START, so a robot that you push or turn in between keeps the right pose. Do not lift it.
- **Camera poses**: they use the field size of your project now. Before, a perfect camera pose was up to 1.9 in off. A camera pose more than 6 in outside the field is refused.
- **Field-centric forward with a camera**: a camera correction no longer turns the driver's forward when TeleOp started without an Auto.
- **A camera that stops**: an unplugged or frozen camera lights the fault light after a second, and it no longer reports a target. When a camera does not start, the message says why. `Vision.BACKEND = "auto"` works.
- **Vision check**: both poses use the same field frame, and A on gamepad 1 sets the odometry to the vision pose, so you can compare them.
- **More INIT warnings**: when `Auto.DEFAULT_AUTO` names an auto that is not on the robot, and when `kinetic.project.json` is missing. A tank drive is no longer told to measure a kV it does not use, and your mechanisms are no longer compared with example motors.
- **"score" without a claw**: the log says that nothing lets go of the piece. Put your release in `Superstructure.release()`.
- **`Field.PRESET` is gone**: it did nothing. The field is `fieldPreset` in `kinetic.project.json`, set in the Auto Builder's Project settings.
- **Unit tests for your robot**: the tests keep passing after you pick another motor, wheel, gear ratio, or localizer, switch on a mechanism or vision, or rename a device. New tests run whole OpModes with fake devices.
- **Safety steps before the first movement**: START_HERE and the test-day checklist now begin with the robot on blocks, a clear area, one person ready at STOP, and a check of the wheel directions.
- **Updating an older copy**: the README has the steps, and says which files changed.
- **Docs**: they say what was never tried on a real robot, what a tank drive does in `Square test`, that the example autos are not legal match starts, and that the build record holds your computer's user name.
- **Kinetic library**: updated from 1.9.9 to 1.9.24. In competition mode, the robot lets go of a held laptop stick at once, and it refuses live connections from websites. The laptop gamepad works in OpModes with a `loop()` method too, and the robot stops when the connection to the laptop ends. A power loss during a save no longer loses tuned values, and the dashboard stays connected when the Driver Station sets the Control Hub's clock.
- **Drive encoders**: `Localizer.TYPE = "driveEncoders"` tracks the robot with the drive motors' encoders and the hub IMU, for tank, mecanum, and X-drive. It names an encoder that does not count or a hub IMU that does not turn, and an auto then stops. It drifts when wheels slip, so an odometry sensor is still better for autos.
- **Starter kits**: a new project from a goBILDA or REV starter kit now selects `driveEncoders`. Before, INIT stopped because the kits have no Pinpoint.
- **Part of a dead-wheel set**: `auto` warns when it finds only part of a dead-wheel set and falls back to the drive encoders. The missing Pinpoint message names `driveEncoders`.
- **Unit tests**: a new project from a starter kit, with a tank drive, or with its own Java package passes its unit tests. Before, one or two of them failed.
- **Auto**: the Driver Station shows the localizer's status while an auto runs.

## 1.0.0

The first release of the Kinetic FTC Template: a starter robot project for FIRST Tech Challenge, in Java for Android Studio, built on FTC SDK 12.0.0 with the Kinetic 1.9.9 robot library.

- **Drivetrains**: mecanum, X-drive (TeleOp only for now; its autos plan as mecanum), and tank.
- **Localizers**: goBILDA Pinpoint, SparkFun OTOS, three dead wheels, or two dead wheels and the hub IMU.
- **Vision**: a webcam with the SDK's AprilTag code, or a Limelight 3A, with optional pose correction for the localizer.
- **Mechanisms**: a lift, an arm, a flywheel, a turret, a roller intake, and a servo claw, each off until you switch it on.
- **Superstructure**: one state machine behind the driver's buttons and the autos' named commands.
- **Hardware choices**: one constants file picks every device; the code works out what follows from your choices and prints a setup report on the Driver Station at INIT.
- **Kit presets**: the goBILDA starter chassis and the REV FTC Starter Kit, which Kinetic's New project dialog offers.
- **OpModes**: TeleOp, Auto, and Vision check. Tuning OpModes are built into Kinetic.
- **Autos**: two examples and the project file the Kinetic Auto Builder works from.
- **Dashboard layout**: a Kinetic layout with Setup, Autonomous, TeleOp, and Testing tabs.
- **Docs**: start here, controls, hardware names, tuning, autos, a test-day checklist, and match-day rules.
- **Tests**: unit tests that run on a laptop, with no robot.
- **License**: the template's own code is under the Apache License 2.0; the FTC SDK keeps its own license.
