# Changelog

## Unreleased

- **An auto stops when its position sensor drops out**: before, a Pinpoint or OTOS with a loose cable kept giving a wrong position, and the auto drove on with it, at full power if it had to. Now the auto stops the drive when the sensor stops answering, gives impossible numbers, restarts, or stands still while the wheels roll. The Driver Station says why, and the auto ends with an error. It does not drive again by itself, even when the sensor comes back. In TeleOp the robot then drives robot-centric; press the reset heading button to try the sensor again. Tested with the SDK's sensor drivers on a laptop, not yet on a real robot.
- **A mechanism with a dead encoder is switched off**: before, a lift, arm, or turret whose encoder cable came loose pushed harder and harder until it hit its end stop. Now the motor gets no power once it has pushed for a moment while the encoder stands still, and the Driver Station says what to check. Homing stops after 1 second when neither the encoder nor the limit switch answers, instead of pushing for 5 seconds. A raised lift that is switched off only has the motor brake, so it can slide down: keep hands out from under it. Tested with a simulated mechanism, not yet on a real robot.
- **A broken mechanism does not hold up the auto**: when homing failed, the "stow" command waited forever, so both example autos never moved. Now "stow" and "score" go on with a warning when a mechanism is switched off, and after 5 seconds. "score" then keeps the piece. The Driver Station shows `Mechanism problem` with the reason.
- **Rehome button**: the operator's D-pad down (`Controls.OPERATOR_REHOME`) stops every mechanism, then moves the lift and the arm down to find zero again.
- **An exception in the code stops the motors**: in the Auto, a mechanism whose code failed kept its last power until STOP. Now that mechanism is switched off, and the rest keeps working. An exception anywhere else in the robot's code stops the drive and every mechanism.
- **Kinetic library**: updated from 1.9.9 to 1.9.24. In competition mode, the robot lets go of a held laptop stick at once, and it refuses live connections from websites. The laptop gamepad works in OpModes with a `loop()` method too, and the robot stops when the connection to the laptop ends. A power loss during a save no longer loses tuned values, and the dashboard stays connected when the Driver Station sets the Control Hub's clock.
- **Drive encoders**: `Localizer.TYPE = "driveEncoders"` tracks the robot with the drive motors' encoders and the hub IMU, for tank, mecanum, and X-drive. It names an encoder that does not count or a hub IMU that does not turn, and an auto then stops. It drifts when wheels slip, so an odometry sensor is still better for autos.
- **Starter kits**: a new project from a goBILDA or REV starter kit now selects `driveEncoders`. Before, INIT stopped because the kits have no Pinpoint.
- **Setup check**: `auto` warns when it finds only part of a dead-wheel set and falls back to the drive encoders. The missing Pinpoint message names `driveEncoders`.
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
