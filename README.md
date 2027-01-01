# Kinetic FTC Template

A starter robot project for FIRST Tech Challenge, written in Java for Android Studio. It drives a mecanum, X-drive, or tank robot in TeleOp, runs autonomous routines you draw in the [Kinetic](https://github.com/XrxcGH/Kinetic-Dashboard) Auto Builder, and has example mechanisms you switch on one at a time. It builds and passes its unit tests out of the box, with placeholders for your team.

> **What was tested:** unit tests, simulated sensors and mechanisms, and builds, all on a laptop. The template has not been tried on a real Control Hub or a real robot yet. Do every first run with the wheels off the ground and a hand on STOP.

Everything you change is in one file, `RobotConstants.java`. One state machine, `Superstructure`, runs every mechanism, so drivers and autos ask for a job ("intake", "score") and do not move each mechanism themselves.

**New to this?** Follow [docs/START_HERE.md](docs/START_HERE.md). It takes three to four hours from nothing to a robot that drives and runs an auto.

**Which copy to use:** with Kinetic 1.9.40 or newer, **New project…** gives you the copy that fits your Kinetic app. An older Kinetic makes version 1.0.0: update Kinetic first, or press **Use this template** on GitHub, which copies the newest code. Version 1.0.0 is old and lacks the safety fixes in [docs/changelog.md](docs/changelog.md), so do not start from it.

## Contents

- [What is included](#what-is-included)
- [Start here](#start-here)
- [Project structure](#project-structure)
- [The single constants file](#the-single-constants-file)
- [What to change when something is wrong](#what-to-change-when-something-is-wrong)
- [Live tuning](#live-tuning)
- [Adding or removing a mechanism](#adding-or-removing-a-mechanism)
- [Dependencies](#dependencies)
- [First-setup checklist](#first-setup-checklist)
- [Updating your copy](#updating-your-copy)
- [Moving to next season](#moving-to-next-season)
- [Credits](#credits)

## What is included

| Part | What it gives you |
|---|---|
| Drivetrains | Mecanum, X-drive (TeleOp only for now: its autos plan as mecanum), and tank. |
| Localizers | goBILDA Pinpoint, SparkFun OTOS, three dead wheels, two dead wheels and the hub IMU, or, with no sensor, the drive motors' encoders and the hub IMU. |
| Vision | A webcam with the SDK's AprilTag code, or a Limelight 3A, with optional pose correction for the localizer. This season's tags move, so use them only to aim, with code of your own ([Vision](docs/TUNING.md#vision)). |
| Mechanisms | A lift, an arm, a flywheel, a turret, a roller intake, and a servo claw. Each is off until you switch it on. |
| Superstructure | One state machine (`IDLE`, `INTAKE`, `SCORE`, `STOW`, `EJECT`) behind the driver's buttons and the autos' named commands. |
| OpModes | `TeleOp`, `Auto`, and `Vision check`. Tuning OpModes are built into Kinetic. |
| Setup report | What the code decided from your hardware choices, printed on the Driver Station at INIT. |
| Autos | Two examples, `Drive forward and park` and `Square test`, and the project file the Auto Builder works from. |
| Dashboard layout | A Kinetic dashboard layout with Setup, Autonomous, TeleOp, and Testing tabs. |
| Docs | Start here, controls, hardware names, tuning, autos, a test-day checklist, and match-day rules. |
| Tests | Unit tests that run on a laptop, with no robot. |

## Start here

| Read | When |
|---|---|
| [docs/START_HERE.md](docs/START_HERE.md) | First time. The whole path, with times. |
| [docs/HARDWARE.md](docs/HARDWARE.md) | Naming devices in the Driver Station configuration. |
| [docs/CONTROLS.md](docs/CONTROLS.md) | The gamepad buttons, and one gamepad for both jobs. |
| [docs/TUNING.md](docs/TUNING.md) | Measuring the drivetrain and tuning the mechanisms. |
| [docs/LIMITS.md](docs/LIMITS.md) | What the encoder and homing checks cannot see, in numbers. |
| [docs/AUTOS.md](docs/AUTOS.md) | Autos, named commands, the alliance, and the Driver Station picker. |
| [docs/TEST_DAY.md](docs/TEST_DAY.md) | A practice-session checklist the Kinetic Test Day page reads. |
| [docs/COMPETITION.md](docs/COMPETITION.md) | Rules R704 and R904, and competition mode. |

## Project structure

```
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/
  RobotConstants.java     every value you change
  Robot.java              builds the robot at INIT and updates it once per loop
  RobotState.java         what the robot knows each loop: pose, alliance, held pieces, and mode
  Superstructure.java     the state machine over the mechanisms
  PoseHandoff.java        carries the pose from the Auto to TeleOp
  hardware/               turns your choices into numbers, checks them, and writes the INIT report
  opmodes/                TeleOpMain, AutoMain, VisionCheck
  subsystems/
    drive/                mecanum and tank drives
    localization/         the localizers and vision correction
    mechanisms/           lift, arm, flywheel, turret, intake, and claw
    vision/               the camera
    Leds.java             the indicator light
  util/                   small helpers
TeamCode/src/main/java/com/kinetic/   the Kinetic robot library. Do not edit it.
TeamCode/src/main/assets/kinetic/     what the Auto Builder and the dashboard read
  kinetic.project.json    robot size, drivetrain, limits, named commands, and gains
  kinetic.template.json   tells Kinetic which constant each measurement belongs to
  paths/  autos/          your paths and autos
  layout.json             the dashboard layout
  robot/robot3d.json      points on the robot for the 3D view
TeamCode/src/test/        unit tests
TeamCode/libs/            the Kinetic test kit, used by the tests
docs/                     the guides listed above
```

In a project with its own Java package, the first folder has your package's name instead of `org/firstinspires/ftc/teamcode`.

Kinetic copies its robot library into `com/kinetic` and replaces it when the library updates, so keep your own code outside that folder.

## The single constants file

`RobotConstants.java` has one nested class for each kind of value:

| Class | Holds |
|---|---|
| `Team` | Team number, team name, and robot name. |
| `Setup` | Which hardware the robot has: the drive motor and the odometry pod. |
| `Hardware` | Every Driver Station configuration name. |
| `Drive` | Motor directions, wheel and gearing facts, battery reading, and TeleOp speeds. |
| `Localizer` | Which localizer, and its offsets, scalars, and directions. |
| `Mechanisms` | One section for each example mechanism, each with an `ENABLED` switch. |
| `Vision` | The camera, its position on the robot, and pose correction. |
| `Field` | The default alliance. |
| `Controls` | Deadbands and the buttons. |
| `Auto` | The auto to run when nobody picks one, and how long an auto waits for a command. |

The follower's gains, the path limits, the robot's size, and the track width are not here. They are in `kinetic.project.json`, where the Auto Builder and Drive Tuning already read and write them.

Keep to the file's rules so Kinetic can write values back: one field per line, a plain literal on the right, and no `final` on a tunable field.

## What to change when something is wrong

| Symptom | Change |
|---|---|
| INIT stops with a list | Each line names the constant or device. Fix them all, then INIT again. |
| A device is not found | The name in the configuration, or the string in `Hardware`. See [docs/HARDWARE.md](docs/HARDWARE.md). |
| A wheel spins backward | `Drive.FRONT_LEFT_DIRECTION` and the other three directions. |
| The ticks per revolution look wrong | `Setup.DRIVE_MOTOR`. Leave `Drive.TICKS_PER_REV` at `0` to derive it, or type a number. |
| Distances are off | `Drive.WHEEL_DIAMETER_IN` and `Drive.GEAR_RATIO`, then Drive Tuning. |
| The pose drifts or turns the wrong way | The pod offsets and directions in `Localizer`, then Drive Tuning. |
| The robot drives crooked in an auto | Drive Tuning. The project's drive kV is `0` until you run it. |
| INIT warns that autos would drive too fast or too slowly | The motor speed, gear ratio, and wheel diameter in the Auto Builder's Project settings, Robot tab. |
| A mechanism moves the wrong way | Its direction constant under `Mechanisms.<Name>`. |
| A button collides with another | The `Controls` constants. The INIT report warns when one gamepad has two actions on one button. |
| Field-centric forward is wrong | Point the robot away from the drivers before START, or press the reset heading button. |

## Live tuning

Every tunable value has a label, units, and a range, so the Kinetic app can change it on the running robot. Change a value on the Tunables page, keep it on the robot, and write it to `RobotConstants.java` when you are happy. [docs/TUNING.md](docs/TUNING.md) has the details.

## Adding or removing a mechanism

**Turn an example on or off:** set `Mechanisms.<Name>.ENABLED`. A disabled mechanism is never built, so its devices need not be configured. An enabled mechanism whose device is missing logs one plain line and stays off, and INIT does not stop.

**Remove one for good:** delete its section in `RobotConstants.Mechanisms`, its names in `Hardware`, its class in `subsystems/mechanisms`, its build step in `Robot`, and its lines in `Superstructure`. Then fix what the compiler and the tests point at.

**A missing mechanism file** (`Lift.java`, `Arm.java`): copy it from this template. Do not let Kinetic create it, because Kinetic's copy can be older than this template and then does not compile.

**Add one:** add a section to `RobotConstants.Mechanisms` with an `ENABLED` switch, hardware names in `Hardware`, a class in `subsystems/mechanisms` that reads only `RobotConstants`, a build step in `Robot`, and the states it takes part in in `Superstructure`. The Kinetic Mechanisms page can then tune it and write its gains into your section.

## Dependencies

| What | Where it comes from |
|---|---|
| FTC SDK 12.0.0 | `build.dependencies.gradle`. Gradle downloads it. |
| AndroidX AppCompat 1.2.0 | `build.dependencies.gradle`. |
| Kinetic robot library | `TeamCode/src/main/java/com/kinetic`, copied in by the Kinetic app. `TeamCode/kinetic.gradle` packs your code and its Git commit into the robot app so Kinetic can show what is running. See [Security](https://github.com/XrxcGH/Kinetic-FTC-Template/blob/main/SECURITY.md). |
| JUnit 4.13.2 and the Kinetic test kit | Unit tests only. The test kit is `TeamCode/libs/kinetic-testkit.jar`. |

Run the tests with `./gradlew :TeamCode:testDebugUnitTest` (`gradlew.bat` on Windows).

## First-setup checklist

- [ ] `RobotConstants.Team.NUMBER`, `NAME`, and `ROBOT_NAME` hold your team number, team name, and robot name. Kinetic's New project dialog sets them. By hand, replace the placeholders `"00000"`, `"XXXX"`, and `"Robot"`.
- [ ] The Driver Station configuration has the names in [docs/HARDWARE.md](docs/HARDWARE.md).
- [ ] `Setup.DRIVE_MOTOR` and `Setup.ODOMETRY_POD` match your robot.
- [ ] `Localizer.TYPE` names the localizer you have (`driveEncoders` if the robot has no odometry sensor).
- [ ] The drivetrain is set in the Auto Builder's Project settings, if it is not mecanum.
- [ ] `Drive.WHEEL_DIAMETER_IN` is measured.
- [ ] INIT shows a Setup report with no errors.
- [ ] Drive Tuning has run, and its results are written to the code.
- [ ] The field and **The other alliance's version** in the Auto Builder's Project settings (`fieldPreset` and `allianceFlip` in `kinetic.project.json`) and `Field.ALLIANCE` are right. For BIOBUZZ, the version is Rotate 180° ([Alliance](docs/AUTOS.md#alliance)).
- [ ] The unit tests pass.

## Updating your copy

Your project is a copy, so fixes in this template do not reach it by themselves. [The changelog](docs/changelog.md) says what changed. The fixes use each other, so take them all at once:

1. Commit your work in Git, so you can go back.
2. Let Kinetic update the robot library (Code & Deploy page, **Update Kinetic in this project**).
3. Get the newest template in another folder, next to your project: open [this template on GitHub](https://github.com/XrxcGH/Kinetic-FTC-Template), press **Code**, then **Download ZIP**, and unpack it. **New project…** in Kinetic 1.9.40 or newer works too; an older Kinetic gives you version 1.0.0. The `version` in its `kinetic.template.json` must be the newest one in the changelog.
4. Copy the files that you did not change yourself. For most teams these are `hardware/`, `opmodes/`, `subsystems/drive/`, `subsystems/localization/`, `subsystems/vision/`, `subsystems/Leds.java`, `PoseHandoff.java`, `util/`, and the unit tests in `TeamCode/src/test`. New files must come along too. If you moved `LiftArmOrder.java` to `TeamCode/src/main`, do not copy it into the test folder again: the tests would check that copy, not your robot's code. Compare the two instead, as in step 5. Copy `docs/`, `SECURITY.md`, `TeamCode/build.gradle`, and `.github/workflows/build.yml` as well, unless you changed them: the guides describe the new buttons and messages.
5. Compare the files that you did change, side by side, and take over the new parts by hand: `Robot.java`, `Superstructure.java`, and `subsystems/mechanisms/`. In Android Studio, select two files in the Project view and press Ctrl+D (Cmd+D on a Mac).
6. In `RobotConstants.java`, keep your own values. Add the constants that are new, and delete the ones that are gone. From 1.0.0 to 1.1.0, `Controls.OPERATOR_REHOME`, `Controls.OPERATOR_TURRET_ZERO`, and `Auto.COMMAND_TIMEOUT_S` are new, and `Field.PRESET` is gone. When D-pad down or D-pad up already does something on your operator's gamepad, give these two another button. INIT warns about a button that is used twice. 1.1.1 adds and removes no constants.
7. Copy `kinetic.template.json`. Keep your own `kinetic.project.json`, `paths/`, `autos/`, and `layout.json`. When you update from 1.1.0 or older, open the Auto Builder's Project settings, Field tab, and set **The other alliance's version** to Rotate 180°, unless it is No flip. Save to the project, then look at each auto for both alliances ([Alliance](docs/AUTOS.md#alliance)).
8. With your own Java package, change `org.firstinspires.ftc.teamcode` to it in every file you copied, and `org/firstinspires/ftc/teamcode` in `kinetic.template.json`.
9. Run the unit tests, deploy, and start again with the robot on blocks: [Before anything moves](docs/START_HERE.md#before-anything-moves).

Where the changes of 1.1.1 are:

| Change | Files |
|---|---|
| Messages that name the direction constant, and `holdStill()` during homing and before the first reading | `subsystems/mechanisms/`, `Superstructure.java` |
| A Limelight in TeleOp without an Auto | `subsystems/vision/`, `Robot.java`, `opmodes/TeleOpMain.java` |
| Vision check shows the position sensor | `opmodes/VisionCheck.java` |
| Two devices with one name | `hardware/`, `subsystems/vision/`, and `Robot.java`: take all three |
| Autos for the other alliance | `allianceFlip` in `kinetic.project.json`: set it in the Auto Builder, as in step 7 |

Where the changes of 1.1.0 are:

| Change | Files |
|---|---|
| The auto stops without a position sensor | `subsystems/localization/`, `subsystems/drive/`, `Robot.java`, `opmodes/` |
| Mechanisms with a dead or backward encoder, a wrong zero, or a failed homing | `subsystems/mechanisms/`, `Superstructure.java`, `Robot.java` |
| Commands with a time limit, the rehome button, and the turret zero button | `Superstructure.java`, `opmodes/TeleOpMain.java`, `util/GamepadEdges.java`, `RobotConstants.java` |
| Drive encoders as a localizer | `subsystems/localization/`, `hardware/` |
| INIT warnings | `hardware/`, `Robot.java`, `opmodes/` |
| Builds no longer record your computer's user name and computer name | `TeamCode/kinetic.gradle` (step 2 copies it) |
| Camera fixes | `subsystems/vision/`, `subsystems/localization/VisionCorrection.java`, `opmodes/` |
| Test counts in the build log | `TeamCode/build.gradle` |

## Moving to next season

1. Update the FTC SDK. From FIRST's release, take everything outside `TeamCode` that FIRST ships: `FtcRobotController`, `build.gradle`, `build.common.gradle`, `build.dependencies.gradle`, `settings.gradle`, `gradle.properties`, the `gradle` folder, `gradlew`, and `gradlew.bat`. Keep your own changes in these files, and read the Breaking Changes section of the release. Keep your `TeamCode` folder, and keep this template's `TeamCode/build.gradle` unless FIRST changed theirs. The `CatalogAgreementTest` unit test compares the odometry pod and motor tables with the SDK, so read it if it fails after an update: the SDK changed a number.
2. Update the Kinetic app, and let it update the robot library in `com/kinetic`.
3. In the Auto Builder's Project settings, pick the new season's field (`fieldPreset` in `kinetic.project.json`), set **The other alliance's version** to the rule that fits that field ([Alliance](docs/AUTOS.md#alliance)), and redraw your autos.
4. Rewrite the `Superstructure` states, the mechanism setpoints, and the named commands for the new game.
5. Run Drive Tuning again only if the drivetrain changed. Run the Mechanisms page again for any mechanism that changed.

## Credits

- The FIRST Tech Challenge SDK, from FIRST. Its license is in [LICENSE](LICENSE).
- [Kinetic](https://github.com/XrxcGH/Kinetic-Dashboard): the robot library, the Auto Builder, and the tuners. The bundled Kinetic library in `TeamCode/src/main/java/com/kinetic` is under the Apache License 2.0; see its [LICENSE](TeamCode/src/main/java/com/kinetic/LICENSE) and [NOTICE](TeamCode/src/main/java/com/kinetic/NOTICE). This template's own code is also under the Apache License 2.0; see [LICENSE-TEMPLATE](LICENSE-TEMPLATE) and [NOTICE-TEMPLATE](NOTICE-TEMPLATE).

<p align="center"><a href="https://groundworkrobotics.org"><img src="docs/assets/groundwork-mark.svg" width="28" height="28" alt="Groundwork Robotics"></a><br><sub>A GROUNDWORK ROBOTICS PROJECT</sub></p>
