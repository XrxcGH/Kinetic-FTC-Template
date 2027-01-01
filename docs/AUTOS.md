# Autos

The template runs autonomous routines made in the Kinetic Auto Builder. You draw paths and put them in order with commands, and the robot follows them. This page covers the files, the commands, the alliance, how to pick an auto at the Driver Station, and what carries over to TeleOp. For the Auto Builder itself, see [Auto Builder](https://github.com/XrxcGH/Kinetic-Dashboard/blob/main/docs/auto-builder.md).

## Files

Everything the Auto Builder makes is in `TeamCode/src/main/assets/kinetic`:

| Path | What it is |
|---|---|
| `kinetic.project.json` | The robot's size and drivetrain, default speed limits, the field and its coordinate frame, the named commands, how the other alliance's version is made, and the follower's gains. |
| `paths/*.kpath` | One path each: waypoints, rotation targets, and speed limits. |
| `autos/*.kauto` | One auto each: paths and commands in order. |

Save from the Auto Builder to the project, then build and deploy, and the files travel with the robot code. **Send to robot** puts a copy on the robot's own storage without a rebuild, and on the robot the newer copy of each file wins. Before an event, save to the project and deploy, so the code in Git is what runs.

The project's field and frame are `fieldPreset` and `frame` in `kinetic.project.json`. Set them in the Auto Builder's Project settings.

## The examples

Both start by running the `stow` command, and both run on an empty field. Positions are inches in the `pedro` frame.

| Auto | What it does |
|---|---|
| `Drive forward and park` | Stows, then follows the path `Drive forward`: 24 in straight ahead, from (60, 12) to (60, 36), facing 90 degrees the whole way. |
| `Square test` | Stows, then follows four 24 in legs with the heading held: `Square forward` from (60, 12) to (60, 36), `Square left` to (36, 36), `Square back` to (36, 12), and `Square right` back to (60, 12). |

**With a tank drive**, the robot cannot slide sideways, so it turns through the corners of `Square test`. It ends about 90 degrees away from its start heading and an inch or two off, and it swings a few inches outside the square. Leave an extra 12 in of clear floor on every side.

Use `Square test` to check the localizer and the follower: the robot should finish where it started (a tank drive: near it). If it ends short or off to a side, run Drive Tuning ([TUNING.md](TUNING.md)).

At START, the auto sets the localizer's pose to the auto's starting pose, so put the robot on the first path's start point with the heading the path expects. The first auto by name runs when nobody picks one, unless `RobotConstants.Auto.DEFAULT_AUTO` names another. When no auto on the robot has that name, INIT shows a warning, and START runs nothing until you pick an auto.

### Before you use one in a match

The examples are for a first test. They are not legal starts for a match. In the 2026-2027 season, rule G304 says that a robot must touch the field wall at the start. The examples start with the robot's center 12 in from the wall, so the back of an 18 in robot is 3 in away from it. For your own auto, put the first waypoint half your robot's length from the wall (9 in for an 18 in robot, with its back to the wall). Rules change, so read the current [Competition Manual](https://ftc-resources.firstinspires.org/ftc/game/manual).

## Named commands

An auto calls the robot's mechanisms through named commands. The template registers four, all on the `Superstructure`:

| Command | Goes to | Finishes when |
|---|---|---|
| `intake` | `INTAKE` | A game piece is held, or it gives up (see below). At once when the intake has no sensor. |
| `score` | `SCORE` | The claw opened, or it gives up (see below). Without a claw nothing lets go of the piece. |
| `stow` | `STOW` | The lift, arm, and turret are stowed, or it gives up (see below). |
| `eject` | `EJECT` | No game piece is held, or it gives up (see below). At once when the intake has no sensor. The rollers keep running. |

The commands are the same states the operator's buttons use ([CONTROLS.md](CONTROLS.md#operating)). A command whose mechanisms are all off does nothing, and logs one plain line, so an auto never crashes on a mechanism the robot does not have.

Missing a piece is normal, so no command waits forever. Each one gives up after `RobotConstants.Auto.COMMAND_TIMEOUT_S` (5 seconds), and at once when a mechanism it needs is switched off. The auto then goes on, the log has a warning, and `score` keeps the piece. After `intake` gives up, the rollers keep running until the next command. For a shorter limit in one place, put the command in a race group with a wait in the Auto Builder.

`score` only opens the claw. A robot that shoots, or that has no claw, needs its own release: write it in `Superstructure.release()`. Until then, `score` finishes with the piece still inside, and the log says so.

To add a command, add its name to `Superstructure.COMMANDS`, register it in `Superstructure.registerNamedCommands()`, and add it to `namedCommands` in `kinetic.project.json`, so the Auto Builder offers it. The unit test `NamedCommandsTest` fails when an auto, a path's event marker, or the project file names a command that is not registered, or when a registered command is missing from the project file.

## Alliance

Paths are drawn for one alliance, and the project makes the other alliance's version with one rule. The rule must fit the season's field, or an auto that works for red goes to the wrong places for blue. This season's field, BIOBUZZ, repeats by a half turn, so the template ships `rotate180`. To change the rule, open the Auto Builder, then Project settings, then the Field tab: **The other alliance's version**.

| In the app | `allianceFlip` | For a field where |
|---|---|---|
| Rotate 180° | `rotate180` | The blue side is the red side turned by a half turn, like BIOBUZZ. |
| Mirror left to right | `mirrorX` | The blue side is the red side in a mirror, left to right. |
| Mirror front to back | `mirrorY` | The same, front to back. |
| No flip (one alliance only) | `none` | You draw each alliance's autos yourself. |

A project from version 1.1.0 or older of this template has `mirrorX`: change it for BIOBUZZ. To check the rule, press **Red** and **Blue** above the field in the Auto Builder. Each auto must start and end at the same kind of place for both alliances, for example each at its own GARDEN.

The alliance an auto runs for is the first of these that is set:

1. A pick: the Driver Station picker, or the alliance chooser in the Kinetic app.
2. The match-wide alliance: the app's alliance chip while no OpMode runs, or `Kinetic.setAlliance` in code.
3. `RobotConstants.Field.ALLIANCE` (shipped as `RED`).

A pick also becomes the match-wide alliance, and so does the alliance an auto ran for when none was known, so TeleOp keeps it.

## Picking an auto at the Driver Station

In practice, pick the auto and the alliance in the Kinetic app during INIT. In competition mode Kinetic is off, so the app's choosers are gone and gamepad 1 picks instead, during INIT:

| Button | Action |
|---|---|
| D-pad down | The next auto. |
| D-pad up | The previous auto. |
| X | Blue alliance. |
| B | Red alliance. |

Each press counts once. The Driver Station shows the choice: lines named `Auto`, `Alliance`, and `Status`, and a `Pick` line that reminds you of the buttons. The auto list wraps around, so keep pressing in one direction to get back to the start. With no pick, the auto is `Auto.DEFAULT_AUTO` (empty means the first auto by name) and the alliance is the one in the list above.

Check the Driver Station before each match: it must show the auto and alliance you mean.

## From the Auto to TeleOp

When the Auto has a start pose and stops after START, it saves the robot's pose (`PoseHandoff`). The auto file sets the start pose (`resetPose` and a path), or your code does with `robot.setPose()` during INIT. TeleOp reads it during INIT and, if it is fresh, sets it at once. The position sensor then counts on from there, so you can push or turn the robot during INIT. Do not lift it: a sensor with wheels on the floor cannot see that. Then the pose is right from TeleOp's first loop, and field-centric forward is away from the alliance's wall.

| Case | What TeleOp does |
|---|---|
| The Auto had a start pose, ran, and stopped, and TeleOp starts INIT within 30 seconds | Uses the Auto's pose. |
| The driver presses STOP before START, and INIT again within the same 30 seconds | Uses the Auto's pose again, with what the robot was moved during the first INIT. Do not move it between STOP and the second INIT. |
| TeleOp alone, a wait longer than 30 seconds, an Auto without a start pose (`resetPose` off or no path, and no `robot.setPose()`), an Auto stopped during INIT, an Auto that lost its pose, or a position sensor that failed when the driver pressed STOP before START (also one that never answered in an INIT longer than half a second) | Treats the robot's heading at START as forward, as the reset heading button does. |

The pose lives in memory for as long as the Robot Controller app runs, and TeleOp forgets it at START. Restarting the app forgets it. It needs no storage on the robot, and it works in competition mode, because it does not use the Kinetic server.

## On the Driver Station during an auto

When the position sensor drops out, the auto stops the drive and the Driver Station says why. See [When the position sensor drops out](HARDWARE.md#when-the-position-sensor-drops-out).

Both OpModes show `Pose` (x and y in inches, heading in degrees) and the `Superstructure` state. The INIT report ([START_HERE.md](START_HERE.md#7-read-the-init-report)) shows on `Auto` too.
