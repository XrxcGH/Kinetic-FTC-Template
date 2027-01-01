# Start here

A first-time path from nothing to a robot that drives and runs an autonomous. The times are for one person doing each step the first time. Most of the long ones are waiting for a download or a build.

| Step | What | How long |
|---|---|---|
| 1 | Install Android Studio and Kinetic | 45 to 60 min, mostly download |
| 2 | Make your project | 5 min |
| 3 | Open it in Android Studio | 10 to 20 min, mostly the first sync |
| 4 | Name the hardware in the Driver Station configuration | 15 min |
| 5 | Tell the code what your robot has | 10 min |
| 6 | Deploy | 10 min |
| 7 | Read the INIT report | 5 min |
| 8 | Connect Kinetic | 5 min |
| 9 | Run Drive Tuning | 45 to 90 min |
| 10 | Run an auto | 15 min |
| 11 | Drive in TeleOp | 10 min |

Three to four hours in total, with a robot that has its drivetrain wired and a Control Hub that is configured.

## 1. Install Android Studio and Kinetic

Install Android Studio from the Android developer site, and let it install the Android SDK it asks for. If Android Studio is already installed, update it: this project needs Narwhal 3 Feature Drop or later. The FTC SDK in this project is version 12.0.0, and Android Studio brings the Java it needs.

Install Kinetic from its [latest release](https://github.com/XrxcGH/Kinetic-Dashboard/releases/latest): a Windows installer or a Mac disk image. See [Getting started](https://github.com/XrxcGH/Kinetic-Dashboard/blob/main/docs/getting-started.md) for the details of each.

## 2. Make your project

You need Kinetic 1.9.40 or newer for this step (**Help**, then **About Kinetic** shows yours). An older one makes a project from version 1.0.0 of this template, without its safety fixes. If you cannot update, make the project by hand, as described below.

In Kinetic, open the Code & Deploy page, then the Template tab, then **New project…**. Fill in the folder name (use plain letters, digits, `-`, and `_`), your team number, your team name, and your robot name. With a goBILDA or a REV starter kit, choose it under **Start from a kit**: it sets the drivetrain, the drive motor, and where the robot's position comes from. Otherwise, choose these three yourself in the same window. Then press **Create project**. Kinetic copies this template, writes the three values into `RobotConstants.Team`, copies in the Kinetic robot library, and starts a Git repository with a first commit when Git is installed.

On Windows, the whole path of the project folder must have only plain English letters: a folder like `Équipe` or a Windows user name with an accent makes the build stop with "Your project path contains non-ASCII characters". Use a short folder such as `C:\FTC` then.

To do it by hand instead, sign in to GitHub, open this repository, and press **Use this template**, then **Create a new repository**. In Android Studio's first window, choose **Clone Repository** (some versions call it **Get from Version Control**) and paste the address of your new repository. This needs Git. Without Git or a GitHub account, press **Code**, then **Download ZIP**, unpack it, and open the folder in Android Studio. With a starter kit, also copy its lines from [Kit presets](HARDWARE.md#kit-presets). Then edit three lines in `RobotConstants.Team`:

| Constant | Placeholder | Put in |
|---|---|---|
| `NUMBER` | `"00000"` | Your team number, as a string. |
| `NAME` | `"XXXX"` | Your team name. |
| `ROBOT_NAME` | `"Robot"` | Your robot's name. |

The Kinetic robot library is already included, in `TeamCode/src/main/java/com/kinetic`. When your Kinetic app is newer, its Code & Deploy page offers **Update Kinetic in this project**. Never edit the files in that folder: Kinetic replaces them when the library updates.

## 3. Open it in Android Studio

Open the project folder (the one that holds `gradlew` and `TeamCode`). Android Studio syncs Gradle, which downloads the FTC SDK the first time. When it finishes, build once with **Build > Make Project**.

To check the project on a laptop, with no robot, run the unit tests: `./gradlew :TeamCode:testDebugUnitTest` (`gradlew.bat` on Windows). They should all pass, now and after you changed the constants. Set `Team.NUMBER` first: while it is `00000`, the tests also check that the template is as it was shipped.

## 4. Name the hardware in the Driver Station configuration

On the Driver Station (or the Robot Controller phone), make a configuration and give each device the name in [HARDWARE.md](HARDWARE.md). For a first drive you need only the four drive motors (`frontLeft`, `frontRight`, `backLeft`, and `backRight`) and the localizer's device (`pinpoint` for a Pinpoint). A starter kit's robot needs only `frontLeft`, `frontRight`, and the hub's own `imu`. Everything else is optional.

If you would rather keep your own names, change the strings in `RobotConstants.Hardware` instead. Either way, the configuration and the constants must agree exactly.

## 5. Tell the code what your robot has

Open `RobotConstants.java`. Each line below is one choice, and the numbers that follow from it are worked out for you, except one: the top wheel speed the autos use is in `kinetic.project.json`. When you change the motor, the gear ratio, or the wheel here, change them in the Auto Builder too (Project settings, then the Robot tab). INIT warns when the two do not agree.

| Constant | Set it to | Shipped value |
|---|---|---|
| `Setup.DRIVE_MOTOR` | The id of your drive gearmotor, from [Drive motor ids](HARDWARE.md#drive-motor-ids), or `sdk`, or `custom` | `gobilda-5203-312` |
| `Setup.ODOMETRY_POD` | `gobilda-4bar` or `gobilda-swingarm`, or `custom` | `gobilda-4bar` |
| `Localizer.TYPE` | `pinpoint`, `otos`, `deadWheels3`, `deadWheels2`, or, for a robot with no odometry sensor, [`driveEncoders`](HARDWARE.md#drive-encoders). `auto` takes [what is configured](HARDWARE.md#auto) | `pinpoint` |
| `Drive.WHEEL_DIAMETER_IN` | Your drive wheel's diameter, measured | `4.094` |
| `Drive.GEAR_RATIO` | Motor turns per wheel turn, for gearing outside the motor | `1.0` |

Three more choices:

- **The drivetrain.** The shipped drivetrain is mecanum. For a tank drive or an X-drive, open the Auto Builder, then Project settings, then the Robot tab, and change the drivetrain **Type**. That one setting writes `robot.drivetrain` and `holonomic` together in `kinetic.project.json`, which both the robot and the app read. By hand, set `robot.drivetrain` to `tank` in that file, and if it has a top-level `holonomic` line, set it to `false`. A tank drive needs only `frontLeft` and `frontRight` (and `backLeft` and `backRight` together, if it has four motors). An X-drive drives in TeleOp only: its autos plan as a mecanum drive.
- **The field.** In the Auto Builder's Project settings, Field tab, choose this season's field. For BIOBUZZ, **The other alliance's version** must be **Rotate 180°**, as shipped. With another rule, autos drawn for red go to the wrong places for blue. See [Alliance](AUTOS.md#alliance).
- **The camera.** `Vision.ENABLED` is false until you turn it on, and then `Vision.BACKEND` picks `webcam`, `limelight`, or [`auto`](HARDWARE.md#auto). This season's tags move, so neither camera can measure where the robot is on the field: use them only to aim, with code of your own. See [Vision](TUNING.md#vision).

Motor and encoder directions are checked later, by the Drive Tuning directions test in step 9.

### Zero means derive

Three fields ship as `0`. A `0` means "work it out from the setting above", and any number you type replaces it.

| Field | Follows | Where the derived value comes from |
|---|---|---|
| `Drive.TICKS_PER_REV` | `Setup.DRIVE_MOTOR` | A catalog id uses the ticks of that gearmotor in Kinetic's motor catalog, which holds vendor datasheet values (the report says `datasheet`). `sdk` reads the ticks from the motor type chosen in the Driver Station configuration (the report says `sdk`). `custom` derives nothing, so you type the field. |
| `Localizer.PINPOINT_POD_TICKS_PER_MM` | `Setup.ODOMETRY_POD` | The pod's resolution from the FTC SDK's Pinpoint driver: 19.894 ticks per mm for `gobilda-4bar`, 13.263 for `gobilda-swingarm`. With `custom`, type the field. |
| `Localizer.DEAD_WHEEL_TICKS_PER_IN` | `Setup.ODOMETRY_POD` | The same pod resolution times 25.4 mm per inch: 505.32 for `gobilda-4bar`, 336.88 for `gobilda-swingarm`. With `custom`, type the field. |

A number you type always wins. When it is more than 5% from the derived one, the INIT report prints both, so a wrong motor id or a changed pulley shows up. The 5% is the same limit Kinetic Drive Tuning uses to compare measured ticks with theory.

The mechanisms' ticks fields (`Mechanisms.Lift.TICKS_PER_IN` and the others) are typed numbers for now.

## 6. Deploy

> This template was tested with unit tests, simulated parts, and builds on a laptop, but not yet on a real Control Hub. For the first run, put the robot on blocks so its wheels are off the ground, keep hands away from everything that moves, and know where STOP is.

Connect the Control Hub (a USB cable, or its Wi-Fi), then press Run in Android Studio, or use Kinetic's Code & Deploy page. The first deploy takes a few minutes.

## 7. Read the INIT report

On the Driver Station, choose **TeleOp** or **Auto** and press INIT. The screen shows a Setup section: what the code decided from your choices. Here is an example report:

```
Setup:
  drivetrain: mecanum (project)
  drive motor: gobilda-5203-312 (typed; datasheet) 537.7 ticks/rev, 312 rpm
  wheel: 4.094 in (typed) 41.81 ticks/in, 66.88 in/s max (project: 66.88 in/s, estimated)
  odometry: pinpoint (typed) pod gobilda-4bar 19.89 ticks/mm (SDK pod, field is 0)
  heading: pinpoint (the localizer's own)
  vision: off (Vision.ENABLED = false)
  info: Drive kV is 0 in kinetic.project.json; the follower uses speed / maxWheelSpeed, and kA and kStatic are ignored. Run Drive Tuning.
Device status:
  pinpoint : READY
```

| Line | What it says |
|---|---|
| `drivetrain` | The drivetrain, and where it came from: `project` means `robot.drivetrain` in `kinetic.project.json`, and `default` means that this file is not on the robot. |
| `drive motor` | The `Setup.DRIVE_MOTOR` value, where it came from (`typed`), the source of its numbers (`datasheet` for a catalog id, `sdk` for the configured motor type), and the ticks per turn and free speed it gives. With `custom`, it shows the `Drive.TICKS_PER_REV` you typed. |
| `wheel` | The wheel diameter you typed, the ticks per inch of wheel travel it gives with the gear ratio, and the top wheel speed. The part in parentheses is what `kinetic.project.json` holds for the top speed and how it got there (`estimated`, `datasheet`, `typed`, or `measured`). |
| `odometry` | The localizer, and for a Pinpoint or dead wheels the pod resolution in use. `(SDK pod, field is 0)` means the number was derived. `(Localizer.PINPOINT_POD_TICKS_PER_MM, typed)` means your typed number is in use. |
| `heading` | Where the heading comes from: the localizer's own, or the hub IMU named `imu` for `deadWheels2` and `driveEncoders`. |
| `vision` | `off`, or the backend in use. |
| `info`, `warn`, `error` | Lines about this setup, each naming the constant to change. A warning does not stop anything. An error on the drive or the localizer stops INIT. |
| `Device status` | Each device's own status after the build. A Pinpoint shows `CALIBRATING` while it settles (keep the robot still), then `READY`. Drive encoders ask you to roll the robot until each wheel has counted. |

When an error on the drive or the localizer stops INIT, the Driver Station shows every problem at once instead of the SDK's first missing device:

```
2 hardware problems stop INIT:
Drive (mecanum): no motor named "backLeft". Configured motors: frontLeft, frontRight, backRight. Rename them in the Driver Station configuration, or change RobotConstants.Hardware.BACK_LEFT.
Odometry (pinpoint): no goBILDA Pinpoint named "pinpoint". Configured odometry devices: none. Configure it, or set Localizer.TYPE to the odometry the robot has ("driveEncoders" when it has no odometry sensor).
```

An error on the camera, the light, or a mechanism turns only that part off. The Driver Station shows a `Mechanisms off` line that names what is off, and at INIT the reason too.

The report also goes to Kinetic. Each choice and each derived number is sent as a topic under `Setup/`, named for the constant it comes from:

| Topic | Holds |
|---|---|
| `Setup/Setup.DRIVE_MOTOR`, `Setup/Setup.ODOMETRY_POD`, `Setup/Localizer.TYPE`, `Setup/Vision.BACKEND` | The id in use. |
| `Setup/Drive.TICKS_PER_REV`, `Setup/Localizer.PINPOINT_POD_TICKS_PER_MM`, `Setup/Localizer.DEAD_WHEEL_TICKS_PER_IN` | The number in use: the typed value, or the derived one while the field is `0`. |
| `Setup/Mechanisms.Lift.TICKS_PER_IN`, `Setup/Mechanisms.Arm.TICKS_PER_DEG`, `Setup/Mechanisms.Turret.TICKS_PER_DEG`, `Setup/Mechanisms.Flywheel.TICKS_PER_REV` | The typed number in use. |

The Tunables page shows what a `0` works out to, Drive Tuning checks its measurements against them, and Kinetic keeps the last values it saw for each project, so they show with the robot off. Competition mode turns the topics off with the rest of Kinetic.

## 8. Connect Kinetic

Join the robot's Wi-Fi network on the laptop, or plug in a USB cable, then open Kinetic. It connects by itself. If it does not, see [Troubleshooting](https://github.com/XrxcGH/Kinetic-Dashboard/blob/main/docs/troubleshooting.md#kinetic-does-not-connect). Open the Dashboard page: Kinetic offers this project's dashboard layout (Setup, Autonomous, TeleOp, and Testing tabs). Use it, or keep your own.

## Before anything moves

From here on the robot moves by itself. Nobody has checked yet which way its motors turn, so expect it to go the wrong way.

1. **Put the robot on blocks**, so that every drive wheel turns freely and touches nothing.
2. **Clear the area.** Hands, hair, sleeves, and cables stay away from the wheels and from every mechanism. Everybody knows that the robot is about to move.
3. **Leave the mechanisms off** (`ENABLED = false`) until the drive works. The lift and the arm move down by themselves at the first START.

   > **STOP**: before the first **TeleOp** or **Auto** START with a lift or an arm turned on, pass **Check** on Kinetic's Mechanisms page (a nudge up must go up), press **Preview the changes** and then **Write the values** on the **Save** step (or type what its Devices step shows into `Mechanisms.Lift.LEFT_DIRECTION` (and `RIGHT_DIRECTION` with a second motor) or `Mechanisms.Arm.DIRECTION`), then build and deploy. Passing Check alone does not change your code. If it still goes up at START, press STOP and flip that constant. If that changes nothing, the robot keeps an older value of it: press **Revert** for that constant on Kinetic's Tunables page. See [Homing](TUNING.md#homing-the-lift-and-the-arm-move-down-at-start).

4. **One person holds the Driver Hub**, with a finger ready on the STOP button, and does nothing else. If anything looks wrong, that person presses STOP first and asks later.
5. **Practice STOP once.** On blocks, INIT and START **TeleOp**, push the left stick a little, and press STOP while the wheels turn. They must stop at once.
6. **Check the wheel directions on blocks**: the left stick forward turns every wheel forward. Check that only the drive wheels turn. If a wheel stands still, or a mechanism moves, press STOP. Check that motor's cables, then its port: in the Driver Station configuration, the port must have the name of the wheel that is plugged into it. Then check the names in `RobotConstants.Hardware`, and start this step again. If a wheel turns backward, flip its `Drive.*_DIRECTION` constant and deploy again. Flip only one constant at a time. If another wheel changes, or a wheel still turns backward after its flip, two motors are plugged into each other's ports. On a mecanum or an X-drive, then hold the left stick to the left: front left and back right must turn backward, and the other two forward. Then, on every drive, push the right stick to the left: the left wheels must turn backward, and the right wheels forward. If one of the two looks wrong, two motors are in each other's ports as well. In all these cases, put every motor on the port with its name, set all direction constants back, and start this step again.
7. **With `driveEncoders`, check the encoder cables on blocks**, after step 6 and again whenever a drive cable was unplugged. INIT and START **TeleOp**, hold the left stick half forward for 2 seconds, then half to the left for 2 seconds (a tank drive: only forward). The `Localizer` line on the Driver Station must show no error. If it says that an encoder `counts backward` or `does not count`, put every encoder cable on the same port number as its motor, and do this step again. If all cables are in the right ports: for `does not count`, try another encoder cable, then another motor, because the cable or the encoder is broken. For `counts backward`, that motor's two power wires are swapped: swap them back, and set its `Drive.*_DIRECTION` constant back too. Do not run an auto before this step passes: with two cables swapped, an auto on a diagonal path can drive up to 10 ft before it stops (an X-drive 17 ft).

Only then put the robot on the floor, with clear floor on every side. The person at STOP stays there for steps 9 to 11.

## 9. Run Drive Tuning

On Drive Tuning, pick **Kinetic starter template** as the drive library. It is offered when the project folder holds `kinetic.template.json`. Work through the tests in the order the page gives. Each result lands in `RobotConstants.java` or `kinetic.project.json` when you apply it, so the next deploy keeps it. [TUNING.md](TUNING.md) has the details for this template.

Do this before the first auto. Until Drive Tuning has run, the project's drive kV is 0 (a tank drive never uses it) and the follower falls back to speed divided by the top wheel speed. That drives, but it is only approximate.

## 10. Run an auto

With `driveEncoders`, step 7 of [Before anything moves](#before-anything-moves) must have passed first.

The template ships two autos in `TeamCode/src/main/assets/kinetic/autos`. On the Driver Station choose **Auto** and press INIT, then pick **Drive forward and park** in Kinetic's auto chooser (or leave it, since it comes first by name). Set the robot at the path's start. This auto drives 24 in, so keep people and things out of that way and well past its end. One person is ready to press STOP. Then press START. See [AUTOS.md](AUTOS.md). The two examples are tests, not match autos: see [Before you use one in a match](AUTOS.md#before-you-use-one-in-a-match).

## 11. Drive in TeleOp

Choose **TeleOp**, INIT, then START, with clear floor and one person ready to press STOP. The driver's controls are in [CONTROLS.md](CONTROLS.md). Point the robot away from the drivers before START, or press the reset heading button, so field-centric forward is right.

## When something is wrong

| Problem | Look at |
|---|---|
| INIT stops with a list of problems | The list names each constant or device. Fix them and INIT again. |
| A wheel spins backward | The Drive Tuning directions test, or flip the matching `Drive.*_DIRECTION` constant. |
| The robot drives crooked in an auto | Run Drive Tuning, or check `Localizer.PINPOINT_X_DIRECTION` and `PINPOINT_Y_DIRECTION`. |
| An auto stops early, or `Localizer` shows an error | With `driveEncoders`, see [Drive encoders](HARDWARE.md#drive-encoders): an encoder cable, or the hub facings. |
| The build stops with `could not open '...jvm.cfg'` or an error about `JAVA_HOME` | `JAVA_HOME` points to a Java that is gone. In a terminal, set it to Android Studio's own Java (its `jbr` folder) or to a JDK 17, then open a new terminal. |
| A hub lost power, or the Driver Station shows `Hub problem` | Press STOP, and check the hub's power cable and data cable. After a loss of power, its encoders count from 0 again: lower the mechanisms, point the turret forward, and turn the whole robot off and on. **Restart Robot** is not enough. The code homes the lift and the arm again when it notices, but it can miss a restart close to zero: see [Homing](TUNING.md#homing-the-lift-and-the-arm-move-down-at-start). |
| A device is not found | [HARDWARE.md](HARDWARE.md) and the Hardware page's Name check. |
| Match day | [COMPETITION.md](COMPETITION.md). |

### What the code cannot notice

These numbers come from our simulation, not from a real robot. Watch for these cases yourself:

| What can happen | What to do |
|---|---|
| A hub starts again between STOP and INIT, or between INIT and START. The code usually notices. In 1 or 2 of 100 cases (8 of 100 when a lift rests near its bottom), the lift or the arm keeps a wrong zero, up to 3.5 in or 37 degrees off. It then stops at the wrong height or angle. | Press STOP and put the mechanism in its start position. INIT and START TeleOp, and hold `OPERATOR_REHOME` for 1 second. INIT alone can keep the wrong zero. |
| With `driveEncoders`, several encoder cables come loose at once. When three are loose, or two at opposite corners, about one auto in three does not stop (an X-drive with two loose: about half). With all four loose, none stops. The robot then drives on at up to full speed, 14 ft or more, and an X-drive 25 ft or more. | Press STOP when the robot leaves its path. Then check the encoder cables. |
| With `driveEncoders`, one cable comes loose on a diagonal path. The auto can end in the wrong place without an error. | Check the cables on blocks, as in step 7 of [Before anything moves](#before-anything-moves), before the first auto and whenever a cable was unplugged. |
| The encoder of an arm fails. In some cases the arm falls over its highest point before the code switches it off. | Keep people away from the arm. Press STOP when it moves past its goal, and check its encoder cable. |
| An encoder count drifts or jumps, because its cable is damaged. The lift can push on its stop the whole time, and the arm can fall over. | Press STOP when a mechanism moves past its goal, and replace the cable. |
| The turret's zero is set while it does not face forward. The turret then turns to wrong angles, and it can hit its end stop. | Point it forward before the first INIT, and check the `Turret` line. |
| The intake jams. Its motor is not watched. | Press eject or STOP. |
| The intake's distance sensor stops answering. `Held` stays 0 with a piece in the intake, INTAKE does not end by itself, and in STOW the rollers stop holding the piece after about 0.5 seconds. | Check the sensor's cable. Then turn the robot off and on, because the sensor may stay silent until then. |
| The encoder of a turret fails while a driver turns it. It can reach its end stop and push there for up to 0.4 seconds. | Let go of the stick, and check its encoder cable. |
