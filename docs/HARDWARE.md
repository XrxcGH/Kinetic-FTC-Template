# Hardware

Every device the code uses has a name in the Driver Station configuration, and the code finds each device by that name. The names below are the ones in `RobotConstants.Hardware`. A name in the active configuration must match its constant exactly: capitals and spaces count.

To rename a device, change either side: the name in the configuration, or the string in `RobotConstants.Hardware`. Nothing else in the code holds a device name. The table below shows the shipped names, so update it when you change one.

## Configuration names

| Constant | Name | Device | Needed when |
|---|---|---|---|
| `FRONT_LEFT` | `frontLeft` | Front left drive motor | Always. A tank drive uses this as the left side. |
| `FRONT_RIGHT` | `frontRight` | Front right drive motor | Always. A tank drive uses this as the right side. |
| `BACK_LEFT` | `backLeft` | Back left drive motor | Mecanum and X-drive. A tank drive may add it as a second left motor. |
| `BACK_RIGHT` | `backRight` | Back right drive motor | Mecanum and X-drive. A tank drive may add it as a second right motor. |
| `IMU` | `imu` | The Control Hub's built-in IMU | `Localizer.TYPE` is `deadWheels2` or `driveEncoders`, which take their heading from it. |
| `PINPOINT` | `pinpoint` | goBILDA Pinpoint odometry computer | `Localizer.TYPE` is `pinpoint`. |
| `OTOS` | `otos` | SparkFun OTOS sensor | `Localizer.TYPE` is `otos`. |
| `PAR_LEFT` | `parLeft` | Left parallel dead-wheel encoder | `Localizer.TYPE` is `deadWheels3` or `deadWheels2`. |
| `PAR_RIGHT` | `parRight` | Right parallel dead-wheel encoder | `Localizer.TYPE` is `deadWheels3`. |
| `PERP` | `perp` | Perpendicular dead-wheel encoder | `Localizer.TYPE` is `deadWheels3` or `deadWheels2`. |
| `LIMELIGHT` | `limelight` | Limelight 3A | `Vision.ENABLED` is true and `Vision.BACKEND` is `limelight`. |
| `WEBCAM` | `Webcam 1` | USB webcam | `Vision.ENABLED` is true and `Vision.BACKEND` is `webcam`. |
| `LIFT_LEFT` | `liftLeft` | Lift motor | `Mechanisms.Lift.ENABLED` is true. |
| `LIFT_RIGHT` | `liftRight` | Second lift motor | The lift is enabled and `Mechanisms.Lift.HAS_RIGHT_MOTOR` is true. |
| `LIFT_LIMIT` | `liftDown` | Lift bottom limit switch | The lift is enabled and `Mechanisms.Lift.HAS_LIMIT_SWITCH` is true. |
| `ARM` | `arm` | Arm motor | `Mechanisms.Arm.ENABLED` is true. |
| `ARM_LIMIT` | `armDown` | Arm bottom limit switch | The arm is enabled and `Mechanisms.Arm.HAS_LIMIT_SWITCH` is true. |
| `FLYWHEEL` | `flywheel` | Flywheel motor | `Mechanisms.Flywheel.ENABLED` is true. |
| `FLYWHEEL_FOLLOWER` | `flywheel2` | Second flywheel motor | The flywheel is enabled and `Mechanisms.Flywheel.HAS_FOLLOWER` is true. |
| `TURRET` | `turret` | Turret motor | `Mechanisms.Turret.ENABLED` is true. |
| `INTAKE` | `intake` | Intake motor | The intake is enabled and `Mechanisms.Intake.USE_SERVOS` is false. |
| `INTAKE_SERVO_LEFT` | `intakeLeft` | Left continuous-rotation intake servo | The intake is enabled and `Mechanisms.Intake.USE_SERVOS` is true. |
| `INTAKE_SERVO_RIGHT` | `intakeRight` | Right continuous-rotation intake servo | The intake is enabled and `Mechanisms.Intake.USE_SERVOS` is true. |
| `INTAKE_SENSOR` | `intakeSensor` | Game piece distance sensor | The intake is enabled and `Mechanisms.Intake.HAS_SENSOR` is true. The robot waits for each reading, so the code reads it only 10 times a second: a piece must stay in front of it for about 0.15 seconds. |
| `CLAW` | `claw` | Claw servo | `Mechanisms.Claw.ENABLED` is true. |
| `LED` | `led` | Indicator light on a servo port | Optional. Without it the light stays off and the robot runs. |

For an intake with one servo, give `INTAKE_SERVO_LEFT` and `INTAKE_SERVO_RIGHT` the same name. `Mechanisms.Intake.RIGHT_SERVO_DIRECTION` then sets which way it turns. A device that no enabled part uses does not have to be in the configuration. A dead-wheel encoder is read through a motor port: name the port after the encoder, or name the motor on that port. That motor's own encoder is then not connected, so it cannot be the first lift motor, the arm, the turret, or the first flywheel motor: INIT stops when a dead wheel has the name of one of those. It also stops when a drive motor has the name of any mechanism's motor. Both count with the mechanism off too. Then look in the configuration what is plugged into the port with that name. If it is the drive motor, or only the dead wheel, correct the mechanism's constant. If it is the mechanism's motor, correct the drive motor's constant, or plug the dead wheel into another port and correct its constant. With only two motors on a tank drive, keep the back names and give the mechanism's motor another name, in `RobotConstants` and in the configuration.

## Mecanum wheels

Seen from above, the rollers of the four wheels must form an X: each wheel's rollers point to the center of the robot. With wheels in the wrong corners, the robot drives forward correctly, but it strafes the wrong way, turns, or does not strafe at all. The check on blocks does not show that, because each wheel still turns the right way.

## What happens when a name is wrong

| Part | A missing or misnamed device |
|---|---|
| Drive motors and the localizer | INIT stops. The Driver Station shows every problem at once, each with what the configuration has and which constant to change. |
| Camera, light, or an enabled mechanism | That part stays off. The robot still runs, and the Kinetic log has one plain line naming the device. |

The Hardware page in Kinetic checks every name against the active configuration. Its Name check lists names the code expects that the configuration lacks. See [Hardware](https://github.com/XrxcGH/Kinetic-Dashboard/blob/main/docs/hardware.md).

## Drive motor ids

`Setup.DRIVE_MOTOR` takes one of the ids below, or `sdk`, or `custom`. The ticks and speeds come from Kinetic's motor catalog, which holds vendor datasheet values for the motor and its gearbox together.

| Id | Ticks per output turn | Free speed (rpm) |
|---|---|---|
| `gobilda-5203-6000` | 28 | 6000 |
| `gobilda-5203-1150` | 145.1 | 1150 |
| `gobilda-5203-435` | 384.5 | 435 |
| `gobilda-5203-312` | 537.7 | 312 |
| `gobilda-5203-223` | 751.8 | 223 |
| `gobilda-5203-117` | 1425.1 | 117 |
| `gobilda-5203-60` | 2786.2 | 60 |
| `rev-hd-hex` | 28 | 6000 |
| `rev-hd-hex-20-spur` | 560 | 300 |
| `rev-hd-hex-40-spur` | 1120 | 150 |
| `rev-hd-hex-up-5` | 146.44 | 1147 |
| `rev-hd-hex-up-20` | 529.2 | 317 |
| `rev-hd-hex-up-60` | 1534.4 | 109.5 |

`sdk` reads the ticks and free speed from the motor type chosen in the Driver Station configuration. It works for the types that name one gearbox: the REV HD Hex 20:1 and 40:1 spur gearmotors, Core Hex, the NeveRest 20, 40, and 60, the NeveRest 3.7, Tetrix, Matrix, and Studica Maverick types. It is refused for the goBILDA 5202, 5203, and 5204 type, which covers every ratio at one set of numbers; for the goBILDA 5201 type; for the UltraPlanetary type, which covers every stack; and for "Unspecified Motor". For those, pick the catalog id, or use `custom` and type `Drive.TICKS_PER_REV`.

The Setup report says where each number came from. See [Setup and the INIT report](START_HERE.md#7-read-the-init-report).

## Odometry pod ids

`Setup.ODOMETRY_POD` takes `gobilda-4bar`, `gobilda-swingarm`, or `custom`. The numbers are the ones inside the goBILDA Pinpoint driver in the FTC SDK.

| Id | Pinpoint ticks per mm | Dead-wheel ticks per inch |
|---|---|---|
| `gobilda-4bar` | 19.894 | 505.32 |
| `gobilda-swingarm` | 13.263 | 336.88 |

## Auto

`Localizer.TYPE` and `Vision.BACKEND` can also be `auto`. The code then takes the first device it finds in the active configuration, and the Setup report says which one, marked `detected`:

| Constant | Looks for, in this order |
|---|---|
| `Localizer.TYPE` | A Pinpoint, an OTOS, three dead-wheel encoders, two dead-wheel encoders with the hub IMU, then the drive encoders. |
| `Vision.BACKEND` | A Limelight 3A, then a webcam. |

Type the id instead when you know it. With `auto`, a sensor that is missing from the configuration is replaced by the next one, and an auto then drives less exactly.

## Kit presets

Kinetic's New project dialog can apply a kit preset. It writes the lines below once, as plain values, into `RobotConstants` and `kinetic.project.json`. Nothing reads a preset while the robot runs, so a team may edit any line afterwards, and the edit stays. The lines can also be copied by hand. The presets live in `kinetic.template.json`, under `tiers` and `chassisPresets`.

A tier says which sensors the team owns. It never turns a feature on: vision stays off until `Vision.ENABLED` is true.

| Constant | `starter` | `standard` | `advanced` |
|---|---|---|---|
| `Localizer.TYPE` | `driveEncoders` | `pinpoint` | `pinpoint` |
| `Vision.BACKEND` | `webcam` | `webcam` | `limelight` |

With `driveEncoders`, the distance comes from the drive motors' own encoders and the heading from the hub IMU named `imu`. See [Drive encoders](#drive-encoders) for what that can do. With `pinpoint` and no Pinpoint in the configuration, INIT stops and says so; the robot never switches to another localizer on its own.

A chassis preset sets the drivetrain, the drive motor, and the localizer of a starter kit's robot. The kits hold no odometry sensor, so both use the drive encoders. A preset writes ids only, never a measurement: measure the wheels and type `Drive.WHEEL_DIAMETER_IN`.

| Preset | `robot.drivetrain` | `Setup.DRIVE_MOTOR` | `Localizer.TYPE` |
|---|---|---|---|
| `gobilda-starter` | `tank` | `gobilda-5203-312` | `driveEncoders` |
| `rev-starter` | `tank` | `rev-hd-hex-up-20` | `driveEncoders` |

A kit's robot drives with two motors. Name them `frontLeft` and `frontRight` in the configuration, and leave out `backLeft` and `backRight`.

## Drive encoders

`Localizer.TYPE = "driveEncoders"` needs no odometry sensor. It works for tank, mecanum, and X-drive.

What it needs:

- An encoder cable from every drive motor to the same port number as its power cable.
- The hub IMU, named `imu`, with `Localizer.IMU_LOGO_FACING` and `Localizer.IMU_USB_FACING` set to the way your hub is mounted. The shipped values are for a hub that lies flat, logo up, with its USB ports toward the front.
- `Drive.WHEEL_DIAMETER_IN`, measured, and `Drive.GEAR_RATIO`. A wheel diameter that is 5% wrong makes every distance 5% wrong.

What it can do: field-centric TeleOp on a mecanum or X-drive, short autos, and the pose on the dashboard. A wheel that slips still counts, so the pose drifts. It drifts most in hard starts, in bumps, and when a mecanum drive strafes. The heading comes from the IMU, so wheel slip does not change it.

What it checks while the robot runs:

| Status | What to do |
|---|---|
| `roll the robot to check its encoders; no count yet from ...` | Shown at INIT until each wheel has turned. Roll the robot by hand: the names go away. A name that stays has no encoder signal. |
| `error: the encoder of ... does not count` | The motor has power and its encoder stands still. Check that motor's encoder cable, and that the wheel is free to turn. Or the robot pushed on something while a wheel slipped. |
| `error: the encoder of ... counts backward` | That wheel rolled 9 in against its motor, about as fast as the motor turns. Check that every encoder cable is on the same port number as its motor, then the motor's two power wires. If all of them are right, another robot pushed this one. Then set the pose again: INIT, or the reset heading button in TeleOp. |
| `error: the wheels turn the robot but the hub IMU does not see it` | Check the two hub facings, then the drive motor directions. Or something held the robot while its wheels slipped in a turn: then nothing is broken. TeleOp drives robot-centric until the hub IMU follows the wheels for about 20 degrees, or until you press the reset heading button with the robot facing forward. When `does not count` shows too, only the button ends it. After the button, the drive is field-centric at once. When the error ends by itself, let go of the left stick once if the `Drive` line asks for it: until then, the drive stays robot-centric, so that it does not change its direction while you drive. |

An auto stops when one of the errors shows, because the pose is wrong. The checks need a moment to be sure, so the robot drives on first. TeleOp keeps driving. An encoder error stays until the pose is set again (in TeleOp with the reset heading button), also when a loose plug makes contact again, because the way in between is missing.

A hub IMU that does not turn, or that turns the wrong way, is found after about 90 degrees in a quick turn in our simulation. In a wide curve, or after a wheel slipped, it took up to about 285 degrees. In a very slow turn, or in a wide curve while a wheel slips, a mecanum or an X-drive may not notice it at all, and neither does any drive when the hub is only tilted. In TeleOp, an IMU that worked before is named only in a second turn, at least 3 seconds after the first, because one turn can be a slip. So turn the robot a quarter turn to the left by hand before the first auto: the heading must rise by about 90 degrees (step 4.2 of [TEST_DAY.md](TEST_DAY.md)).

**A hub IMU that stops working during TeleOp shows late.** In our simulation, half of the drivers (with a mecanum) saw the error within 11 to 25 seconds, and 1 of 20 only after 23 to 60 seconds. Until then, the Driver Station says `Drive field-centric`, but the robot goes a different way than the stick points. The reset heading button gives the hub IMU a new chance, so it also hides a broken one again, often for 10 seconds or more. When the error comes back after you pressed it, or the robot goes the wrong way with no error, do not press it again: switch to robot-centric with the field-centric toggle (`DRIVER_TOGGLE_FIELD_CENTRIC`), and check the hub after the match.

So **check the encoders on blocks before the first auto**: in TeleOp, hold the left stick half forward for 2 seconds, then half to the left for 2 seconds, and read the `Localizer` line. It is step 7 of [Before anything moves](START_HERE.md#before-anything-moves) and step 3.2 of [TEST_DAY.md](TEST_DAY.md). The two moves together show every encoder that counts backward and every pair of swapped cables, except a tank's swap on one side, which does no harm there. Forward alone is not enough: two swapped cables on the same side look right until the robot strafes. The hub IMU is not checked on blocks. For that, turn the robot in TeleOp on the floor. Without this check, an auto drives this far first. These are the distances on a mecanum in our simulation, with some margin. They were not measured on a real robot:

| Fault | Straight or sideways leg | Diagonal or turning leg |
|---|---|---|
| All four, one side, or one end counts backward | 2 ft | 3 ft |
| One encoder counts backward | 2 ft | 6 ft, or it ends about 1 ft off its goal without an error |
| Two cables swapped | see below | 10 ft, or it ends in the wrong place without an error |

With loops of 250 ms, expect 4 ft on a straight leg, 7 ft on a diagonal or turning leg, and 13 ft with swapped cables. An X-drive goes about half as far again, and with swapped cables up to 17 ft on a turning leg. The checks also compare with the top wheel speed in `kinetic.project.json`: when that is twice the real one, they come late or not at all.

A wheel that stops counting is named after about 1 ft on a straight or sideways leg, also when two on the same side or at the same end stop together. These are the distances for one wheel in our simulation, with legs of 6 ft:

| Direction of the leg | Mecanum: half of the autos within, longest | X-drive: half of the autos within, longest | Autos that ended in the wrong place without an error |
|---|---|---|---|
| Straight, sideways, or up to 15 degrees from that | 1 ft, 1.5 ft | 1.5 ft, 2 ft | none |
| 15 to 29 degrees from a diagonal | 2 ft, 5.5 ft | 2.5 ft, 5.5 ft | none |
| 6 to 14 degrees from a diagonal | 2.5 ft, 6.5 ft | 3.5 ft, 6.5 ft | 36% and 39% |
| A diagonal (45 degrees), or up to 5 degrees from it | 2.5 ft, 2.5 ft | 3.5 ft, 3.5 ft | 9% |

When two wheels that are diagonal to each other, or three wheels, stop counting together, it takes longer: the auto stops only after one other wheel rolled 30 in. A tank drove up to 3.5 ft in our simulation. Of the autos that stopped, half of a mecanum's did so within 3 to 4.5 ft, and the longest drove about 15 ft (an X-drive 4 to 7 ft, and about 21 ft). **About one auto in three did not stop at all**, on an X-drive with two diagonal cables loose about half, and none stopped when all four wheels stopped counting. Such an auto drives on at up to full speed: up to 19 ft past the fault on a mecanum and 26 ft on an X-drive, and up to 36 ft with four dead encoders. Be ready to press STOP.

At a wall, these checks can stop a healthy robot by mistake, because wheels that slip while the others stand still look the same. It happens soon when two wheels that are not diagonal to each other, or three wheels, slip, and after 30 in when one wheel or a diagonal pair slips. So do not put the goal of a path more than an inch or two past a wall. The same can happen when a robot or a game piece holds yours in the middle of a path and one wheel slips 30 in. The pose is then about 1 ft wrong, so the stop is right, and the cable is not the cause.

In TeleOp, one wheel or a diagonal pair may slip at a wall as long as it likes, and the drive stays field-centric. When other wheels slip, or all four because something holds the robot in a turn, the drive stays field-centric too, as long as the robot turned freely for about 20 degrees before and the push takes less than 3 seconds. After a longer push, or a second one before it turns freely again, the hub IMU error can show, and the drive is robot-centric until you turn about 20 degrees or press the reset heading button. After the turn, let go of the left stick once if the `Drive` line asks for it. When the line `does not count` shows too, only the button helps. That line can also show after you pushed on something. If the wheel counts again, the cable is not the cause: press the reset heading button with the robot facing forward.

**Swapped encoder cables.** What shows depends on the two motors:

- One on the left and one on the right: noticed on the first straight leg.
- Both on the same side: the robot drives straight ahead correctly, and the error shows only when it strafes. A turn in place does not show it. On a tank drive this swap does no harm.
- On a diagonal leg, a swapped pair can take several feet to show, or it does no harm on that leg and shows on the next one.

**Pushes.** Another robot that pushes yours sideways or back does not stop the auto in most cases. In simulations of 60 random pushes each, up to 6 looked like a broken encoder and ended the auto. After any push the wheels may have slipped, so the pose can be wrong.

## When the position sensor drops out

**At START.** Wait until the Device status line has no error (a Pinpoint or an OTOS says `READY`) before you press START. When the sensor is not ready yet, the auto waits up to a second for it, with the robot standing still. If it is still not ready then, the auto ends with an error and does not drive.

**The mechanisms.** When the auto ends this way, the flywheel and the intake stop. A raised lift or arm holds its place, and the claw keeps its piece.

A cable can come loose in a match. The robot then does not know where it is, and an auto that drives on could hit something. So the code checks every reading of every localizer:

| What happens | When the pose counts as lost |
|---|---|
| The sensor does not answer, gives no number, or a Pinpoint says anything but READY | After 0.1 seconds and at least 3 bad readings. One bad reading is ignored. |
| A Pinpoint, an OTOS, or a hub restarts and counts from zero | The same. |
| The hub IMU gives no heading (two dead wheels, drive encoders) | The same. |
| An odometry wheel or a gyro does not count, or counts the wrong way (checked in autos) | When the auto asked it to roll 12 in and it rolled less than 1.2 in the right way. |
| Nothing counts at all, and no drive encoder says that the wheels roll (checked in autos) | After 18 in. The robot may be pushing a wall. |

In an auto, the drive stops, the Driver Station shows `POSE LOST` and the reason, and the auto ends with an error. It does not go on by itself when the sensor answers again, because the robot moved while nobody measured it.

In TeleOp, the robot keeps driving, but robot-centric. It stays field-centric while the heading is still measured: a Pinpoint with a missing wheel has its own gyro, and dead wheels or drive encoders that fail leave the hub IMU. Press the reset heading button to try the sensor again: when it answers, the robot's heading at that moment is forward.

Good to know:

- A robot that stands still never loses its pose. An auto on blocks does: the wheels roll and the pose stands still, so it stops after 12 to 18 in of wheel travel. An auto that pushes against a wall with spinning wheels stops for the same reason.
- Before the check notices a dead wheel, the robot can drive a few feet the wrong way. Roll the robot by hand before each match and watch the pose.
- A wheel is only judged when the auto asks it to roll. A dead sideways wheel is not noticed while the auto drives straight ahead, and on a tank drive it is never noticed.
- With an odometry sensor or dead wheels, motion slower than 8 in/s, or a leg shorter than 12 in, is not judged. The auto then ends normally, although the robot may stand in the wrong place, and TeleOp gets the wrong position. In our simulation, a dead wheel made a leg of 4 in up to 14 in long, 6 in up to 22 in, and 8 in up to 31 in. The Driver Station does not say so, because a robot that friction or another robot holds looks the same. When a wheel did not count at the end of an auto, the Kinetic log may have a warning. It can be missing after a leg of about 6 in or less, and a healthy robot that was pushed or stood still can get it too. With `driveEncoders`, slow and short autos are judged too.
- Without drive encoders, the code cannot tell a robot that pushes a wall from a robot with a dead wheel. It stops the auto in both cases. Drive encoders help with a Pinpoint or an OTOS. With dead wheels they are not used, because dead wheels often take their ports.
- "Counts the wrong way" can also mean that the drive motors turn the wrong way. Check both. In our simulation, another robot that pushed yours for about half a second or longer could cause it too. Then nothing is broken: roll the robot by hand and watch the pose before you change a direction.
- These checks were tested on a laptop with the SDK's own sensor drivers, not with a real sensor. Test them on your robot, on blocks: start an auto and unplug the sensor. Keep hands away from the wheels.

## Upgrade to an odometry sensor

A Pinpoint, an OTOS, or dead wheels do not slip with the drive wheels, so they are better for autos.

1. Mount the sensor, plug it in, and give it its name from [Configuration names](#configuration-names).
2. Set `Localizer.TYPE` to `pinpoint`, `otos`, `deadWheels3`, or `deadWheels2`. For a Pinpoint or dead wheels, set `Setup.ODOMETRY_POD` too.
3. Deploy, press INIT, and read the Setup report.
4. Run the localizer's steps in Drive Tuning. See [TUNING.md](TUNING.md).
