# Hardware

Every device the code uses has a name in the Driver Station configuration, and the code finds each device by that name. The names below are the ones in `RobotConstants.Hardware`. A name in the active configuration must match its constant exactly: capitals and spaces count.

To rename a device, change either side: the name in the configuration, or the string in `RobotConstants.Hardware`. Nothing else in the code holds a device name. The unit test `DocsHardwareTableTest` fails when the table below and `RobotConstants.Hardware` disagree, so update both together.

## Configuration names

| Constant | Name | Device | Needed when |
|---|---|---|---|
| `FRONT_LEFT` | `frontLeft` | Front left drive motor | Always. A tank drive uses this as the left side. |
| `FRONT_RIGHT` | `frontRight` | Front right drive motor | Always. A tank drive uses this as the right side. |
| `BACK_LEFT` | `backLeft` | Back left drive motor | Mecanum and X-drive. A tank drive may add it as a second left motor. |
| `BACK_RIGHT` | `backRight` | Back right drive motor | Mecanum and X-drive. A tank drive may add it as a second right motor. |
| `IMU` | `imu` | The Control Hub's built-in IMU | `Localizer.TYPE` is `deadWheels2`, which takes its heading from it. |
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
| `INTAKE_SENSOR` | `intakeSensor` | Game piece distance sensor | The intake is enabled and `Mechanisms.Intake.HAS_SENSOR` is true. |
| `CLAW` | `claw` | Claw servo | `Mechanisms.Claw.ENABLED` is true. |
| `LED` | `led` | Indicator light on a servo port | Optional. Without it the light stays off and the robot runs. |

A device that no enabled part uses does not have to be in the configuration. A dead-wheel encoder is read through a motor port: name the port after the encoder, or name the motor on that port.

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

## Kit presets

Kinetic's New project dialog can apply a kit preset. It writes the lines below once, as plain values, into `RobotConstants` and `kinetic.project.json`. Nothing reads a preset while the robot runs, so a team may edit any line afterwards, and the edit stays. The lines can also be copied by hand. The presets live in `kinetic.template.json`, under `tiers` and `chassisPresets`.

A tier says which sensors the team owns. It never turns a feature on: vision stays off until `Vision.ENABLED` is true.

| Constant | `starter` | `standard` | `advanced` |
|---|---|---|---|
| `Localizer.TYPE` | `driveEncoders` | `pinpoint` | `pinpoint` |
| `Vision.BACKEND` | `webcam` | `webcam` | `limelight` |

With `driveEncoders`, the heading comes from the hub IMU named `imu`. With `pinpoint` and no Pinpoint in the configuration, INIT stops and says so; the robot never switches to another localizer on its own.

A chassis preset sets the drivetrain and the drive motor of a starter kit's robot. It writes ids only, never a measurement: measure the wheels and type `Drive.WHEEL_DIAMETER_IN`.

| Preset | `robot.drivetrain` | `Setup.DRIVE_MOTOR` |
|---|---|---|
| `gobilda-starter` | `tank` | `gobilda-5203-312` |
| `rev-starter` | `tank` | `rev-hd-hex-up-20` |
