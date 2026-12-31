# Controls

Every button comes from `RobotConstants.Controls`. To move an action to another button, change its constant and redeploy. The TeleOp code holds no button of its own. The table below shows the shipped buttons, so update it when you change one: your drivers read it.

## Constants

| Constant | Default | Gamepad | What it does |
|---|---|---|---|
| `STICK_DEADBAND` | `0.05` | Both | Stick readings closer to center than this count as zero. |
| `TRIGGER_THRESHOLD` | `0.5` | Both | A trigger counts as pressed past this reading. |
| `DRIVER_SLOW_MODE` | `RIGHT_TRIGGER` | Driver | Held: drive and turn powers are multiplied by `Drive.SLOW_MODE_SCALE`. |
| `DRIVER_RESET_HEADING` | `BACK` | Driver | Pressed: the robot's current heading becomes forward for field-centric drive. |
| `DRIVER_TOGGLE_FIELD_CENTRIC` | `LEFT_STICK_BUTTON` | Driver | Pressed: switches between field-centric and robot-centric drive. |
| `OPERATOR_GAMEPAD` | `2` | Operator | Which gamepad the operator's buttons are on: 2, or 1 when one person drives and operates. |
| `OPERATOR_INTAKE` | `RIGHT_BUMPER` | Operator | Pressed: the superstructure goes to its intake state. |
| `OPERATOR_EJECT` | `LEFT_BUMPER` | Operator | Held: the superstructure ejects the held game piece. On release it goes back to stow. |
| `OPERATOR_SCORE` | `Y` | Operator | Pressed: the superstructure goes to its score state. |
| `OPERATOR_STOW` | `A` | Operator | Pressed: the superstructure goes to its stow state. |
| `OPERATOR_REHOME` | `DPAD_DOWN` | Operator | Held for 1 second: every mechanism stops, then the lift and arm move down to find zero again. A short press does nothing. |
| `OPERATOR_TURRET_ZERO` | `DPAD_UP` | Operator | Held for 1 second in TeleOp: "the turret faces forward now". That sets its zero again. It works only while the turret stands still. A short press does nothing. A zero set at the wrong angle is worse than a turret that is off. |

A button is one of `NONE`, `A`, `B`, `X`, `Y`, `DPAD_UP`, `DPAD_DOWN`, `DPAD_LEFT`, `DPAD_RIGHT`, `LEFT_BUMPER`, `RIGHT_BUMPER`, `LEFT_TRIGGER`, `RIGHT_TRIGGER`, `LEFT_STICK_BUTTON`, `RIGHT_STICK_BUTTON`, `BACK`, or `START`. `NONE` leaves an action unbound. Without a `DRIVER_RESET_HEADING` button, a position sensor that dropped out is not tried again before the next INIT. The names follow the fields of the SDK's `Gamepad` class.

## Driving

The driver is always gamepad 1.

| Control | Action |
|---|---|
| Left stick, forward and back | Drive forward and back. |
| Left stick, left and right | Strafe left and right (mecanum and X-drive only). |
| Right stick, left and right | Turn. |

The speed caps are `Drive.TELEOP_DRIVE_SPEED` (1.0) and `Drive.TELEOP_TURN_SPEED` (0.8), and slow mode multiplies both by `Drive.SLOW_MODE_SCALE` (0.4).

**Field-centric and robot-centric.** `Drive.FIELD_CENTRIC` picks the mode TeleOp starts in. The driver's toggle button, or the Drive mode card in the Kinetic app, changes it, and the choice lasts until the Robot Controller app restarts. A tank drive has no sideways motion, so it ignores the left stick's sideways movement and always drives robot-centric.

**Which way is forward.** When an Auto just ran, its final pose carries over (see [From the Auto to TeleOp](AUTOS.md#from-the-auto-to-teleop)), and forward is away from the alliance's wall. Otherwise the robot's heading at START is forward, so point the robot away from the drivers before START, or press the reset heading button. When the position sensor drops out and the heading is lost, the robot drives robot-centric. Press the reset heading button to try the sensor again: when it answers, the robot's heading at that moment is forward, and the drive is field-centric again. If the `Drive` line asks for it, let go of the left stick once. Without that, the robot could suddenly go another way. If the line stays after that, the stick does not rest at its center: point the robot away from the drivers and press the reset heading button. After the match, raise `STICK_DEADBAND` above the value at which the stick rests.

## Operating

> **STOP**: before the first **TeleOp** or **Auto** START with a lift or an arm turned on, pass **Check** on Kinetic's Mechanisms page (a nudge up must go up), press **Preview the changes** and then **Write the values** on the **Save** step (or type the directions that its Devices step shows into `RobotConstants`), then build and deploy. Passing Check alone does not change your code. If it still goes up at START, press STOP and flip that constant. If that changes nothing, the robot keeps an older value of it: press **Revert** for that constant on Kinetic's Tunables page. See [Homing](TUNING.md#homing-the-lift-and-the-arm-move-down-at-start).

| Button | Superstructure state | What the example mechanisms do |
|---|---|---|
| `OPERATOR_INTAKE` | `INTAKE` | The lift and arm go to their intake setpoints, the turret faces forward, the intake runs in, and the claw opens. It goes to `STOW` by itself once the intake's sensor sees a game piece. |
| `OPERATOR_SCORE` | `SCORE` | The lift and arm go to their score setpoints and the flywheel spins up. Once everything is at its target, the claw opens. Without a claw nothing lets go of the piece: put your own release (a feeder, a kicker) in `Superstructure.release()`. |
| `OPERATOR_STOW` | `STOW` | The lift and arm go to stow, the turret faces forward, the flywheel stops, the intake holds a piece it has, and the claw closes. |
| `OPERATOR_EJECT` (held) | `EJECT` | The intake runs out and the claw opens. Releasing the button stows. |
| `OPERATOR_REHOME` | `IDLE` | Hold the button for 1 second, so an accidental press cannot lower a raised lift. During INIT, holding it sets the turret's zero instead. Everything stops. Then the lift and the arm move down to their bottom stops to find zero, and an arm can come down fast. It also switches a mechanism on again after a problem. The turret then still needs its zero, unless only its code failed. Keep hands away. |
| `OPERATOR_TURRET_ZERO` | Stays the same | For a turret that switched itself off. When it faces forward and stands still, hold the button for 1 second. In a match, press it only when you see that the turret faces forward. A zero set at the wrong angle is worse than a turret that is off. Outside a match, turn it by hand first and let go. The `Turret zero` line says for 5 seconds whether the zero was set. A turret that is not switched off refuses more than 30 degrees from the zero that INIT gave it, or that the first press gave it after it was switched off. The turret turns again at the next button that moves it. |

A mechanism that is off (`ENABLED` is false, or its device was missing) is skipped. The rows describe the shipped example. The table in `Superstructure.java` is the one to change for your game.

**When the Driver Station shows `Hub problem`.** That hub does not answer, so the code cannot read or control anything on it. A hub without power has its motors off. With only a loose data cable, the motors can go on with their last power for up to about 3 seconds: press STOP, and keep hands away. Then check its power cable and its data cable. When it answers again, the lift and the arm may move down to find zero again, an arm maybe fast (the `Mechanism note` line says so), and then go back up to their last goal by themselves: keep hands away.

**When the Driver Station shows `Mechanism problem`.** That mechanism is switched off, and the line says why. The others keep working. SCORE does not release the piece while a mechanism it needs is off; use eject. After you fixed the cause, hold `OPERATOR_REHOME` for 1 second. For the turret, turn it to face forward, let go, and hold `OPERATOR_TURRET_ZERO` for 1 second. A zero set at the wrong angle is worse than a turret that is off. See [When a mechanism switches itself off](TUNING.md#when-a-mechanism-switches-itself-off).

**When the Driver Station shows `Mechanism note`.** A mechanism homes again, or it stopped before its goal. One that homes again moves down (an arm maybe fast) and then goes back up to its last goal by itself, so keep hands away until it stands still. When it stopped before its goal, its encoder stands still, and the motor only holds the weight. It tries again by itself a few times, and when you press the button again. After three failed tries in a row, the same button does not start another push. A button for the other direction still does. Check its encoder cable first, then whether something blocks it. Then rehome or press INIT again. A turret needs more, as its line says: press STOP, turn it to face forward, press INIT, and hold `OPERATOR_REHOME` for 1 second. If a button for the other direction turned the turret in a match and it now points the wrong way, its encoder missed a part of the way, and no message says so. Do not use it, and set its zero after the match.

## The indicator light

With a light named `led` in the configuration, it shows what the robot does. When several are true, the lowest row in this table wins.

| Light | Meaning |
|---|---|
| White | INIT: ready for START. |
| Red or blue | Running, for that alliance. |
| Yellow, blinks 2 times a second | The intake is looking for a piece. |
| Green | The robot holds a piece (with a piece sensor). |
| Green, blinks 4 times a second | SCORE is ready: every mechanism is at its target. |
| Red, blinks 5 times a second | Something is wrong. Read the Driver Station: a mechanism or the camera is off, a hub does not answer, or the pose is lost. |

Change the colors in `util/LedSignals.java`.

## One gamepad for both jobs

Set `Controls.OPERATOR_GAMEPAD` to 1 and the operator's buttons move to gamepad 1. The gamepad is chosen once, at INIT.

With one gamepad, an operator button that is also a driver button would run both actions at once. The INIT report prints a warning for each pair. If `OPERATOR_INTAKE` were also set to `RIGHT_TRIGGER`, it would read:

```
warn: Controls.OPERATOR_GAMEPAD = 1: OPERATOR_INTAKE and DRIVER_SLOW_MODE are both RIGHT_TRIGGER on gamepad 1.
```

The warning does not stop INIT. Change one of the two constants to fix it. The shipped defaults do not collide, so changing only `OPERATOR_GAMEPAD` is safe. `NONE` never collides.
