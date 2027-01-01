# Competition and match day

Kinetic is a practice, test-day, and pit tool. It is not allowed to run during matches.

## The rules

The rules below come from the FIRST Tech Challenge Competition Manual. Rule numbers and wording can change between seasons, so read the current [Competition Manual](https://ftc-resources.firstinspires.org/ftc/game/manual) before every event. The Kinetic [Match rules](https://github.com/XrxcGH/Kinetic-Dashboard/blob/main/docs/controllers.md#match-rules) section quotes R704 and R904 in full.

| Rule | What it means for this robot |
|---|---|
| G403 | Nothing on the robot may move under power between AUTO and TELEOP. |
| R704 | Only the Robot Controller and the Driver Station may use the robot's Wi-Fi network during a match. Programming laptops must be disconnected from it. Robot control, debugging data, and telemetry may go to and from the robot only through the Driver Station app. Third-party logging and streaming tools are not allowed, and neither is a continuous video stream. |
| R904 | During a match, the only wireless link to, from, or within the operator console is between the Robot Controller app and the Driver Station app. Gamepads must be plugged into the Driver Station with a cable. |

Because of R704, Kinetic has a competition mode that turns its server off on the robot. This template works the same with it on.

## What competition mode does

| While it is on | Still works |
|---|---|
| The Kinetic server on the robot is stopped, so port 5810 is closed. A connected laptop is told first and then disconnected. | Your OpModes and the Driver Station, unchanged. Telemetry goes only to the Driver Station. |
| Every Kinetic call in the code does nothing, so nothing is sent to the app. That includes the `Setup/` topics. | Tunable constants take the value in the code, plus any value you kept on the robot. |
| The app does not connect to the robot, and Drive Tuning and the Mechanisms page send nothing. | The log lines, which are written to the robot's log file for reading after the match. |

TeleOp and Auto need nothing from Kinetic to run. The INIT report is Driver Station telemetry, so it shows in competition mode as well.

## Before an event

1. Write the values you keep into the code. On the Tunables page, filter by **Saved on robot**, press **Write to code** for the ones you want, and **Revert** the rest. A value saved on the robot still applies in competition mode, so a forgotten one would surprise you. See [TUNING.md](TUNING.md#live-tuning).
2. Save your autos to the project and deploy ([AUTOS.md](AUTOS.md#files)), so the code in Git is what runs.
3. Run the pre-match self-check, and fix anything it finds. It is a checklist of its own, not a part of [TEST_DAY.md](TEST_DAY.md): Kinetic's Test Day page makes it for you.
4. Turn on competition mode on the robot and on every laptop the team brings.

### Turn it on

| Where | How |
|---|---|
| The robot | On the Driver Station, INIT the OpMode **Kinetic Competition Mode** (group Kinetic), read the state it shows, and press START. It lasts until you run the same OpMode again. |
| The robot, from a laptop | While Kinetic is connected, turn on **Competition mode** in Settings, under Network. The app tells the robot, then disconnects. |
| The laptop | The same switch in Settings, under Network. While it is on, the app does not connect to the robot, and a banner says so. |

Before you leave the pit, INIT **Kinetic Competition Mode** again and check that it reads `ON (Kinetic is off)`, then stop it without pressing START, since START switches it. See [At competitions](https://github.com/XrxcGH/Kinetic-Dashboard/blob/main/docs/getting-started.md#at-competitions) for every way to turn it on and off.

## At the field

- After you turn the robot on, and before the first INIT, lower the lift and the arm, and point the turret forward: the first INIT makes that angle 0 degrees. During INIT, check the `Turret` line. A turret that starts at another angle turns to wrong angles for the whole match.
- Pick the auto and alliance with gamepad 1 during INIT: D-pad down and up step through the autos, X picks blue, and B picks red. See [Picking an auto at the Driver Station](AUTOS.md#picking-an-auto-at-the-driver-station).
- Read the `Auto` and `Alliance` lines on the Driver Station before the match starts.
- When the Auto ends, the Driver Station selects **TeleOp** by itself. Check that it did, then press INIT within the transition period after the Auto ends. Press START only when TELEOP begins: the lift and the arm can home at START, and G403 allows no powered movement before that. The Auto's final pose carries over to TeleOp ([From the Auto to TeleOp](AUTOS.md#from-the-auto-to-teleop)).
- Keep the laptop off the robot's Wi-Fi network and unplugged from it during matches. Use the Driver Station for everything.

## After the event

Run **Kinetic Competition Mode** once more to turn it off, and turn off the setting in the app. Kinetic's log lines from the matches are in the robot's log file, `robotControllerLog.txt`.
