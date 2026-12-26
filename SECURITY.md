# Security

## Reporting a problem

Please report security problems privately, not in a public issue. Use GitHub's private vulnerability reporting on this repository: open the [Security tab](https://github.com/XrxcGH/Kinetic-FTC-Template/security) and choose **Report a vulnerability**. We aim to reply within 7 days.

**Safety comes first.** If the template can make a robot move when it should not (a mechanism that runs while switched off, a motor that keeps going after STOP, or an auto that ignores the Driver Station), say so in the first line of the report. Those reports are handled before any other.

Report the same way if you find private data in the repository or its history, such as an email address, a person's contact details, or a team's private data.

Some parts of this project come from elsewhere, and their problems go to their makers: the Kinetic robot library and the Kinetic app to [Kinetic](https://github.com/XrxcGH/Kinetic-Dashboard/security), and the FTC SDK (`FtcRobotController`) to FIRST.

## What the template is built to resist

The template is robot code that teams copy and change. Its threat model:

- **Nothing runs until you switch it on.** Every example mechanism is off until you set its `ENABLED` switch, and a disabled mechanism is never built. An enabled mechanism whose device is missing logs one plain line and stays off.
- **It runs the same in competition mode.** With Kinetic's competition mode on, the Kinetic server on the robot is stopped and every Kinetic call does nothing. TeleOp, Auto, and the INIT report need nothing from Kinetic.
- **The robot's network is the boundary.** While competition mode is off, the bundled Kinetic server has no password of its own: anyone who has joined the robot's Wi-Fi can do what the Kinetic app does. **They can start and stop OpModes, drive with a laptop gamepad, and run motor tests, so they can make the robot move.** They can read its values and change its tunable constants. They can also download the source code that is running (`/api/source.zip`) and read the build record (`/api/build`). The record holds the Git commit, branch, and last commit message, the build time, the project folder's name, and the user name and computer name of the laptop that built it. Set your own Wi-Fi password on the robot, keep it private, and turn competition mode on when other teams are near.
- **Known dependencies only.** Gradle downloads the FTC SDK and AndroidX from the versions in `build.dependencies.gradle`. The Kinetic library is in the repository as source, and its test kit is one file in `TeamCode/libs`.
- **No team data and no secrets.** The template ships placeholders, and no keys or passwords. The Build workflow reads the repository and writes nothing.

## Supported versions

Only the newest version gets fixes, and they reach the `main` branch first. The version number is in `TeamCode/src/main/assets/kinetic/kinetic.template.json`. Version 1.0.0 gets no fixes: use 1.1.0 or newer. A team's copy does not update itself: read [docs/changelog.md](docs/changelog.md), then follow [Updating your copy](README.md#updating-your-copy).
