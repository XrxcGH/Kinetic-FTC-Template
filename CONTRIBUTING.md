# Contributing to the Kinetic FTC Template

Thank you for helping. This repository is a starter robot project that FTC teams copy to begin their own code, so a change here reaches every team that starts from it. Keep it simple enough for a new team to read, and generic enough for any robot.

Using the template for your own team? You do not need this file. Start with [docs/START_HERE.md](docs/START_HERE.md).

## Before you start

- Read the [Code of Conduct](CODE_OF_CONDUCT.md).
- For anything larger than a small fix, open an issue first so we can agree on the change.
- Report security problems, and anything that makes a robot move when it should not, privately as [SECURITY.md](SECURITY.md) says, never in a public issue.

## Set up

You need Android Studio (it brings the Android SDK and the Java the build uses), or a JDK 17 and the Android SDK for the command line. From the repository root:

```sh
./gradlew :TeamCode:assembleDebug        # build the robot app
./gradlew :TeamCode:testDebugUnitTest    # run the unit tests, no robot needed
```

On Windows, use `gradlew.bat` instead of `./gradlew`. The Build workflow runs both on every push and pull request.

## Rules for changes

- **Keep the build and the unit tests passing**, and add or update tests with the change.
- **One constants file.** Everything a team changes stays in `RobotConstants.java`, and mechanisms read only `RobotConstants`.
- **Off until switched on.** A new example mechanism has an `ENABLED` switch that starts off, and an enabled mechanism whose device is missing stays off instead of stopping INIT.
- **Any FTC team.** No team's names, numbers, or robot data: the template ships placeholders.
- **Leave the parts that come from elsewhere alone.** `FtcRobotController` is FIRST's SDK as FIRST ships it. The Kinetic library in `TeamCode/src/main/java/com/kinetic`, `TeamCode/kinetic.gradle`, and `TeamCode/libs/kinetic-testkit.jar` come from [Kinetic](https://github.com/XrxcGH/Kinetic-Dashboard); change them there.
- **Words follow the house style:** American English, the Oxford comma, no exclamation points, and no em or en dashes, in the guides, the comments, and the text the Driver Station shows.
- **Update the guides.** A change a team can see updates its page in [`docs/`](docs/) and adds a line under **Unreleased** at the top of [`docs/changelog.md`](docs/changelog.md) (add the heading if it is not there yet).

## Pull requests

The maintainer, Eric Dean, reviews every pull request. Pull requests merge with a merge commit only (squash and rebase merging are off), so your commits stay in the history as you wrote them: keep them few, and group related changes into one commit. `main` always builds, and every release is tagged on it.

## Commit messages

One line, `KEYWORD: Sentence-case summary`, with no period at the end. The summary says what a team sees, not how the code changed. The keywords:

| Keyword | Use it for |
|---|---|
| `ADD` | Something new: a mechanism, a preset, a guide, or a file |
| `UPDATE` | A change to something that exists, or a dependency |
| `FIX` | A bug fix |
| `DOCS` | Documentation only |
| `TEST` | Tests only |
| `BUILD` | The build or CI |
| `REMOVE` | Deleting a feature, a file, or an option |
| `MERGE` | A merge commit: `MERGE: <branch> into <branch>` |

For example: `ADD: REV FTC Starter Kit chassis preset (tank on the kit's HD Hex 20:1 UltraPlanetary drive motors)`.

## Sign your work (DCO)

This template uses the [Developer Certificate of Origin](https://developercertificate.org/) instead of a contributor license agreement. Every commit in a pull request from an outside contributor must carry a sign-off line:

```
Signed-off-by: Your Name <your email address>
```

`git commit -s` adds it from your git settings. A check on each pull request confirms it. If the check fails, run `git commit --amend -s` for the last commit (or `git rebase --signoff main` for every commit on your branch), then push again with `git push --force-with-lease`.

By signing off, you certify that you wrote the change or have the right to submit it under the license of the files you changed: the Apache License 2.0 for the template's own code ([LICENSE-TEMPLATE](LICENSE-TEMPLATE)), and FIRST's license for the FTC SDK ([LICENSE](LICENSE)).
