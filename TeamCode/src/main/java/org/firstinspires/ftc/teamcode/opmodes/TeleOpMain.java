// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.Kinetic;
import com.kinetic.auto.KineticCommands;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.PoseHandoff;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.Superstructure;
import org.firstinspires.ftc.teamcode.hardware.SetupReport;
import org.firstinspires.ftc.teamcode.subsystems.drive.Drive;
import org.firstinspires.ftc.teamcode.subsystems.drive.TankDrive;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.util.GamepadEdges;

import java.util.Locale;

/**
 * The driver-controlled period. Gamepad 1 drives (field-centric by default, with slow mode); gamepad 2 runs the
 * {@link Superstructure}, or gamepad 1 too when {@code RobotConstants.Controls.OPERATOR_GAMEPAD} is 1 (one person
 * drives and operates). Every button comes from {@code RobotConstants.Controls} (docs/CONTROLS.md lists them):
 * <ul>
 *   <li>Driver: left stick drives, right stick x turns; {@code DRIVER_SLOW_MODE} held is slow mode;
 *       {@code DRIVER_RESET_HEADING} makes the robot's current heading forward; {@code DRIVER_TOGGLE_FIELD_CENTRIC}
 *       switches between field-centric and robot-centric driving. A tank drive uses the left stick's y only and
 *       always drives robot-centric.</li>
 *   <li>Operator: {@code OPERATOR_INTAKE} intakes, {@code OPERATOR_SCORE} scores, {@code OPERATOR_STOW} stows,
 *       {@code OPERATOR_EJECT} ejects while held (stow on release), and {@code OPERATOR_REHOME}, held for a
 *       second, moves the lift and the arm down to find zero again. {@code OPERATOR_TURRET_ZERO}, held for a second,
 *       says that the turret faces forward now.</li>
 * </ul>
 *
 * <p>The drive mode and field "forward" come from the Kinetic library, so the driver's buttons and the app's Drive mode
 * card agree: {@code Kinetic.driveMode} (starting from {@code RobotConstants.Drive.FIELD_CENTRIC} until the driver or
 * the app picks a mode, which lasts until the Robot Controller app restarts), {@code Kinetic.toggleDriveMode},
 * {@code Kinetic.resetHeading}, and {@code Kinetic.driveHeading}. Field "forward" is away from the alliance's wall
 * ({@code Kinetic.alliance()}) when the pose came from the Auto ({@link PoseHandoff}); otherwise the
 * robot's heading at START is forward, so point the robot away from the drivers before START, or press reset heading.
 *
 * <p>During INIT the Driver Station shows the INIT report: the Setup section (what each hardware choice gives, and
 * its warnings) and each device's status. A drive or localizer problem stops INIT with the whole list instead.
 *
 * <p>Each loop: the button edges, then {@link Robot#update()} (every sensor read once), then the drive and the
 * superstructure commands, which the next update sends to the mechanisms. No mechanism moves during INIT.
 */
@TeleOp(name = "TeleOp")
public class TeleOpMain extends OpMode {
    /** Rehoming moves a raised lift down, so the button must be held this long (seconds): a short press does nothing. */
    static final double REHOME_HOLD_S = 1;

    private Robot robot;
    private GamepadEdges driver;
    private GamepadEdges operator;
    /** The pose the Auto handed over, {x, y, headingRad}, when {@link #handedOff}. */
    private final double[] handoff = new double[3];
    private boolean handedOff;
    /** True once the Auto's pose was set during INIT. */
    private boolean poseSet;
    /** True while field-centric forward follows the field, not a heading the driver chose. */
    private boolean forwardIsField;
    private double turnAtReset;
    /** The heading that "forward" pointed to in the last loop, and the alliance then. */
    private double forwardRad = Double.NaN;
    private String forwardAlliance;
    private Kinetic.DriveMode mode = Kinetic.DriveMode.ROBOT;
    /** After a lost heading, the drive stays robot-centric until a change to field-centric cannot surprise the driver. */
    private boolean waitForStick;
    /** What became of the last press of the turret's zero button. */
    private String turretZero;
    /** When that line goes away again, and how long it is shown (seconds). */
    private double turretZeroUntilS;
    private static final double SHOW_S = 5;
    /** When INIT was pressed, and how long an INIT at least gives the position sensor to answer (seconds). */
    private double initAtS;
    private static final double SENSOR_S = 0.5;

    @Override
    public void init() {
        robot = Robot.create(hardwareMap);
        driver = new GamepadEdges(gamepad1);
        operator = new GamepadEdges(operatorGamepad(gamepad1, gamepad2));
        initAtS = KineticCommands.nowS();
        handedOff = PoseHandoff.take(initAtS, handoff);
        forwardIsField = handedOff;
        mode = Kinetic.driveMode(defaultMode());
        addTelemetry();
    }

    /** The robot as built, or null; for the unit tests. */
    Robot builtRobot() {
        return robot;
    }

    @Override
    public void init_loop() {
        driver.update();
        operator.update();
        robot.update();
        zeroTurret(operator, robot);
        if (handedOff && !poseSet && !robot.localizer().poseLost()) {
            // set now, not at START, so the localizer counts a robot that is moved during INIT
            robot.setPose(handoff[0], handoff[1], handoff[2]);
            poseSet = true;
        }
        if (poseSet) watchForward(robot.driveHeadingRad() - visionTurnSinceReset()); // the app can reset it in INIT too
        mode = Kinetic.driveMode(defaultMode());
        addTelemetry();
    }

    @Override
    public void start() {
        driver.reset();
        operator.reset();
        if (!poseSet) startPose(robot, handedOff, handoff);
        PoseHandoff.clear(); // from now on it is old; before START, the driver may press INIT once more
        if (!handedOff) turnAtReset = robot.visionTurnRad();
        robot.start(RobotState.Mode.TELEOP);
    }

    @Override
    public void loop() {
        driver.update();
        operator.update();
        robot.update();
        findPoseAgain(driver, robot);
        if (driver.pressed(RobotConstants.Controls.DRIVER_RESET_HEADING)) {
            forwardIsField = false;
            turnAtReset = robot.visionTurnRad();
        }
        double heading = robot.driveHeadingRad() - visionTurnSinceReset();
        watchForward(heading);
        if (robot.localizer().headingLost()) waitForStick = true;
        else if (stickIsLetGo() || forwardIsTheRobotsFront(heading)) waitForStick = false;
        mode = drive(driver, robot.drive(), waitForStick, heading, gamepad1.left_stick_x,
                gamepad1.left_stick_y, gamepad1.right_stick_x);
        operate(operator, robot.superstructure());
        if (robot.turret() != null) turretFacesForward();
        addTelemetry();
    }

    @Override
    public void stop() {
        // after START nothing is saved any more, so this changes nothing
        boolean neverSet = handedOff && !poseSet && KineticCommands.nowS() - initAtS > SENSOR_S; // the sensor never answered
        if (neverSet || poseSet && robot.localizer().poseLost()) {
            PoseHandoff.clear(); // nobody knows how the robot was turned since then: the next INIT uses the heading at START
        } else if (poseSet) {
            RobotState s = robot.state();
            PoseHandoff.moved(s.x, s.y, s.headingRad);
        }
        if (robot != null) robot.stop();
    }

    /** The left stick is very near its center, or the drive reads it as zero. */
    private boolean stickIsLetGo() {
        double x = Math.abs(gamepad1.left_stick_x), y = Math.abs(gamepad1.left_stick_y);
        return Math.hypot(x, y) <= 0.1 || Math.max(x, y) <= RobotConstants.Controls.STICK_DEADBAND;
    }

    /** Within 10 degrees, field-centric and robot-centric go the same way, as after the reset heading button. */
    private static boolean forwardIsTheRobotsFront(double headingRad) {
        return Math.abs(Kinetic.Units.wrapRadians(Kinetic.driveHeading(headingRad))) < Math.toRadians(10);
    }

    /**
     * When the driver chose forward (START without an Auto, or the reset-heading button), a camera fix that turns the pose
     * must not turn "forward" with it: this is how far the fixes turned it since. When forward follows the field (the
     * pose came from the Auto), a fix makes it better, so it is 0.
     */
    private double visionTurnSinceReset() {
        return forwardIsField ? 0 : robot.visionTurnRad() - turnAtReset;
    }

    /**
     * The app has a reset heading button too, and only the library sees it. So when "forward" changed while the alliance
     * did not, the driver chose it, and it must no longer follow the field.
     */
    private void watchForward(double headingRad) {
        double now = Kinetic.Units.wrapRadians(headingRad - Kinetic.driveHeading(headingRad));
        String alliance = Kinetic.alliance();
        boolean sameAlliance = alliance == null ? forwardAlliance == null : alliance.equals(forwardAlliance);
        if (forwardIsField && sameAlliance && Math.abs(Kinetic.Units.wrapRadians(now - forwardRad)) > 1e-6) {
            forwardIsField = false;
            turnAtReset = robot.visionTurnRad();
        }
        forwardRad = now;
        forwardAlliance = alliance;
    }

    /**
     * The pose at START: the Auto's pose when it handed one over (field "forward" then follows the alliance), else a
     * heading reset, so the robot's heading at START is forward (the localizer's heading starts at zero, which is not
     * in the field frame).
     */
    static void startPose(Robot robot, boolean handedOff, double[] pose) {
        if (handedOff) robot.setPose(pose[0], pose[1], pose[2]);
        else Kinetic.resetHeading();
    }

    /**
     * After the pose was lost, the reset-heading button also sets the pose to the last known one, which gives the sensor
     * a new chance: when it answers again, field-centric driving comes back with the robot's heading now as forward.
     */
    static void findPoseAgain(GamepadEdges driver, Robot robot) {
        if (!driver.pressed(RobotConstants.Controls.DRIVER_RESET_HEADING) || !robot.localizer().poseLost()) return;
        RobotState s = robot.state();
        boolean known = robot.vision().poseKnown();
        robot.setPose(s.x, s.y, s.headingRad);
        if (!known) robot.vision().poseUnknown(); // the same pose again is not a place on the field
    }

    /**
     * The driver's controls: the reset-heading and drive-mode buttons, then the sticks (forward and left positive,
     * turning counterclockwise positive), with slow mode while its button is held; returns the drive mode used. The
     * stick values are the SDK's: y reads negative when pushed up and x reads positive when pushed right.
     * {@code headingRad} is the robot's heading in Kinetic's field frame ({@link Robot#driveHeadingRad()}; radians,
     * counterclockwise positive). While {@code headingLost}, field-centric would drive the wrong way, so it drives
     * robot-centric whatever the mode is.
     */
    static Kinetic.DriveMode drive(GamepadEdges driver, Drive drive, boolean headingLost, double headingRad,
            double leftX, double leftY, double rightX) {
        if (driver.pressed(RobotConstants.Controls.DRIVER_RESET_HEADING)) Kinetic.resetHeading();
        Kinetic.DriveMode mode = Kinetic.driveMode(defaultMode());
        if (driver.pressed(RobotConstants.Controls.DRIVER_TOGGLE_FIELD_CENTRIC)) mode = Kinetic.toggleDriveMode();
        double fieldHeading = Kinetic.driveHeading(headingRad);
        boolean slow = driver.held(RobotConstants.Controls.DRIVER_SLOW_MODE);
        if (mode == Kinetic.DriveMode.FIELD && !headingLost) drive.driveFieldCentric(-leftY, -leftX, -rightX, slow, fieldHeading);
        else drive.drive(-leftY, -leftX, -rightX, slow);
        return mode;
    }

    /**
     * The operator's gamepad: {@code gamepad1} when {@code RobotConstants.Controls.OPERATOR_GAMEPAD} is 1 (the driver's
     * own, for one person driving and operating), otherwise {@code gamepad2}. Read once, at INIT.
     */
    static <T> T operatorGamepad(T gamepad1, T gamepad2) {
        return RobotConstants.Controls.OPERATOR_GAMEPAD == 1 ? gamepad1 : gamepad2;
    }

    /** The drive mode until the driver or the app picks one: {@code RobotConstants.Drive.FIELD_CENTRIC}. */
    static Kinetic.DriveMode defaultMode() {
        return RobotConstants.Drive.FIELD_CENTRIC ? Kinetic.DriveMode.FIELD : Kinetic.DriveMode.ROBOT;
    }

    /** The operator's controls: one press per superstructure command; eject runs while held, rehome needs a long press. */
    static void operate(GamepadEdges operator, Superstructure superstructure) {
        if (operator.pressed(RobotConstants.Controls.OPERATOR_INTAKE)) superstructure.intake();
        if (operator.pressed(RobotConstants.Controls.OPERATOR_SCORE)) superstructure.score();
        if (operator.pressed(RobotConstants.Controls.OPERATOR_STOW)) superstructure.stow();
        if (operator.longPressed(RobotConstants.Controls.OPERATOR_REHOME, REHOME_HOLD_S)) superstructure.rehome();
        if (operator.pressed(RobotConstants.Controls.OPERATOR_EJECT)) superstructure.eject();
        if (operator.released(RobotConstants.Controls.OPERATOR_EJECT)
                && superstructure.state() == Superstructure.State.EJECT) {
            superstructure.stow();
        }
    }

    /** During INIT, the rehome button (held) makes the turret's angle now 0 degrees. Nothing moves. */
    static void zeroTurret(GamepadEdges operator, Robot robot) {
        if (robot.turret() != null && operator.longPressed(RobotConstants.Controls.OPERATOR_REHOME, REHOME_HOLD_S)) {
            robot.turret().zeroHere();
        }
    }

    /** In TeleOp, a long press says that the turret faces forward now, so that angle becomes 0 degrees. */
    private void turretFacesForward() {
        RobotConstants.Button button = RobotConstants.Controls.OPERATOR_TURRET_ZERO;
        if (operator.pressed(button)) {
            showTurretZero("hold the button for 1 second, but only when the turret faces forward. A zero set at the wrong "
                    + "angle is worse than a turret that is off");
        }
        if (!operator.longPressed(button, REHOME_HOLD_S)) return;
        Turret turret = robot.turret();
        if (robot.superstructure().codeFailed(Turret.NAME)) {
            showTurretZero("NOT set. " + (RobotConstants.Controls.OPERATOR_REHOME == RobotConstants.Button.NONE
                    ? "Press STOP and INIT again" : "Hold " + RobotConstants.Controls.OPERATOR_REHOME + " for 1 second first")
                    + ", because the turret's code failed");
        } else if (turret.zeroAtRest()) {
            showTurretZero("was set to 0 degrees. The turret turns again at the next command");
        } else if (turret.atRest()) {
            showTurretZero(String.format(Locale.US, "NOT set, because the turret reads %.0f degrees from its first zero. Not "
                    + "forward? Steer it there, or leave it. Does it face forward already? Press STOP and INIT, and %s",
                    turret.fromFirstZero(), Turret.holdRehome()));
        } else {
            showTurretZero("NOT set, because the turret moves or its hub does not answer. Let it stand still, then press again");
        }
    }


    private void showTurretZero(String line) {
        turretZero = line;
        turretZeroUntilS = KineticCommands.nowS() + SHOW_S;
    }

    /** The Driver Station lines, sent every loop (telemetry clears after each loop, so a one-time line vanishes). */
    private void addTelemetry() {
        RobotState s = robot.state();
        if (s.mode == RobotState.Mode.INIT) {
            telemetry.addData("Status", "Ready. Press START to drive.");
            telemetry.addData("Forward", handedOff ? "away from the alliance's wall (pose from the Auto; do not lift the "
                    + "robot now)"
                    : "the robot's heading at START");
            addInitReport(telemetry, robot, RobotConstants.Controls.OPERATOR_GAMEPAD == 1 ? 1 : 2);
        }
        addProblem(telemetry, robot);
        telemetry.addData("Pose", String.format(Locale.US, "x %.1f in, y %.1f in, heading %.1f deg", s.x, s.y,
                Math.toDegrees(s.headingRad)));
        String drive = driveLine(robot.drive(), mode);
        if (waitForStick && mode == Kinetic.DriveMode.FIELD && !(robot.drive() instanceof TankDrive)) {
            drive = robot.localizer().headingLost()
                    ? "robot-centric (heading lost; press " + (RobotConstants.Controls.DRIVER_RESET_HEADING
                    == RobotConstants.Button.NONE ? "STOP and INIT again)"
                    : RobotConstants.Controls.DRIVER_RESET_HEADING + " to try again)")
                    : "robot-centric (let go of the left stick once, then it is field-centric again)";
        }
        telemetry.addData("Drive", drive);
        if (KineticCommands.nowS() < turretZeroUntilS) telemetry.addData("Turret zero", turretZero);
        telemetry.addData("Superstructure", s.superstructure);
        if (s.heldKnown) telemetry.addData("Held", s.heldCount);
        // during INIT the report's Device status section already shows the localizer's status
        if (s.mode != RobotState.Mode.INIT) telemetry.addData("Localizer", robot.localizer().status());
        telemetry.addData("Vision", robot.vision().status());
    }

    /** The Driver Station lines for hubs that do not answer, and mechanisms that are off, home again, or stopped early (TeleOp, Auto). */
    static void addProblem(Telemetry telemetry, Robot robot) {
        if (!robot.offMechanisms().isEmpty()) telemetry.addData("Mechanisms off", robot.offMechanisms());
        String hub = robot.hubProblem();
        if (!hub.isEmpty()) telemetry.addData("Hub problem", hub);
        String problem = robot.superstructure().problem();
        if (!problem.isEmpty()) telemetry.addData("Mechanism problem", problem);
        String notice = robot.superstructure().notice();
        if (!notice.isEmpty()) telemetry.addData("Mechanism note", notice);
    }

    /**
     * The Driver Station's Drive line: the library's drive mode, except on a tank, which always drives robot-centric
     * whatever the mode says.
     */
    static String driveLine(Drive drive, Kinetic.DriveMode mode) {
        if (drive instanceof TankDrive) return "robot-centric (tank)";
        return mode == Kinetic.DriveMode.FIELD ? "field-centric" : "robot-centric";
    }

    /**
     * The INIT report on the Driver Station (TeleOp and Auto both send it each INIT loop): the Setup section, built
     * once ({@link Robot#setup()}), then the device status section and the turret's angle, read now. {@code turretGamepad}
     * is the gamepad (1 or 2) whose rehome button sets the turret's zero in this OpMode.
     */
    static void addInitReport(Telemetry telemetry, Robot robot, int turretGamepad) {
        SetupReport setup = robot.setup();
        for (int i = 0; i < setup.lineCount(); i++) telemetry.addLine(setup.line(i));
        for (int i = 0; i < robot.offReasons().size(); i++) telemetry.addLine(robot.offReasons().get(i));
        telemetry.addLine(Robot.DEVICE_STATUS);
        telemetry.addData(robot.deviceStatusLabel(), robot.localizer().status());
        if (robot.turret() == null) return;
        double angle = robot.turret().readAngle();
        telemetry.addData("Turret", robot.turret().problem() != null ? robot.turret().problem()
                : Double.isNaN(angle) ? "no reading, because its hub does not answer"
                : String.format(Locale.US, "%.0f deg from forward. Wrong? Turn it to face forward and, on gamepad %d, %s.",
                angle, turretGamepad, Turret.holdRehome()));
    }
}
