// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.Kinetic;
import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticCommands;
import com.kinetic.auto.KineticDrivetrain;
import com.kinetic.ftc.KineticAutoOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.PoseHandoff;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.util.GamepadEdges;
import org.firstinspires.ftc.teamcode.Superstructure;

import java.util.Locale;

/**
 * The autonomous period: runs the autos made in the Kinetic Auto Builder. Pick the auto (and, when the project flips
 * paths for the other alliance, the alliance) with the choosers in the Kinetic app during INIT; Kinetic's
 * {@link KineticAutoOpMode} does the rest. This class only gives it the robot:
 * <ul>
 *   <li>{@link #createDrivetrain()}: {@link Robot}'s drive (mecanum, X-drive, or tank), whose pose resets go through
 *       {@link Robot#setPose}, so the auto's starting pose resets vision too.</li>
 *   <li>{@link #registerCommands()}: the {@link Superstructure}'s named commands "intake", "score", "stow", and
 *       "eject".</li>
 *   <li>{@link #configure(KineticAuto.Options)}: the auto and alliance to run when nobody picks one
 *       ({@code RobotConstants.Auto.DEFAULT_AUTO} and {@code RobotConstants.Field.ALLIANCE}), which are also where
 *       the app's choosers start, and the library's alliance chooser.</li>
 *   <li>{@link #onInitLoop()}: {@link Robot#update()} every INIT loop (sensors, lights, and the dashboard; no
 *       mechanism moves before START), and the INIT report (the Setup section and each device's status), or the list of
 *       hardware problems that stopped INIT.</li>
 *   <li>{@link #onUpdate()}: {@link Robot#update()} every loop after START.</li>
 *   <li>A sensor that drops out: the localizer's pose becomes "not a number", on which the library stops the drive and
 *       ends the auto with an error. The Driver Station says why. It does not start driving again by itself. The flywheel
 *       and the intake stop, and a raised lift holds its height ({@link Superstructure#holdStill()}).</li>
 *   <li>An exception in the robot's code: the drive and the mechanisms stop and stay off, and the Driver Station shows
 *       the exception. (An exception in one mechanism's code switches only that mechanism off.)</li>
 *   <li>{@link #onStop()}: saves the pose for TeleOp ({@link PoseHandoff}), then {@link Robot#stop()} after the auto
 *       stops (mechanisms, camera, and light).</li>
 * </ul>
 *
 * <p>The Driver Station picker: in competition mode the app's choosers are off, so during INIT gamepad 1 picks
 * instead. D-pad down and up step through the autos, X picks blue, and B picks red; the Driver Station shows the
 * choice. The library runs the picker, so this class has no code for it.
 *
 * <p>The alliance the auto runs for, first match wins: a pick (the picker, or the app's alliance chooser); the
 * match-wide alliance ({@code Kinetic.alliance()}, which robot code sets with {@code Kinetic.setAlliance} and the app's
 * alliance chip sets while no OpMode runs); and {@code RobotConstants.Field.ALLIANCE}. A pick also becomes the
 * match-wide alliance, and the alliance an auto runs for becomes it when none was known, so TeleOp keeps it
 * ({@link RobotState#alliance} reads it). Without a pick, the auto is {@code DEFAULT_AUTO} (empty: the first auto by
 * name).
 *
 * <p>When the Auto ends, the Driver Station selects "TeleOp" by itself ({@code preselectTeleOp}, which must be the name in
 * TeleOpMain's annotation). The drivers still press INIT and START.
 *
 * <p>Your own INIT or stop work goes in {@link #onInitLoop()} or {@link #onStop()}, the two protected hooks
 * {@link KineticAutoOpMode} calls; keep the calls already there.
 */
@Autonomous(name = "Auto", preselectTeleOp = "TeleOp")
public class AutoMain extends KineticAutoOpMode {
    /** The library's alliance chooser topic (KineticAuto publishes "Auto/Alliance" with these options). */
    static final String ALLIANCE_CHOOSER = "Auto/Alliance";
    /** The alliance chooser's options, exactly as KineticAuto lists them. */
    static final String[] ALLIANCES = {"Red", "Blue"};

    private Robot robot;
    private GamepadEdges operator;
    private boolean started;
    /** Why the robot could not be built (the hardware problems that stop INIT), shown every INIT loop; else null. */
    private String initProblem;
    /** Why the auto to run without a pick is not the one the team named; else null. */
    private String defaultAutoProblem;
    /** True once the mechanisms were told to hold still because the auto ended with an error. */
    private boolean holding;
    /** True once the pose was lost after START. A sensor that answers again does not know how the robot moved meanwhile. */
    private boolean poseLost;
    /** The exception that stopped the robot after START, shown every loop; else null. */
    private String codeProblem;

    /**
     * The robot, built the first time the library asks for a part (in init()). When that build failed, later calls
     * (each loop after START) throw the same problem again instead of rebuilding and logging it every loop.
     */
    private Robot robot() {
        if (robot == null) {
            if (initProblem != null) throw new IllegalStateException(initProblem);
            try {
                robot = Robot.create(hardwareMap);
            } catch (RuntimeException e) {
                initProblem = e.getMessage() != null ? e.getMessage() : e.toString();
                throw e;
            }
        }
        return robot;
    }

    /** The robot as built, or null; for the unit tests. */
    Robot builtRobot() {
        return robot;
    }

    @Override
    protected void registerCommands() {
        robot().superstructure().registerNamedCommands();
    }

    @Override
    protected KineticDrivetrain createDrivetrain() {
        return robot().drive();
    }

    @Override
    protected void configure(KineticAuto.Options options) {
        options.alliance = null;
        options.allianceChooser = true;
        options.defaultAuto = RobotConstants.Auto.DEFAULT_AUTO;
        options.defaultAlliance = RobotConstants.Field.ALLIANCE == RobotConstants.Alliance.BLUE ? "blue" : "red";
        String[] autos = KineticAuto.autos();
        defaultAutoProblem = defaultAutoProblem(RobotConstants.Auto.DEFAULT_AUTO, autos);
        seedChoosers(options.chooserTopic, ALLIANCE_CHOOSER, autos, KineticAuto.project().allianceFlip);
    }

    @Override
    protected void onInitLoop() {
        if (robot != null) {
            // gamepad 1 picks the auto, so the turret's button is on gamepad 2 here, also when one person operates
            if (operator == null) operator = new GamepadEdges(gamepad2);
            robot.update();
            operator.update();
            TeleOpMain.zeroTurret(operator, robot);
            if (robot.localizer().poseLost()) {
                telemetry.addLine("WAIT with START: the position sensor is not ready yet. Keep the robot still.");
            }
            if (defaultAutoProblem != null) telemetry.addLine(defaultAutoProblem);
            TeleOpMain.addInitReport(telemetry, robot, 2);
        } else if (initProblem != null) {
            telemetry.addLine(initProblem);
        }
    }

    @Override
    protected void onUpdate() {
        Robot r = robot();
        if (codeProblem != null) {
            telemetry.addLine(codeProblem);
            return;
        }
        try {
            updateRobot(r);
        } catch (RuntimeException e) {
            // the library would only report it and drive on, with every motor at its last power
            codeProblem = "The robot's code failed, so the auto stopped the robot: " + e;
            KineticAuto.stop();
            r.stop();
            throw e; // the library shows it and writes it to the log
        }
    }

    private void updateRobot(Robot r) {
        if (!started) {
            started = true;
            r.start(RobotState.Mode.AUTO);
        }
        r.update();
        poseLost |= r.localizer().poseLost();
        if (!holding && (poseLost || KineticAuto.STATUS_ERROR.equals(KineticAuto.status()))) {
            holding = true;
            r.superstructure().holdStill();
        }
        if (r.startWaitS() > 0.05) {
            telemetry.addLine(String.format(Locale.US, "The auto started %.1f s late: it waited for the position sensor.",
                    r.startWaitS()));
        }
        RobotState s = r.state();
        telemetry.addData("Pose", String.format(Locale.US, "x %.1f in, y %.1f in, heading %.1f deg", s.x, s.y,
                Math.toDegrees(s.headingRad)));
        telemetry.addData("Superstructure", s.superstructure);
        TeleOpMain.addProblem(telemetry, r);
        if (poseLost) {
            telemetry.addLine("The robot does not know where it is, so the auto stopped the drive. "
                    + "The mechanisms hold still.");
        }
        telemetry.addData("Localizer", r.localizer().status());
    }

    @Override
    protected void onStop() {
        if (started && robot.startPoseSet() && codeProblem == null && !poseLost) {
            RobotState s = robot.state();
            PoseHandoff.save(s.x, s.y, s.headingRad, KineticCommands.nowS());
        } else {
            PoseHandoff.clear(); // no auto started, or the pose cannot be trusted: no pose for TeleOp
        }
        if (robot != null) robot.stop();
    }

    /**
     * Starts the app's choosers on the defaults by defining them first, with the same options KineticAuto uses: the
     * auto chooser on {@code RobotConstants.Auto.DEFAULT_AUTO} when it names one of {@code autos}, and the alliance
     * chooser, when the project flips paths ({@code allianceFlip} is not "none"), on the match-wide alliance
     * ({@code Kinetic.alliance()}) or, while none is known, {@code RobotConstants.Field.ALLIANCE}. A choice already
     * made in the app is kept. This only seeds the app: in competition mode it does nothing, and the library runs the
     * defaults set in {@link #configure(KineticAuto.Options)}.
     */
    static void seedChoosers(String autoChooser, String allianceChooser, String[] autos, String allianceFlip) {
        String auto = RobotConstants.Auto.DEFAULT_AUTO;
        if (autoChooser != null && auto != null && !auto.isEmpty() && contains(autos, auto)) {
            Kinetic.chooser(autoChooser, autos, auto);
        }
        if (allianceChooser != null && allianceFlip != null && !"none".equals(allianceFlip)) {
            String match = Kinetic.alliance();
            boolean blue = match != null ? "blue".equals(match)
                    : RobotConstants.Field.ALLIANCE == RobotConstants.Alliance.BLUE;
            Kinetic.chooser(allianceChooser, ALLIANCES, blue ? ALLIANCES[1] : ALLIANCES[0]);
        }
    }

    /** The warning for a default auto that is not on the robot; null when it is there, or when none is named. */
    static String defaultAutoProblem(String auto, String[] autos) {
        if (auto == null || auto.isEmpty() || contains(autos, auto)) return null;
        return "WARNING: Auto.DEFAULT_AUTO is \"" + auto + "\", but no auto on the robot has that name. Pick an auto: "
                + "without one, START runs nothing.";
    }

    private static boolean contains(String[] names, String name) {
        if (names == null) return false;
        for (String n : names) {
            if (name.equals(n)) return true;
        }
        return false;
    }
}
