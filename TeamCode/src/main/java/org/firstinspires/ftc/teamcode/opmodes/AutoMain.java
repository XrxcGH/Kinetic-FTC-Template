package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.Kinetic;
import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticDrivetrain;
import com.kinetic.ftc.KineticAutoOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.Superstructure;

import java.util.Locale;

/**
 * The autonomous period: runs the autos made in the Kinetic Auto Builder. Pick the auto (and, when the project flips
 * paths for the other alliance, the alliance) with the choosers in the Kinetic app during INIT; Kinetic's
 * {@link KineticAutoOpMode} does the rest. This class only gives it the robot:
 * <ul>
 *   <li>{@link #createDrivetrain()}: {@link Robot}'s mecanum drive, whose pose resets go through
 *       {@link Robot#setPose}, so the auto's starting pose resets vision too.</li>
 *   <li>{@link #registerCommands()}: the {@link Superstructure}'s named commands "intake", "score", "stow", and
 *       "eject".</li>
 *   <li>{@link #configure(KineticAuto.Options)}: the auto and alliance to run when nobody picks one
 *       ({@code RobotConstants.Auto.DEFAULT_AUTO} and {@code CHOOSER_ALLIANCE}), which are also where the app's
 *       choosers start, and the library's alliance chooser.</li>
 *   <li>{@link #onInitLoop()}: {@link Robot#update()} every INIT loop (sensors, lights, and the dashboard; no
 *       mechanism moves before START).</li>
 *   <li>{@link #onUpdate()}: {@link Robot#update()} every loop after START.</li>
 *   <li>{@link #onStop()}: {@link Robot#stop()} after the auto stops (mechanisms, camera, and light).</li>
 * </ul>
 *
 * <p>In competition mode the app's choosers are off. During INIT, gamepad 1 picks instead: D-pad down and up step
 * through the autos, X picks blue, and B picks red; the Driver Station shows the choice. Without a pick, the auto runs
 * {@code DEFAULT_AUTO} for {@code CHOOSER_ALLIANCE}. To add your own INIT or stop work, add it to
 * {@link #onInitLoop()} or {@link #onStop()}.
 */
@Autonomous(name = "Auto")
public class AutoMain extends KineticAutoOpMode {
    /** The library's alliance chooser topic (KineticAuto publishes "Auto/Alliance" with these options). */
    static final String ALLIANCE_CHOOSER = "Auto/Alliance";
    /** The alliance chooser's options, exactly as KineticAuto lists them. */
    static final String[] ALLIANCES = {"Red", "Blue"};

    private Robot robot;
    private boolean started;

    /** The robot, built the first time the library asks for a part (in init()). */
    private Robot robot() {
        if (robot == null) robot = Robot.create(hardwareMap);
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
        options.defaultAlliance = RobotConstants.Auto.CHOOSER_ALLIANCE == RobotConstants.Alliance.BLUE ? "blue" : "red";
        seedChoosers(options.chooserTopic, ALLIANCE_CHOOSER, KineticAuto.autos(), KineticAuto.project().allianceFlip);
    }

    @Override
    protected void onInitLoop() {
        if (robot != null) robot.update();
    }

    @Override
    protected void onUpdate() {
        Robot r = robot();
        if (!started) {
            started = true;
            r.state().alliance(KineticAuto.alliance());
            r.start(RobotState.Mode.AUTO);
        }
        r.update();
        RobotState s = r.state();
        telemetry.addData("Pose", String.format(Locale.US, "x %.1f in, y %.1f in, heading %.1f deg", s.x, s.y,
                Math.toDegrees(s.headingRad)));
        telemetry.addData("Superstructure", s.superstructure);
    }

    @Override
    protected void onStop() {
        if (robot != null) robot.stop();
    }

    /**
     * Starts the app's choosers on RobotConstants.Auto's choices by defining them first, with the same options
     * KineticAuto uses: the auto chooser on {@code DEFAULT_AUTO} when it names one of {@code autos}, and the alliance
     * chooser on {@code CHOOSER_ALLIANCE} when the project flips paths ({@code allianceFlip} is not "none"). A choice
     * already made in the app is kept. This only seeds the app: in competition mode it does nothing, and the library
     * runs the defaults set in {@link #configure(KineticAuto.Options)}.
     */
    static void seedChoosers(String autoChooser, String allianceChooser, String[] autos, String allianceFlip) {
        String auto = RobotConstants.Auto.DEFAULT_AUTO;
        if (autoChooser != null && auto != null && !auto.isEmpty() && contains(autos, auto)) {
            Kinetic.chooser(autoChooser, autos, auto);
        }
        if (allianceChooser != null && allianceFlip != null && !"none".equals(allianceFlip)) {
            Kinetic.chooser(allianceChooser, ALLIANCES,
                    RobotConstants.Auto.CHOOSER_ALLIANCE == RobotConstants.Alliance.BLUE ? ALLIANCES[1] : ALLIANCES[0]);
        }
    }

    private static boolean contains(String[] names, String name) {
        if (names == null) return false;
        for (String n : names) {
            if (name.equals(n)) return true;
        }
        return false;
    }
}
