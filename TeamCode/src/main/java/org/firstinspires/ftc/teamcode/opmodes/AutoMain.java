package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.Kinetic;
import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticDrivetrain;
import com.kinetic.ftc.KineticAutoOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.RobotState;

import java.util.Locale;

/**
 * The autonomous period: runs the autos made in the Kinetic Auto Builder. Pick the auto (and, when the project flips
 * paths for the other alliance, the alliance) with the choosers in the Kinetic app during INIT; Kinetic's
 * {@link KineticAutoOpMode} does the rest. This class only gives it the robot:
 * <ul>
 *   <li>{@link #createDrivetrain()}: {@link Robot}'s mecanum drive, whose pose resets go through
 *       {@link Robot#setPose}, so the auto's starting pose resets vision too.</li>
 *   <li>{@link #registerCommands()}: the {@link org.firstinspires.ftc.teamcode.Superstructure}'s named commands
 *       "intake", "score", "stow", and "eject".</li>
 *   <li>{@link #configure(KineticAuto.Options)}: the library's alliance chooser, starting on
 *       {@code RobotConstants.Auto.CHOOSER_ALLIANCE}, and the auto chooser starting on
 *       {@code RobotConstants.Auto.DEFAULT_AUTO}.</li>
 *   <li>{@link #onUpdate()}: {@link Robot#update()} every loop after START.</li>
 * </ul>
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
        seedChoosers(options.chooserTopic, ALLIANCE_CHOOSER, KineticAuto.autos(), KineticAuto.project().allianceFlip);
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

    /**
     * Starts the choosers on RobotConstants.Auto's choices by defining them first, with the same options KineticAuto
     * uses: the auto chooser on {@code DEFAULT_AUTO} when it names one of {@code autos}, and the alliance chooser on
     * {@code CHOOSER_ALLIANCE} when the project flips paths ({@code allianceFlip} is not "none"). A choice already made
     * in the app is kept.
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
