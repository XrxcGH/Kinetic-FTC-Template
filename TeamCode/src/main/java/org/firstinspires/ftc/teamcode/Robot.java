// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import com.kinetic.Kinetic;
import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticCommands;
import com.kinetic.auto.KineticDrivetrains;
import com.kinetic.auto.KineticFrames;
import com.kinetic.auto.KineticProject;
import com.kinetic.core.AutoFiles;
import com.kinetic.core.KineticCore;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.hardware.Backends;
import org.firstinspires.ftc.teamcode.hardware.HardwareSelection;
import org.firstinspires.ftc.teamcode.hardware.HardwareValidation;
import org.firstinspires.ftc.teamcode.hardware.HubReads;
import org.firstinspires.ftc.teamcode.hardware.Inventory;
import org.firstinspires.ftc.teamcode.hardware.SetupReport;
import org.firstinspires.ftc.teamcode.hardware.SetupTopics;
import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.subsystems.drive.Drive;
import org.firstinspires.ftc.teamcode.subsystems.localization.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.localization.VisionCorrection;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Arm;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Claw;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Lift;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;
import org.firstinspires.ftc.teamcode.util.LedSignals;

import java.util.ArrayList;
import java.util.List;

/**
 * The whole robot, built once from {@link RobotConstants} and updated once per loop. Every OpMode starts here:
 * <pre>
 *   Robot robot = Robot.create(hardwareMap);     // init(): builds everything, robot still
 *   robot.update();                              // init_loop(): sensors and the app, no mechanism moves
 *   robot.start(RobotState.Mode.TELEOP);         // start(): mechanisms may move from now on
 *   robot.update();                              // loop(): first, then drive and buttons
 *   robot.stop();                                // stop()
 * </pre>
 *
 * <p>What it builds, in order: the Kinetic tunables ({@code Kinetic.tunables(RobotConstants.class)}, once, so saved
 * values apply before anything reads them); the hardware selection and its check ({@link Parts#setup()}, published as
 * {@code Setup/<target id>} topics ({@link SetupTopics}): a drive or localizer problem stops INIT here, with the whole
 * list, before any part is built); every hub in MANUAL bulk
 * caching; the localizer {@code RobotConstants.Localizer.TYPE} names; the drive the project's {@code robot.drivetrain}
 * names ({@link Drive}: mecanum, X-drive, or tank); the camera ({@code Vision.create}, after the
 * localizer it corrects); only the ENABLED mechanisms (a disabled one is never built, and an enabled one whose device
 * is missing logs one plain line and stays off, so INIT never crashes on it); the indicator light; and the
 * {@link Superstructure} over the mechanisms that were built.
 *
 * <p>{@link #update()}, once per loop, in this order: one bulk read of each hub, before any other read; the
 * localizer's update; vision's update; the drive's and (after {@link #start}) each mechanism's update, which also
 * publishes its topics, then the superstructure's automatic steps; {@link RobotState} (with the match-wide alliance,
 * {@code Kinetic.alliance()}); the localizer's, vision's, and the superstructure's publishes, and the Setup topic of
 * a ticks field tuned live; the lights; and
 * {@code Kinetic.loop()} exactly once, last (the loop time on the Kinetic app's Robot health card). No allocation per
 * loop in this class.
 *
 * <p>Poses: {@link #setPose} moves the localizer and resets vision's pose estimator together, and the drive the autos
 * use goes through it, so the estimator never counts a pose reset as drift. The localizer's poses are in the Auto
 * Builder project's frame (the one the autos set the starting pose in); vision is told that frame only when it differs
 * from {@code Kinetic.setFieldFrame}'s. With {@code RobotConstants.Vision.FUSION_ENABLED} false (the default) vision
 * runs in SHADOW: the app shows the fused pose and the localizer is never moved.
 */
public final class Robot {
    /** The name in the Kinetic app's log. */
    public static final String NAME = "Robot";
    /** The INIT report's last section's title: each device's status, read after the build. */
    public static final String DEVICE_STATUS = "Device status:";

    /**
     * When START comes before the position sensor is ready, the auto waits for it this long at most (seconds) before the
     * start pose is set, and once more as long after it. The robot stands still meanwhile. A Pinpoint calibrates for
     * about a quarter second. A unit test waits longer.
     */
    public static double START_WAIT_S = 0.5;

    /** One hub, whose motors and switches are read all at once ({@link HubReads} on the robot, a fake in unit tests). */
    public interface Hub {
        /** Reads the whole hub now. Until the next call, its motors and switches give these numbers. */
        void read();

        /** Whether the hub answered the last {@link #read()}. */
        boolean answers();

        /** Its name in the configuration. */
        String name();
    }

    /**
     * Builds each part of the robot; {@link #create(HardwareMap)} builds the real ones, and unit tests pass fakes. A
     * mechanism method is called only when that mechanism is ENABLED, and may throw when a device is missing.
     */
    public interface Parts {
        /**
         * The hardware selection resolved from RobotConstants (saved tunables applied) and the active configuration,
         * its validation, and the Setup section of the INIT report. Robot calls it first, before any other part.
         */
        SetupReport setup();

        /** Every hub, read once. */
        Hub[] hubs();

        /** The localizer. */
        Localizer localizer();

        /** The drive, reading and setting its pose through {@code poseSource}. */
        Drive drive(KineticDrivetrains.PoseSource poseSource);

        /** The camera, fusing with {@code localizer} (a Vision that is off when there is none). */
        Vision vision(Localizer localizer);

        Lift lift();

        Arm arm();

        Flywheel flywheel();

        Turret turret();

        Intake intake();

        Claw claw();

        /** The indicator light (Leds that do nothing when there is none). */
        Leds leds();
    }

    private static final Runnable KINETIC_LOOP = new Runnable() {
        @Override
        public void run() {
            Kinetic.loop();
        }
    };

    private final SetupReport setup;
    private final SetupTopics setupTopics;
    private final String deviceStatusLabel;
    private final Hub[] hubs;
    private final Localizer localizer;
    private final KineticDrivetrains.PoseSource localizerView;
    private final Drive drive;
    private final Vision vision;
    private final Lift lift;
    private final Arm arm;
    private final Flywheel flywheel;
    private final Turret turret;
    private final Intake intake;
    private final Claw claw;
    private final Leds leds;
    private final Superstructure superstructure;
    private final RobotState state = new RobotState();
    private final Runnable kineticLoop;
    private final String offMechanisms;
    /** One line for each enabled mechanism that could not start: why, and what to do. */
    private final List<String> offReasons = new ArrayList<String>();
    private final boolean faultAtInit;
    /** The Auto Builder project's frame, which the localizer's poses are in ("pedro" or "ftc"). */
    private final String poseFrame;
    private boolean started;
    private boolean fixPending;
    private boolean poseWasLost;
    /** The drive's motion for the localizer's check: what the powers ask for, and what the wheels measure. */
    private final double[] askedMotion = new double[3];
    private final double[] measuredMotion = new double[3];
    private double startWaitS;
    /** True once a pose was set during INIT: in an Auto, its start pose, so the localizer's pose is one on the field. */
    private boolean startPoseSet;
    private String loggedProblem = "";
    private boolean hubWasSilent;

    // ------------------------------------------------------------------------------------------------ building

    /** The robot, built from {@code hardwareMap} and RobotConstants. Call it once, in init(), with the robot still. */
    public static Robot create(HardwareMap hardwareMap) {
        return new Robot(new HardwareParts(hardwareMap), KINETIC_LOOP);
    }

    /** The robot built from any {@link Parts} (a simulator, or fakes). */
    public Robot(Parts parts) {
        this(parts, KINETIC_LOOP);
    }

    /** As {@link #Robot(Parts)}, with the call that ends each loop ({@code Kinetic.loop()}; tests count it). */
    Robot(Parts parts, Runnable kineticLoop) {
        if (parts == null) throw new IllegalArgumentException("Robot needs its Parts");
        this.kineticLoop = kineticLoop == null ? KINETIC_LOOP : kineticLoop;
        Kinetic.tunables(RobotConstants.class);
        state.readAlliance(Kinetic.alliance()); // after the tunables, so a saved Field.ALLIANCE applies

        // the selection and its check, after the tunables and before any part (a drive or localizer problem stops here)
        setup = parts.setup();
        if (setup == null) throw new IllegalArgumentException("Robot needs its setup report");
        // the resolution as Setup/<target id> topics, even when INIT stops below, so the app reads what auto picked
        setupTopics = SetupTopics.of(setup);
        setupTopics.publish();
        try {
            setup.requireDriveReady();
        } catch (IllegalStateException e) {
            logSetup("error", e.getMessage());
            throw e;
        }
        logSetup("info", setup.text());

        Hub[] h = parts.hubs();
        hubs = h == null ? new Hub[0] : h;
        localizer = parts.localizer();
        if (localizer == null) throw new IllegalArgumentException("Robot needs a localizer");
        localizerView = localizer.asPoseSource();
        deviceStatusLabel = "  " + localizer.type();
        drive = parts.drive(new PoseThroughRobot());
        if (drive == null) throw new IllegalArgumentException("Robot needs a drive");
        String cameraClash = clash(HardwareValidation.Part.VISION);
        vision = cameraClash != null ? Vision.off("Vision is off: " + cameraClash) : parts.vision(localizer);
        if (vision == null) throw new IllegalArgumentException("Robot needs a Vision (one that is off is fine)");
        vision.poseUnknown(); // until a pose is set: the auto's start pose, the pose handed to TeleOp, or your own
        poseFrame = localizerFrame();
        if (!KineticFrames.sameFrame(poseFrame, kineticFrame())) vision.frame(poseFrame);

        StringBuilder off = new StringBuilder();
        lift = RobotConstants.Mechanisms.Lift.ENABLED && !clash(HardwareValidation.Part.LIFT, "Lift", off)
                ? buildLift(parts, off) : null;
        arm = RobotConstants.Mechanisms.Arm.ENABLED && !clash(HardwareValidation.Part.ARM, "Arm", off)
                ? buildArm(parts, off) : null;
        flywheel = RobotConstants.Mechanisms.Flywheel.ENABLED && !clash(HardwareValidation.Part.FLYWHEEL, "Flywheel", off)
                ? buildFlywheel(parts, off) : null;
        turret = RobotConstants.Mechanisms.Turret.ENABLED && !clash(HardwareValidation.Part.TURRET, "Turret", off)
                ? buildTurret(parts, off) : null;
        intake = RobotConstants.Mechanisms.Intake.ENABLED && !clash(HardwareValidation.Part.INTAKE, "Intake", off)
                ? buildIntake(parts, off) : null;
        claw = RobotConstants.Mechanisms.Claw.ENABLED && !clash(HardwareValidation.Part.CLAW, "Claw", off)
                ? buildClaw(parts, off) : null;
        offMechanisms = off.toString();

        Leds l = clash(HardwareValidation.Part.LEDS) != null ? null : parts.leds();
        leds = l == null ? Leds.none() : l;
        superstructure = new Superstructure(lift, arm, flywheel, turret, intake, claw);
        faultAtInit = !offMechanisms.isEmpty() || (RobotConstants.Vision.ENABLED && !vision.enabled());
        fillState();
    }

    /**
     * Why this part must not be built because it has another device's name ({@link HardwareValidation}), or null. The
     * message names both constants.
     */
    private String clash(HardwareValidation.Part part) {
        for (HardwareValidation.Problem p : setup.problems()) {
            if (p.nameClash && p.part == part) return p.message;
        }
        return null;
    }

    /** Whether this mechanism has another device's name. It then gets its "off" line. */
    private boolean clash(HardwareValidation.Part part, String name, StringBuilder off) {
        String message = clash(part);
        if (message == null) return false;
        // no advice to set ENABLED to false: when both parts are mechanisms, the other one would still move the motor
        turnOff(name, name + " is off: " + message, off);
        return true;
    }

    private Lift buildLift(Parts parts, StringBuilder off) {
        try {
            Lift m = parts.lift();
            if (m != null) return m;
        } catch (RuntimeException e) {
            return mechanismOff("Lift", e, off);
        }
        return mechanismOff("Lift", null, off);
    }

    private Arm buildArm(Parts parts, StringBuilder off) {
        try {
            Arm m = parts.arm();
            if (m != null) return m;
        } catch (RuntimeException e) {
            return mechanismOff("Arm", e, off);
        }
        return mechanismOff("Arm", null, off);
    }

    private Flywheel buildFlywheel(Parts parts, StringBuilder off) {
        try {
            Flywheel m = parts.flywheel();
            if (m != null) return m;
        } catch (RuntimeException e) {
            return mechanismOff("Flywheel", e, off);
        }
        return mechanismOff("Flywheel", null, off);
    }

    private Turret buildTurret(Parts parts, StringBuilder off) {
        try {
            Turret m = parts.turret();
            if (m != null) return m;
        } catch (RuntimeException e) {
            return mechanismOff("Turret", e, off);
        }
        return mechanismOff("Turret", null, off);
    }

    private Intake buildIntake(Parts parts, StringBuilder off) {
        try {
            Intake m = parts.intake();
            if (m != null) return m;
        } catch (RuntimeException e) {
            return mechanismOff("Intake", e, off);
        }
        return mechanismOff("Intake", null, off);
    }

    private Claw buildClaw(Parts parts, StringBuilder off) {
        try {
            Claw m = parts.claw();
            if (m != null) return m;
        } catch (RuntimeException e) {
            return mechanismOff("Claw", e, off);
        }
        return mechanismOff("Claw", null, off);
    }

    /**
     * Logs the one plain line for an enabled mechanism that could not be built (its device is missing) and returns
     * null, so the robot runs without it.
     */
    private <T> T mechanismOff(String name, RuntimeException e, StringBuilder off) {
        String why = e == null || e.getMessage() == null || e.getMessage().trim().isEmpty()
                ? "a device it uses is missing from the active configuration"
                : e.getMessage().trim();
        if (why.endsWith(".")) why = why.substring(0, why.length() - 1);
        String fix = why.startsWith("Mechanisms.") ? "Correct it in RobotConstants" : "Check its names in "
                + "RobotConstants.Hardware against the Driver Station's active configuration";
        turnOff(name, name + " is off: " + why + ". " + fix + ", or set RobotConstants.Mechanisms." + name
                + ".ENABLED to false.", off);
        return null;
    }

    private void turnOff(String name, String line, StringBuilder off) {
        offReasons.add(line);
        try {
            Kinetic.log("warn", NAME, line);
        } catch (RuntimeException ignored) {
            // the log line is a courtesy; the mechanism stays off either way
        }
        if (off.length() > 0) off.append(", ");
        off.append(name);
    }

    /** The INIT report's one Kinetic log entry (or the list of problems that stopped INIT). */
    private static void logSetup(String level, String text) {
        try {
            Kinetic.log(level, SetupReport.LOG_SOURCE, text);
        } catch (RuntimeException ignored) {
            // the log entry is a courtesy; the Driver Station shows the report either way
        }
    }

    /** The Auto Builder project's frame, which the autos set the localizer's pose in ("pedro" or "ftc"). */
    private static String localizerFrame() {
        try {
            return KineticFrames.FTC.equals(KineticAuto.project().frame) ? KineticFrames.FTC : KineticFrames.PEDRO;
        } catch (RuntimeException e) {
            return KineticFrames.PEDRO;
        }
    }

    /** The frame named with {@code Kinetic.setFieldFrame}; Pedro when the robot code named none. */
    private static String kineticFrame() {
        return KineticFrames.FTC.equals(Kinetic.fieldFrame()) ? KineticFrames.FTC : KineticFrames.PEDRO;
    }

    // ------------------------------------------------------------------------------------------------ OpMode hooks

    /** Marks START: from now on {@link #update()} runs the mechanisms (no mechanism moves during INIT). */
    public void start(RobotState.Mode mode) {
        state.mode = mode == null ? RobotState.Mode.TELEOP : mode;
        started = true;
    }

    /** Once per loop: reads every sensor once, runs the mechanisms, publishes, and ends the loop (class comment). */
    public void update() {
        for (int i = 0; i < hubs.length; i++) hubs[i].read();
        watchHubs();

        localizer.update();
        vision.update();

        drive.update();
        // only an auto follows the pose blindly; a driver may push a wall with spinning wheels
        if (state.mode == RobotState.Mode.AUTO) {
            drive.askedMotion(askedMotion);
            localizer.driveMotion(askedMotion, drive.measuredMotion(measuredMotion) ? measuredMotion : null);
        } else {
            localizer.driveMotion(null, null);
        }
        watchPose();
        if (started) {
            superstructure.updateMechanisms();
            superstructure.update();
            watchMechanisms();
        }
        fillState();

        localizer.publish();
        vision.publish();
        superstructure.publish();
        setupTopics.update();

        showLights();
        kineticLoop.run();
    }

    /** Logs one line when a hub stops answering, so the reason can be read after the match too. */
    private void watchHubs() {
        boolean silent = hubSilent();
        if (silent && !hubWasSilent) logProblem(hubProblem());
        hubWasSilent = silent;
    }

    private boolean hubSilent() {
        for (int i = 0; i < hubs.length; i++) if (!hubs[i].answers()) return true;
        return false;
    }

    /** Which hub does not answer and what to check, for the Driver Station; empty when they all do. */
    public String hubProblem() {
        for (int i = 0; i < hubs.length; i++) {
            if (!hubs[i].answers()) {
                return hubs[i].name() + " does not answer. Its motors can run on for about 3 seconds: press STOP and keep "
                        + "hands away. Then check its power cable and its data cable.";
            }
        }
        return "";
    }

    /** Logs one line when the pose is lost after START, so the reason can be read after the match too. */
    private void watchPose() {
        boolean lost = started && localizer.poseLost();
        if (lost && !poseWasLost) logProblem("The robot does not know where it is. " + localizer.status());
        poseWasLost = lost;
    }

    /** Logs one line at the end of an auto when an odometry wheel may be broken but was not asked enough to be sure. */
    private void warnAboutPods() {
        String warning = state.mode == RobotState.Mode.AUTO ? localizer.podWarning() : null;
        if (warning != null) log("warn", "The auto may have ended in the wrong place: " + warning + ".");
    }

    /** Logs one line when a mechanism is switched off. */
    private void watchMechanisms() {
        String problem = superstructure.problem();
        if (!problem.isEmpty() && !problem.equals(loggedProblem)) logProblem(problem);
        loggedProblem = problem;
    }

    private static void logProblem(String line) {
        log("error", line);
    }

    private static void log(String level, String line) {
        try {
            Kinetic.log(level, NAME, line);
        } catch (RuntimeException ignored) {
            // the log line is a courtesy; the Driver Station shows the problem either way
        }
    }

    /**
     * Moves the localizer's pose to (x, y, heading), in the localizer's frame (inches, radians), and resets vision's
     * pose estimator to the same pose: always both, never one without the other. During INIT, this is a start pose
     * ({@link #startPoseSet()}).
     */
    public void setPose(double x, double y, double headingRad) {
        localizer.setPose(x, y, headingRad);
        vision.resetPose(x, y, headingRad);
        fillPose();
        startPoseSet |= state.mode == RobotState.Mode.INIT;
    }

    /**
     * The localizer's heading (radians, counterclockwise) turned into the frame {@code Kinetic.driveHeading} takes
     * alliance "forward" from ({@code Kinetic.setFieldFrame}'s; Pedro when the robot code named none), so field-centric
     * "forward" after the Auto's pose hand-off is right whichever frame the Auto Builder project uses. No allocation.
     */
    public double driveHeadingRad() {
        return headingInFrame(state.headingRad, poseFrame, kineticFrame());
    }

    /**
     * How far camera fixes turned the pose since INIT, in radians. The robot did not turn then, so a "forward" that the
     * driver chose must not turn either (TeleOpMain takes this off the heading).
     */
    public double visionTurnRad() {
        VisionCorrection correction = localizer.visionCorrection();
        return correction == null ? 0 : correction.turnedRad();
    }

    /** A heading in radians moved from one field frame to another: the FTC frame's is the Pedro frame's plus 90 deg. */
    static double headingInFrame(double headingRad, String from, String to) {
        if (KineticFrames.sameFrame(from, to)) return headingRad;
        return KineticFrames.isFtc(from) ? headingRad - Math.PI / 2 : headingRad + Math.PI / 2;
    }

    /**
     * At the end of the OpMode: stops the drive, the mechanisms, and the camera, and turns the light off. When stopping
     * one of them fails, the others are stopped all the same.
     */
    public void stop() {
        warnAboutPods();
        started = false;
        state.mode = RobotState.Mode.STOPPED;
        try {
            drive.stop();
        } finally {
            try {
                superstructure.stop();
            } finally {
                try {
                    vision.stop();
                } finally {
                    leds.update(KineticCommands.nowS());
                    HubReads.close();
                }
            }
        }
    }

    private void fillState() {
        fillPose();
        state.readAlliance(Kinetic.alliance());
        // a correction vision handed over last loop was applied by this loop's localizer update
        state.poseSource = fixPending ? RobotState.PoseSource.TAG_FIX : RobotState.PoseSource.ODOMETRY;
        fixPending = vision.correctionHandedOver();
        state.visionDecision = vision.lastDecision();
        state.heldKnown = superstructure.heldKnown();
        state.heldCount = superstructure.heldCount();
        state.superstructure = superstructure.state();
    }

    private void fillPose() {
        double[] p = localizer.pose();
        if (p != null && p.length > 2) {
            state.x = p[0];
            state.y = p[1];
            state.headingRad = p[2];
        }
    }

    private void showLights() {
        // READY in INIT, the alliance color after START (the alliance outranks READY, so never both at once)
        if (state.mode == RobotState.Mode.INIT) leds.request(LedSignals.Signal.READY);
        else leds.request(state.isRed() ? LedSignals.Signal.ALLIANCE_RED : LedSignals.Signal.ALLIANCE_BLUE);
        leds.requestIf(state.superstructure == Superstructure.State.INTAKE, LedSignals.Signal.INTAKING);
        leds.requestIf(state.holdsPiece(), LedSignals.Signal.HAS_GAME_PIECE);
        leds.requestIf(state.superstructure == Superstructure.State.SCORE && superstructure.ready(),
                LedSignals.Signal.AT_TARGET);
        leds.requestIf(fault(), LedSignals.Signal.FAULT);
        leds.update(KineticCommands.nowS());
    }

    /**
     * True when an enabled mechanism or camera could not start, a mechanism was switched off, a hub does not answer, the
     * camera stopped answering for a second, or the localizer's pose is not trusted.
     */
    public boolean fault() {
        return faultAtInit || localizer.poseLost() || !superstructure.problem().isEmpty()
                || vision.failed() || hubSilent();
    }

    // ------------------------------------------------------------------------------------------------ parts

    /** How long the auto's start waited for the position sensor, in seconds; 0 when it was ready. */
    public double startWaitS() {
        return startWaitS;
    }

    /** The robot's state this loop. */
    public RobotState state() {
        return state;
    }

    /** The hardware selection, its problems, and the Setup section of the INIT report, built once at INIT. */
    public SetupReport setup() {
        return setup;
    }

    /**
     * The label of the INIT report's device status line (indented, the localizer's type); the OpModes pair it with
     * {@code localizer().status()}, read each INIT loop.
     */
    public String deviceStatusLabel() {
        return deviceStatusLabel;
    }

    /** The drive: mecanum, X-drive, or tank (also the auto runner's drivetrain). */
    public Drive drive() {
        return drive;
    }

    public Localizer localizer() {
        return localizer;
    }

    /** The camera (off when {@code RobotConstants.Vision.ENABLED} is false or it could not start). */
    public Vision vision() {
        return vision;
    }

    public Superstructure superstructure() {
        return superstructure;
    }

    public Leds leds() {
        return leds;
    }

    /** The lift, or null when it is disabled or could not start. */
    public Lift lift() {
        return lift;
    }

    /** The arm, or null when it is disabled or could not start. */
    public Arm arm() {
        return arm;
    }

    /** The flywheel, or null when it is disabled or could not start. */
    public Flywheel flywheel() {
        return flywheel;
    }

    /** The turret, or null when it is disabled or could not start. */
    public Turret turret() {
        return turret;
    }

    /** The intake, or null when it is disabled or could not start. */
    public Intake intake() {
        return intake;
    }

    /** The claw, or null when it is disabled or could not start. */
    public Claw claw() {
        return claw;
    }

    /** The enabled mechanisms that could not start, for example "Lift, Claw"; empty when none. */
    public String offMechanisms() {
        return offMechanisms;
    }

    /** One line for each of {@link #offMechanisms()}: why it is off, and what to do. */
    public List<String> offReasons() {
        return offReasons;
    }

    /** How many hubs are read. */
    public int hubCount() {
        return hubs.length;
    }

    /** True once a pose was set during INIT. In an Auto without one, the pose counts from where the robot stood at INIT. */
    public boolean startPoseSet() {
        return startPoseSet;
    }

    /** True between {@link #start} and {@link #stop()}. */
    public boolean started() {
        return started;
    }

    // ------------------------------------------------------------------------------------------------ internals

    /** Reads the localizer until its pose can be trusted, at most {@link #START_WAIT_S}. Only while nothing moves. */
    private void waitForSensor() {
        long begin = System.nanoTime();
        double waited = 0;
        while (localizer.poseLost() && waited < START_WAIT_S) {
            try {
                Thread.sleep(10);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt(); // STOP was pressed
                break;
            }
            for (int i = 0; i < hubs.length; i++) hubs[i].read();
            localizer.update();
            waited = (System.nanoTime() - begin) / 1e9;
        }
        startWaitS += waited;
    }

    /**
     * The pose source the drive (and so the auto runner) uses: the localizer's view for reading, and
     * {@link Robot#setPose} for setting, so an auto's starting pose resets vision too.
     */
    private final class PoseThroughRobot implements KineticDrivetrains.PoseSource {
        @Override
        public double[] pose() {
            return localizerView.pose();
        }

        @Override
        public void setPose(double x, double y, double headingRad) {
            boolean starting = state.mode == RobotState.Mode.INIT; // an auto sets its start pose before start()
            if (starting) waitForSensor();
            Robot.this.setPose(x, y, headingRad);
            if (starting) waitForSensor();
        }
    }

    /** The real parts, from the hardware map and RobotConstants. */
    static final class HardwareParts implements Parts {
        private final HardwareMap hardwareMap;
        private SetupReport setup;

        HardwareParts(HardwareMap hardwareMap) {
            if (hardwareMap == null) throw new IllegalArgumentException("Robot needs the hardwareMap");
            this.hardwareMap = hardwareMap;
        }

        /**
         * Built on the first call (Robot's first, after the tunables apply): the active configuration's inventory, the
         * selection from RobotConstants and the Auto Builder project, its check, and the claw servo's pulse range.
         */
        @Override
        public SetupReport setup() {
            if (setup != null) return setup;
            KineticProject project;
            try {
                project = KineticAuto.project();
            } catch (RuntimeException e) {
                project = null; // the library's defaults
            }
            Inventory inventory = Inventory.of(hardwareMap);
            HardwareSelection.Inputs inputs = HardwareSelection.Inputs.fromConstants(project);
            // the library says nothing when the file is missing, so the INIT report does
            inputs.projectMissing = new AutoFiles(KineticCore.get()).read(AutoFiles.PROJECT_FILE) == null;
            HardwareSelection selection = HardwareSelection.resolve(inputs, inventory);
            String claw = RobotConstants.Mechanisms.Claw.ENABLED
                    ? Claw.pwmRangeReport(hardwareMap.tryGet(Servo.class, RobotConstants.Hardware.CLAW)) : null;
            setup = SetupReport.build(selection, inventory, claw);
            return setup;
        }

        @Override
        public Hub[] hubs() {
            return HubReads.open(hardwareMap);
        }

        /** The localizer the setup's selection names, with the setup's resolved pod ticks. */
        @Override
        public Localizer localizer() {
            return Backends.localizer(hardwareMap, setup().selection(), setup().resolved());
        }

        /**
         * The drive {@code Backends} picks by the project's {@code robot.drivetrain}, from the setup's selection, with
         * the setup's resolved drive ticks.
         */
        @Override
        public Drive drive(KineticDrivetrains.PoseSource poseSource) {
            return Backends.drive(hardwareMap, setup().selection(), setup().resolved(), poseSource);
        }

        @Override
        public Vision vision(Localizer localizer) {
            HardwareSelection.Choice<HardwareSelection.VisionBackend> backend = setup().selection().vision();
            return Vision.create(hardwareMap, backend.known() ? backend.value.id : backend.raw, localizer);
        }

        @Override
        public Lift lift() {
            return new Lift(hardwareMap);
        }

        @Override
        public Arm arm() {
            return new Arm(hardwareMap);
        }

        @Override
        public Flywheel flywheel() {
            return new Flywheel(hardwareMap);
        }

        @Override
        public Turret turret() {
            return new Turret(hardwareMap);
        }

        @Override
        public Intake intake() {
            return new Intake(hardwareMap);
        }

        @Override
        public Claw claw() {
            return new Claw(hardwareMap);
        }

        @Override
        public Leds leds() {
            return Leds.create(hardwareMap);
        }
    }
}
