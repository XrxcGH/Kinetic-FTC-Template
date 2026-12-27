package org.firstinspires.ftc.teamcode.subsystems.localization;

import com.kinetic.auto.KineticProject;
import com.kinetic.auto.KineticRobotConfig;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.Resolved;

/**
 * The drive motors' own encoders and the hub IMU: a robot with no odometry sensor, such as a starter kit's. Works for
 * tank (two or four motors), mecanum, and X-drive.
 *
 * <p>The wheels give the distance and the IMU gives the heading. Each wheel's travel is its ticks times
 * {@code pi * WHEEL_DIAMETER_IN / (ticks per revolution * GEAR_RATIO)}, the same as {@code MecanumDrive} and
 * {@code TankDrive} use for speeds. Then, in the robot frame (x forward, y left):
 * <pre>
 *   forward = (FL + FR + BL + BR) / 4                          a tank with two motors: (FL + FR) / 2
 *   left    = (-FL + FR + BL - BR) / 4 / strafe multiplier     a tank: 0
 *   an X-drive divides both by cos 45 deg
 * </pre>
 *
 * <p>A wheel that slips still counts, so the pose drifts, most of all in hard starts, strafes, and bumps. A Pinpoint,
 * an OTOS, or dead wheels are better for autos.
 *
 * <p>A wheel with power whose encoder does not count (an unplugged cable), or wheels that turn the robot while the
 * IMU's heading stays put (wrong hub facings), or a wheel that rolls against its motor (an encoder cable on another
 * motor's port), would make an auto drive on with a wrong pose. They are watched for:
 * {@link #status()} says what to check, and the pose the drive reads becomes "not a number", on which the auto runner
 * stops the robot. TeleOp keeps driving.
 */
public class DriveEncoderLocalizer extends Localizers.Base {
    /** One drive wheel. Its encoder counts positive when the wheel rolls the robot forward. */
    public interface Wheel extends Localizers.Encoder {
        /** The motor's configuration name, for messages. */
        String name();

        /** The power the motor was last given, from -1 to 1. */
        double power();
    }

    // A motor with at least this power, for this long, turns its encoder by at least one tick.
    private static final double STUCK_POWER = 0.4;
    private static final double STUCK_MS = 300;
    /** A longer gap between two reads counts as this much, so one slow loop is not mistaken for a stuck encoder. */
    private static final double MAX_LOOP_MS = 100;
    /** How far another wheel rolls before a wheel that worked earlier is called stuck (else it may push on a wall). */
    private static final double OTHERS_ROLL_IN = 6;

    // Wheels that turn the robot this far, within this time, move the IMU by at least this share of it.
    private static final double TURN_CHECK_RAD = Math.PI / 2;
    private static final double TURN_CHECK_MS = 3000;
    private static final double MIN_IMU_SHARE = 0.25;

    // A wheel rolls the way its motor pushes. Judged only while all motors get power, and about the same.
    private static final double DIRECTION_POWER = 0.15;
    private static final double DIRECTION_SHARE = 0.5;
    /** Rolling this far (inches) against its motor means that the encoder counts backward; this far with it, that it is right. */
    private static final double DIRECTION_IN = 3;
    /** After the drive changed its direction, the robot still rolls the old way for about this long. */
    private static final double COAST_MS = 400;

    private static final int FL = 0, FR = 1, BL = 2, BR = 3;

    private final Wheel[] wheels;
    private final Localizers.HeadingSensor imu;
    private final Resolved resolved;
    private final boolean tank;
    private final double strafeMultiplier, turnRadiusIn, axisScale;

    private final double[] lastTicks, ticks, rolled, stuckMs, othersRolled;
    private final boolean[] counted;
    /** Travel or speed of the four corners (inches), and the {forward, left, turn} they give. */
    private final double[] corners = new double[4], twist = new double[3];
    private final ImuHeading heading = new ImuHeading();
    private double lastHeading, lastMs, omega;
    private boolean started;

    /**
     * How the drive moves: each corner's sign when it drives straight, strafes, and turns. Two swapped encoder cables look
     * right in one of them and wrong in another, so each is judged by itself.
     */
    private static final int[][] MOVES = {{1, 1, 1, 1}, {-1, 1, 1, -1}, {-1, 1, -1, 1}};
    /** Per move and wheel: how far it rolled with its motor (less than 0: against it), and whether it was right once. */
    private final double[][] withPower = new double[MOVES.length][4];
    private final boolean[][] directionSeen = new boolean[MOVES.length][4];
    /** The move of the last loop, 1 to 3, negative the other way around; 0 for none. */
    private int lastMove;
    private double coastMs;

    private double wheelTurn, imuTurn, turnCheckMs;
    private String encoderProblem, imuProblem, directionProblem;

    /** The drive motors and the hub IMU named in {@code RobotConstants.Hardware}, for this project's drivetrain. */
    public DriveEncoderLocalizer(HardwareMap hardwareMap, KineticProject project, Resolved resolved) {
        this(wheels(hardwareMap, isTank(project)), Localizers.hubImu(hardwareMap), new VisionCorrection(), project,
                resolved);
    }

    /**
     * Wheels in the order front left, front right, back left, back right (a tank may have only the first two), and a
     * heading sensor. A null {@code project} uses the library's defaults, and a null {@code resolved}
     * {@link Resolved#fromConstants()}.
     */
    public DriveEncoderLocalizer(Wheel[] wheels, Localizers.HeadingSensor imu, VisionCorrection correction,
            KineticProject project, Resolved resolved) {
        super(correction);
        KineticProject p = project == null ? KineticProject.defaults() : project;
        tank = isTank(p);
        if (wheels.length != 4 && !(tank && wheels.length == 2)) {
            throw new IllegalArgumentException("DriveEncoderLocalizer needs 4 wheels, or 2 for a tank drive");
        }
        this.wheels = wheels;
        this.imu = imu;
        this.resolved = resolved == null ? Resolved.fromConstants() : resolved;
        strafeMultiplier = p.robot.strafeMultiplierOrDefault();
        turnRadiusIn = p.effectiveRadiusIn();
        axisScale = "xdrive".equals(p.robot.drivetrain) ? 1 / Math.cos(Math.PI / 4) : 1;
        lastTicks = new double[wheels.length];
        ticks = new double[wheels.length];
        rolled = new double[wheels.length];
        stuckMs = new double[wheels.length];
        othersRolled = new double[wheels.length];
        counted = new boolean[wheels.length];
    }

    private static boolean isTank(KineticProject project) {
        KineticRobotConfig robot = (project == null ? KineticProject.defaults() : project).robot;
        return robot.isTank();
    }

    /** The drive's motors: a tank's back pair only when both are configured, as {@code DriveIOHardware} does. */
    private static Wheel[] wheels(HardwareMap hardwareMap, boolean tank) {
        Wheel fl = wheel(hardwareMap, RobotConstants.Hardware.FRONT_LEFT, RobotConstants.Drive.FRONT_LEFT_DIRECTION);
        Wheel fr = wheel(hardwareMap, RobotConstants.Hardware.FRONT_RIGHT,
                RobotConstants.Drive.FRONT_RIGHT_DIRECTION);
        if (tank && (hardwareMap.tryGet(DcMotorEx.class, RobotConstants.Hardware.BACK_LEFT) == null
                || hardwareMap.tryGet(DcMotorEx.class, RobotConstants.Hardware.BACK_RIGHT) == null)) {
            return new Wheel[]{fl, fr};
        }
        return new Wheel[]{fl, fr,
                wheel(hardwareMap, RobotConstants.Hardware.BACK_LEFT, RobotConstants.Drive.BACK_LEFT_DIRECTION),
                wheel(hardwareMap, RobotConstants.Hardware.BACK_RIGHT, RobotConstants.Drive.BACK_RIGHT_DIRECTION)};
    }

    private static Wheel wheel(HardwareMap hardwareMap, final String name, DcMotorSimple.Direction direction) {
        final DcMotorEx motor = hardwareMap.get(DcMotorEx.class, name);
        final Localizers.Encoder encoder = Localizers.motorEncoder(motor, direction);
        return new Wheel() {
            @Override
            public String name() {
                return name;
            }

            @Override
            public double position() {
                return encoder.position();
            }

            @Override
            public double velocity() {
                return encoder.velocity();
            }

            @Override
            public double power() {
                return motor.getPower();
            }
        };
    }

    @Override
    protected void read(double nowMs) {
        double inPerTick = Math.PI * RobotConstants.Drive.WHEEL_DIAMETER_IN
                / (resolved.driveTicksPerRev() * RobotConstants.Drive.GEAR_RATIO);
        if (!(inPerTick > 0) || Double.isInfinite(inPerTick)) {
            throw new IllegalStateException(
                    "check Drive.WHEEL_DIAMETER_IN, Drive.GEAR_RATIO, and the drive motor's ticks");
        }
        double h = imu.headingRad();
        requireTurn(heading.turnedTo(h), nowMs);
        headingAnyway = heading.read(h, pose[2]); // from here on the heading is good, whatever the wheels say
        // a failed read changes nothing, so the next good one measures the whole way since the last good one
        double dTheta = DeadWheelMath.wrap(h - (started ? lastHeading : h));
        for (int i = 0; i < wheels.length; i++) {
            ticks[i] = wheels[i].position();
            rolled[i] = started ? (ticks[i] - lastTicks[i]) * inPerTick : 0;
            requireRoll(rolled[i], nowMs);
        }
        System.arraycopy(ticks, 0, lastTicks, 0, ticks.length);
        if (started) {
            robotMotion(rolled);
            DeadWheelMath.integrate(pose, twist[0], twist[1], dTheta);
            double dt = nowMs - lastMs;
            if (dt > 0) omega = dTheta / (dt / 1000.0);
            double loopMs = Math.max(0, Math.min(MAX_LOOP_MS, dt));
            checkEncoders(loopMs);
            checkDirections(loopMs);
            checkImu(twist[2], dTheta, nowMs);
        } else {
            pose[2] = headingAnyway;
            turnCheckMs = nowMs;
        }
        lastHeading = h;
        lastMs = nowMs;
        started = true;
        for (int i = 0; i < wheels.length; i++) rolled[i] = wheels[i].velocity() * inPerTick;
        robotMotion(rolled);
        DeadWheelMath.toField(twist[0], twist[1], omega, pose[2], velocity);
    }

    /** Fills {@link #twist} with {forward, left, turn} from each wheel's travel, or from each wheel's speed. */
    private void robotMotion(double[] w) {
        // a two-motor tank: each side's one motor stands for both of its corners
        for (int i = 0; i < 4; i++) corners[i] = w[i % w.length];
        double fl = corners[FL], fr = corners[FR], bl = corners[BL], br = corners[BR];
        twist[0] = (fl + fr + bl + br) / 4 * axisScale;
        twist[1] = tank ? 0 : (-fl + fr + bl - br) / 4 / strafeMultiplier * axisScale;
        twist[2] = turnRadiusIn > 0 ? (-fl + fr - bl + br) / 4 / turnRadiusIn : 0;
    }

    /** Names a wheel whose motor has power while its encoder stands still, until that encoder counts again. */
    private void checkEncoders(double dtMs) {
        encoderProblem = null;
        for (int i = 0; i < wheels.length; i++) {
            if (rolled[i] != 0) {
                counted[i] = true;
                stuckMs[i] = 0;
                othersRolled[i] = 0;
                continue;
            }
            if (Math.abs(wheels[i].power()) >= STUCK_POWER) {
                stuckMs[i] += dtMs;
                double most = 0;
                for (double r : rolled) most = Math.max(most, Math.abs(r));
                othersRolled[i] += most;
            }
            if (encoderProblem == null && stuckMs[i] >= STUCK_MS
                    && (!counted[i] || othersRolled[i] >= OTHERS_ROLL_IN)) {
                encoderProblem = "the encoder of " + wheels[i].name() + " does not count; check its encoder cable";
            }
        }
    }

    /** Names a wheel that rolls against its motor: its encoder counts backward, or its cable is on another motor's port. */
    private void checkDirections(double dtMs) {
        int move = move();
        if (move != lastMove) {
            boolean rolls = false;
            for (double r : rolled) rolls |= r != 0;
            coastMs = rolls ? COAST_MS : 0;
        }
        lastMove = move;
        if (move == 0) return;
        if (coastMs > 0) {
            coastMs -= dtMs;
            return;
        }
        int m = Math.abs(move) - 1;
        for (int i = 0; i < wheels.length; i++) {
            withPower[m][i] += rolled[i] * Math.signum(wheels[i].power());
            if (withPower[m][i] >= DIRECTION_IN) directionSeen[m][i] = true;
            if (directionSeen[m][i]) withPower[m][i] = 0; // from now on it was pushed by another robot
            if (withPower[m][i] <= -DIRECTION_IN && directionProblem == null) {
                directionProblem = "the encoder of " + wheels[i].name() + " counts backward; check that every encoder "
                        + "cable is on the same port number as its motor, then the motor's two power wires";
                imuProblem = null; // it was the wheels that turned the wrong way
            }
        }
    }

    /** Which of {@link #MOVES} the powers ask for: 1 to 3, negative the other way around, or 0 for none of them. */
    private int move() {
        double least = Double.MAX_VALUE, most = 0;
        for (Wheel w : wheels) {
            double p = Math.abs(w.power());
            least = Math.min(least, p);
            most = Math.max(most, p);
        }
        if (!(least >= DIRECTION_POWER) || least < DIRECTION_SHARE * most) return 0;
        for (int m = 0; m < MOVES.length; m++) {
            if (tank && m == 1) continue; // a tank drive cannot strafe
            double sign = Math.signum(wheels[0].power()) * MOVES[m][0];
            boolean same = true;
            for (int i = 0; i < wheels.length; i++) same &= wheels[i].power() * MOVES[m][i] * sign > 0;
            if (same) return (int) sign * (m + 1);
        }
        return 0;
    }

    /** A pose that is set again gives the encoders another chance: somebody may have repaired a cable. */
    @Override
    public void setPose(double x, double y, double headingRad) {
        directionProblem = null;
        for (int m = 0; m < MOVES.length; m++) {
            for (int i = 0; i < 4; i++) {
                withPower[m][i] = 0;
                directionSeen[m][i] = false;
            }
        }
        super.setPose(x, y, headingRad);
    }

    /** Compares the turn the wheels made with the turn the IMU saw. */
    private void checkImu(double byWheels, double byImu, double nowMs) {
        wheelTurn += byWheels;
        imuTurn += byImu;
        boolean enough = Math.abs(wheelTurn) >= TURN_CHECK_RAD;
        if (enough && encoderProblem == null && directionProblem == null) {
            imuProblem = imuTurn / wheelTurn >= MIN_IMU_SHARE ? null
                    : "the wheels turn the robot but the hub IMU does not see it; check Localizer.IMU_LOGO_FACING, "
                            + "Localizer.IMU_USB_FACING, and the drive motor directions";
        }
        if (enough || encoderProblem != null || nowMs - turnCheckMs >= TURN_CHECK_MS) {
            wheelTurn = 0;
            imuTurn = 0;
            turnCheckMs = nowMs;
        }
    }

    private String problem() {
        if (directionProblem != null) return directionProblem;
        return encoderProblem != null ? encoderProblem : imuProblem;
    }

    @Override
    public boolean poseLost() {
        return super.poseLost() || problem() != null;
    }

    /** The heading comes from the hub IMU, so an encoder that does not count leaves it right. */
    @Override
    public boolean headingLost() {
        return super.headingLost() || imuProblem != null;
    }

    /** The next read only sets the reference: nobody measured how far the encoders counted meanwhile. */
    @Override
    protected void startAgain() {
        started = false;
        heading.forget();
    }

    @Override
    protected void writePose(double x, double y, double headingRad) {
        heading.set(headingRad); // the pose lives here
    }

    @Override
    protected String deviceStatus() {
        String problem = problem();
        if (problem != null) return "error: " + problem;
        StringBuilder waiting = null;
        for (int i = 0; i < wheels.length; i++) {
            if (counted[i]) continue;
            if (waiting == null) waiting = new StringBuilder("roll the robot to check its encoders; no count yet from ");
            else waiting.append(", ");
            waiting.append(wheels[i].name());
        }
        return waiting != null ? waiting.toString() : "drive encoders and the hub IMU";
    }

    @Override
    public String type() {
        return Localizers.DRIVE_ENCODERS;
    }
}