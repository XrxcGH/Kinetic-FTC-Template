// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.localization;

import com.kinetic.auto.KineticProject;
import com.kinetic.auto.KineticRobotConfig;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.Resolved;

import java.util.Arrays;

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
    /**
     * With any power: how far two other wheels roll (one, on a tank with 2 motors) before a wheel that should roll too is
     * called stuck. When the others stand still as well, the robot may push on a wall.
     */
    private static final double OTHERS_ROLL_IN = 6;
    /**
     * How far two other wheels roll while this one has power and does not count at all, when {@link #OTHERS_ROLL_IN} sees
     * nothing because two encoders failed together. One of the two is the wheel diagonal to this one: at a wall, a healthy
     * robot can slip with one wheel or with one diagonal pair.
     */
    private static final double TWO_ROLL_IN = 6;
    /**
     * The same for a single other wheel. After several encoders failed, or one on a leg close to 45 degrees, only one is
     * left that rolls with its motor. Larger: such a robot drives farther with a wrong pose. Smaller: a healthy robot that
     * slips with one wheel at a wall is stopped.
     */
    private static final double ONE_ROLL_IN = 30;
    /** Less than this (inches) that a wheel did not count leaves the pose right. */
    private static final double SOME_ROLL_IN = 1;
    /** This far is a warning for the log at the end of an auto. */
    private static final double WARN_IN = 3;
    /** A motor with less power than this does not have to turn its wheel. */
    private static final double SOME_POWER = 0.05;

    // Wheels that turn the robot this far, within this time, move the IMU by at least this share of it.
    private static final double TURN_CHECK_RAD = Math.PI / 2;
    private static final double TURN_CHECK_MS = 3000;
    private static final double MIN_IMU_SHARE = 0.25;
    /** An IMU that follows the wheels for this far works. */
    private static final double FOLLOWS_RAD = Math.toRadians(20);

    // A wheel rolls the way its motor pushes. Judged only while the motor gets clear power, compared with the others.
    private static final double DIRECTION_POWER = 0.15;
    private static final double DIRECTION_SHARE = 0.5;
    /**
     * A backward encoder shows the speed its motor asks for, with the wrong sign: at least this share of it, and at most
     * this many times it. Another robot pushes at its own speed, which soon has nothing to do with what the motor asks for.
     */
    private static final double MIN_SPEED_SHARE = 0.5, MAX_SPEED_SHARE = 2;
    /** Rolling this far (inches) in that way means that the encoder counts backward. */
    private static final double BACKWARD_IN = 9;
    /** Rolling this far (inches) with its motor shows that the encoder is right. */
    private static final double RIGHT_IN = 3;
    /** A wheel follows its motor about this much later. */
    private static final double LAG_MS = 100;
    /**
     * A wheel that rolls faster than that, and this much more (inches per second), does not roll because of its motor: the
     * robot coasts, or something pushes it. It is not judged until it stood still, or for this long.
     */
    private static final double FREE_IN_PER_S = 5, FREE_MS = 1500;
    /** Slower than this (inches per second) is standing still. */
    private static final double STILL_IN_PER_S = 2;

    private static final int FL = 0, FR = 1, BL = 2, BR = 3;

    private final Wheel[] wheels;
    private final Localizers.HeadingSensor imu;
    private final Resolved resolved;
    private final boolean tank;
    private final double strafeMultiplier, turnRadiusIn, axisScale, wheelInPerS;

    private final double[] lastTicks, ticks, rolled, stuckMs, othersRolled, missing, standing, standingLong;
    private final boolean[] counted;
    /** Travel or speed of the four corners (inches), and the {forward, left, turn} they give. */
    private final double[] corners = new double[4], twist = new double[3];
    private final ImuHeading heading = new ImuHeading();
    private double lastHeading, lastMs, omega;
    private boolean started;

    /**
     * How the drive moves: which way each motor with clear power pushes, compared with the first of them (3 values per
     * wheel). Two swapped encoder cables look right in one move and wrong in another, so each is judged by itself.
     */
    private static final int MOVES = 81;
    /** Per move and wheel: how far it rolled with its motor, how far against it, and whether it was right once. */
    private final double[][] with = new double[MOVES][4], against = new double[MOVES][4];
    private final boolean[][] directionSeen = new boolean[MOVES][4];
    /** Per wheel: the speed its motor asks for, the speed it has, and for how long it may still roll by itself. */
    private final double[] askedInPerS = new double[4], inPerS = new double[4], freeMs = new double[4];

    /** The turn that the wheels and the IMU made, how much of it is slip, and how far the IMU turned with the wheels. */
    private double wheelTurn, imuTurn, slipTurn, agreedTurn, turnCheckMs;
    /** Whether the IMU followed the wheels once, and when it first did not since then. */
    private boolean imuWorked;
    private double unseenMs = Double.NaN;
    private String encoderProblem, imuProblem, directionProblem;
    /** An auto drives. In TeleOp, a driver may push against a wall with one spinning wheel for a long time. */
    private boolean auto;
    /** Whether {@link #encoderProblem} only says that every wheel stands still, so the pose misses nothing. */
    private boolean stuckOnly;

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
        wheelInPerS = p.robot.maxWheelSpeedIn;
        axisScale = "xdrive".equals(p.robot.drivetrain) ? 1 / Math.cos(Math.PI / 4) : 1;
        lastTicks = new double[wheels.length];
        ticks = new double[wheels.length];
        rolled = new double[wheels.length];
        stuckMs = new double[wheels.length];
        othersRolled = new double[wheels.length];
        missing = new double[wheels.length];
        standing = new double[wheels.length];
        standingLong = new double[wheels.length];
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
            checkEncoders(Math.max(0, Math.min(MAX_LOOP_MS, dt)));
            checkDirections(Math.max(0, dt)); // the whole gap, because the wheels rolled in all of it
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

    /**
     * Names a wheel whose motor has power while its encoder stands still. The way that it did not count is missing in the
     * pose, so the problem stays until the pose is set, also when the encoder counts again. When no other wheel rolled
     * either (the robot pushed on a wall), nothing is missing, and the problem ends with the first count.
     */
    private void checkEncoders(double dtMs) {
        double least = Math.max(SOME_POWER, DIRECTION_SHARE * mostPower());
        for (int i = 0; i < wheels.length; i++) {
            double p = Math.abs(wheels[i].power());
            if (rolled[i] != 0) {
                if (stuckOnly && !counted[i]) encoderProblem = null;
                counted[i] = true;
                stuckMs[i] = 0;
            } else if (p >= STUCK_POWER) {
                stuckMs[i] += dtMs;
            }
            double most = 0, second = 0, driven = 0, diagonal = 0;
            for (int j = 0; j < wheels.length; j++) {
                double r = j == i ? 0 : Math.abs(rolled[j]);
                second = Math.max(second, Math.min(most, r));
                most = Math.max(most, r);
                double withMotor = rolled[j] * Math.signum(wheels[j].power());
                if (j == 3 - i) diagonal = withMotor;
                else if (j != i) driven = Math.max(driven, withMotor);
            }
            double others = p < least ? 0 : wheels.length == 2 ? most : second;
            if (rolled[i] == 0) othersRolled[i] += others;
            standing[i] = rolled[i] == 0 ? standing[i] + (p < least ? 0 : Math.max(0, Math.min(driven, diagonal))) : 0;
            standingLong[i] = rolled[i] == 0 ? standingLong[i] + (p < least ? 0 : Math.max(driven, diagonal)) : 0;
            // on another motor's port it may count a little, although the other three wheels say that this one rolls
            double says = Math.min(others, Math.abs(asTheOthersSay(i)));
            missing[i] = Math.max(0, missing[i] + says - 10 * Math.abs(rolled[i]));
            if (othersRolled[i] >= SOME_ROLL_IN || missing[i] >= SOME_ROLL_IN) stuckOnly = false;
            if (encoderProblem == null && (missing[i] >= OTHERS_ROLL_IN || standing[i] >= TWO_ROLL_IN
                    || auto && standingLong[i] >= ONE_ROLL_IN || !counted[i] && stuckMs[i] >= STUCK_MS)) {
                encoderProblem = "the encoder of " + wheels[i].name() + " does not count; check its encoder cable";
                stuckOnly = othersRolled[i] < SOME_ROLL_IN && missing[i] < SOME_ROLL_IN;
            }
        }
    }

    /** Robot gives the powers only in an auto. */
    @Override
    public void driveMotion(double[] powers, double[] wheels) {
        auto = powers != null;
    }

    /** The front wheels together roll as far as the back wheels together, however the robot moves: so three give the fourth. */
    private double asTheOthersSay(int i) {
        if (wheels.length == 2) return rolled[1 - i];
        double front = rolled[FL] + rolled[FR], back = rolled[BL] + rolled[BR];
        return i < BL ? back - front + rolled[i] : front - back + rolled[i];
    }

    private double mostPower() {
        double most = 0;
        for (Wheel w : wheels) if (Math.abs(w.power()) > most) most = Math.abs(w.power());
        return most;
    }

    @Override
    public String podWarning() {
        for (int i = 0; i < wheels.length && !poseLost(); i++) {
            if (missing[i] >= WARN_IN) {
                return "the encoder of " + wheels[i].name() + " did not count at the end of the auto. Check its cable";
            }
        }
        return null;
    }

    /** Names a wheel that rolls against its motor: its encoder counts backward, or its cable is on another motor's port. */
    private void checkDirections(double dtMs) {
        double least = Math.max(DIRECTION_POWER, DIRECTION_SHARE * mostPower());
        double first = 0;
        int move = 0;
        for (Wheel w : wheels) {
            double p = w.power();
            double sign = Math.abs(p) >= least ? Math.signum(p) : 0; // "not a number" is not clear power either
            if (first == 0) first = sign;
            move = 3 * move + (int) (sign * first) + 1;
        }
        for (int i = 0; i < wheels.length; i++) {
            double p = wheels[i].power();
            if (Double.isNaN(p)) p = 0;
            double share = Math.min(1, dtMs / LAG_MS), before = inPerS[i];
            askedInPerS[i] += share * (p * wheelInPerS - askedInPerS[i]);
            if (dtMs > 0) inPerS[i] += share * (rolled[i] * 1000 / dtMs - before);
            if (Math.abs(inPerS[i]) > MAX_SPEED_SHARE * Math.abs(askedInPerS[i]) + FREE_IN_PER_S) freeMs[i] = FREE_MS;
            else if (Math.abs(inPerS[i]) < STILL_IN_PER_S || inPerS[i] * before < 0) freeMs[i] = 0;
            else freeMs[i] -= dtMs;
            double sign = Math.signum(p);
            if (Math.abs(p) >= least && freeMs[i] <= 0) {
                checkDirection(move, i, rolled[i] * sign, askedInPerS[i] * sign * dtMs / 1000);
            }
        }
    }

    /** One wheel in one loop: how far it rolled with its motor (inches, less than 0: against it), and how far it should. */
    private void checkDirection(int move, int i, double in, double askedIn) {
        if (directionSeen[move][i]) return; // from now on it was pushed by another robot
        with[move][i] += in;
        if (with[move][i] >= RIGHT_IN) directionSeen[move][i] = true;
        if (in >= 0) return;
        boolean asAsked = -in >= MIN_SPEED_SHARE * askedIn && -in <= MAX_SPEED_SHARE * askedIn;
        against[move][i] = asAsked ? against[move][i] - in : 0;
        if (against[move][i] < BACKWARD_IN || directionProblem != null) return;
        directionProblem = "the encoder of " + wheels[i].name() + " counts backward; check that every encoder cable is on "
                + "the same port number as its motor, then the motor's two power wires (or another robot pushed this one)";
        imuProblem = null; // it was the wheels that turned the wrong way
    }

    /** A pose that is set again gives the encoders and the IMU another chance: somebody may have repaired a cable. */
    @Override
    public void setPose(double x, double y, double headingRad) {
        directionProblem = null;
        encoderProblem = null;
        imuProblem = null;
        unseenMs = Double.NaN;
        wheelTurn = imuTurn = slipTurn = agreedTurn = 0;
        for (double[] sum : new double[][]{stuckMs, othersRolled, missing, standing, standingLong}) Arrays.fill(sum, 0);
        for (int m = 0; m < MOVES; m++) {
            for (int i = 0; i < 4; i++) {
                with[m][i] = against[m][i] = 0;
                directionSeen[m][i] = false;
            }
        }
        super.setPose(x, y, headingRad);
    }

    /**
     * Compares the turn the wheels made with the turn the IMU saw. A wheel that slips at a wall looks like a turn too. But
     * then the front wheels together roll farther than the back wheels, or less far, so that much of the turn is left out.
     * When a whole side slips, or all wheels, nothing shows it. So in TeleOp, an IMU that worked before gets the blame only
     * for a second turn, at least 3 seconds later. The error ends when the IMU follows the wheels again.
     */
    private void checkImu(double byWheels, double byImu, double nowMs) {
        wheelTurn += byWheels;
        imuTurn += byImu;
        agreedTurn += byImu * Math.signum(byWheels);
        if (turnRadiusIn > 0) slipTurn += (corners[FL] + corners[FR] - corners[BL] - corners[BR]) / 4 / turnRadiusIn;
        double turn = Math.abs(wheelTurn) - Math.abs(slipTurn);
        boolean enough = turn >= TURN_CHECK_RAD;
        double followed = imuTurn * Math.signum(wheelTurn);
        if (followed >= MIN_IMU_SHARE * turn) {
            if (Math.min(agreedTurn, Math.min(followed, Math.abs(wheelTurn))) >= FOLLOWS_RAD) {
                imuWorked = true;
                imuProblem = null;
                unseenMs = Double.NaN;
            }
        } else if (enough && encoderProblem == null && directionProblem == null) {
            if (auto || !imuWorked || nowMs - unseenMs >= TURN_CHECK_MS) {
                imuProblem = "the wheels turn the robot but the hub IMU does not see it; check Localizer.IMU_LOGO_FACING, "
                        + "Localizer.IMU_USB_FACING, and the drive motor directions";
            }
            if (Double.isNaN(unseenMs)) unseenMs = nowMs;
        }
        if (enough || encoderProblem != null || nowMs - turnCheckMs >= TURN_CHECK_MS) {
            wheelTurn = imuTurn = slipTurn = agreedTurn = 0;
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
        if (problem != null) {
            return "error: " + problem + (RobotConstants.Controls.DRIVER_RESET_HEADING == RobotConstants.Button.NONE
                    ? ". Press STOP and INIT to try again" : ". In TeleOp, the reset heading button tries again");
        }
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