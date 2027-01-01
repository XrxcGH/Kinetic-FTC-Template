// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.kinetic.Kinetic;
import com.kinetic.KineticDrive;
import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticDrivetrain;
import com.kinetic.auto.KineticDrivetrains;
import com.kinetic.auto.KineticMecanum;
import com.kinetic.auto.KineticProject;
import com.kinetic.auto.KineticRobotConfig;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.Resolved;

/**
 * The mecanum drive, also used for an X-drive: TeleOp driving (robot-centric or field-centric, with slow mode) and
 * the {@link KineticDrivetrain} the Auto Builder's autos drive through. Both use Kinetic's {@link KineticMecanum}
 * built from the project's robot block (track width, wheelbase, max wheel speed, and strafe multiplier in
 * kinetic.project.json), so TeleOp and autos share one set of wheel math. An X-drive takes the same TeleOp powers
 * (both wheel layouts take the same sign pattern); its measured chassis speeds use the X-drive turn radius and wheel
 * angle ({@link #chassisSpeeds()}).
 *
 * <pre>
 *   MecanumDrive drive = new MecanumDrive(new DriveIOHardware(hardwareMap), localizer);   // a PoseSource
 *   KineticAuto.configure(drive);                         // autos: the auto runner calls driveFieldRelative
 *   // every TeleOp loop (robot-centric; driveFieldCentric takes Kinetic.driveHeading's heading too):
 *   drive.drive(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, slowHeld);
 *   drive.update();                                       // once per loop: velocities, battery, and Kinetic topics
 * </pre>
 *
 * <p>Conventions: forward is positive, left is positive, and turning counter-clockwise is positive (the Kinetic
 * convention). A gamepad stick's y reads negative when pushed up and its x reads positive when pushed right, hence the
 * minus signs above.
 *
 * <p>Which mode TeleOp drives in, and which heading counts as field "forward", come from the Kinetic library
 * ({@code Kinetic.driveMode}, {@code Kinetic.toggleDriveMode}, {@code Kinetic.resetHeading}, and
 * {@code Kinetic.driveHeading}), so the app's Drive mode card and the driver's buttons agree; TeleOpMain asks for them
 * and calls {@link #drive} or {@link #driveFieldCentric}.
 *
 * <p>Publishes under "Drive/" through {@link Kinetic#drive(String)}: the four wheel powers and velocities, the measured
 * robot-relative chassis speeds, and the TeleOp command (the app's Mecanum widget and Driver page read them).
 */
public class MecanumDrive implements Drive {
    /** The project's drivetrain id for an X-drive ({@code robot.drivetrain}). */
    static final String XDRIVE = "xdrive";
    /** A smaller motor power than this may not move the robot. */
    static final double FRICTION_POWER = 0.15;

    private final DriveIO io;
    private final KineticDrivetrains.PoseSource poseSource;
    private final KineticMecanum mecanum;
    private final KineticDrivetrain autoDrivetrain;
    private final KineticDrive telemetry;
    /** The drive ticks per revolution: {@code Drive.TICKS_PER_REV}, or the drive motor's while it is 0. */
    private final Resolved resolved;
    private final double maxWheelSpeedIn;
    private final double strafeMultiplier;
    private final double turnRadiusIn;
    /** Wheel travel to chassis travel along each axis: 1 for mecanum, 1 / cos 45 deg for an X-drive. */
    private final double axisScale;

    /** Auto powers land here (through the four {@link Wheel}s), then go to the hardware in one call. */
    private final double[] staged = new double[4];
    private final double[] powers = new double[4];
    private final double[] velocities = new double[4];
    /** Whether each wheel's encoder ever counted. */
    private final boolean[] counted = new boolean[4];

    private boolean batteryRead;
    private int loopsSinceBattery;
    private double filteredVolts = Double.NaN;
    private double commandForward;
    private double commandLeft;
    private double commandTurn;
    private boolean hasCommand;

    /**
     * The drive for the robot: wheel math from the Auto Builder project ({@link KineticAuto#project()}) and topics
     * under {@link #TOPIC_NAME}. {@code poseSource} may be null (robot-centric only, and no autos).
     */
    public MecanumDrive(DriveIO io, KineticDrivetrains.PoseSource poseSource) {
        this(io, poseSource, KineticAuto.project(), Kinetic.drive(TOPIC_NAME));
    }

    /**
     * The drive with an explicit project (null uses the project defaults) and telemetry (null publishes nothing; tests
     * use both), and the ticks {@code RobotConstants} resolves to ({@link Resolved#fromConstants()}).
     */
    public MecanumDrive(DriveIO io, KineticDrivetrains.PoseSource poseSource, KineticProject project,
            KineticDrive telemetry) {
        this(io, poseSource, project, telemetry, null);
    }

    /**
     * As above, with these resolved ticks (the robot passes its setup's; null uses
     * {@link Resolved#fromConstants()}).
     */
    public MecanumDrive(DriveIO io, KineticDrivetrains.PoseSource poseSource, KineticProject project,
            KineticDrive telemetry, Resolved resolved) {
        if (io == null) throw new IllegalArgumentException("MecanumDrive needs a DriveIO");
        this.resolved = resolved == null ? Resolved.fromConstants() : resolved;
        KineticProject p = project == null ? KineticProject.defaults() : project;
        KineticRobotConfig robot = p.robot;
        this.io = io;
        this.poseSource = poseSource == null ? NO_POSE : poseSource;
        this.telemetry = telemetry;
        this.mecanum = KineticMecanum.fromProject(p);
        this.maxWheelSpeedIn = robot.maxWheelSpeedIn;
        this.strafeMultiplier = robot.strafeMultiplierOrDefault();
        double r = p.effectiveRadiusIn(); // mecanum: (trackWidth + wheelbase) / 2; X-drive: half the wheel diagonal
        this.turnRadiusIn = r > 0 ? r : 0;
        this.axisScale = XDRIVE.equals(robot.drivetrain) ? 1 / Math.cos(Math.PI / 4) : 1;
        this.autoDrivetrain = KineticDrivetrains.mecanum(this.poseSource, mecanum, new Wheel(staged, DriveIO.FRONT_LEFT),
                new Wheel(staged, DriveIO.FRONT_RIGHT), new Wheel(staged, DriveIO.BACK_LEFT),
                new Wheel(staged, DriveIO.BACK_RIGHT));
    }

    // ------------------------------------------------------------------------------------------------ TeleOp

    /**
     * Drives robot-centric from stick values, each from -1 to 1: {@code forward} (positive forward), {@code left}
     * (positive left), and {@code turn} (positive counter-clockwise). Readings inside
     * {@code RobotConstants.Controls.STICK_DEADBAND} count as zero; the drive and turn speed caps and, while
     * {@code slow} is true, the slow mode scale apply. When a wheel would need more than full power, all four scale
     * down together, so the direction is kept.
     */
    @Override
    public void drive(double forward, double left, double turn, boolean slow) {
        drive(forward, left, turn, slow, false, 0);
    }

    /**
     * Drives field-centric: as {@link #drive}, but {@code forward} and {@code left} are relative to the field.
     * {@code fieldHeadingRad} is the robot's heading relative to field "forward" (counter-clockwise positive), the value
     * {@code Kinetic.driveHeading} returns; one that is not a number drives robot-centric.
     */
    @Override
    public void driveFieldCentric(double forward, double left, double turn, boolean slow, double fieldHeadingRad) {
        boolean field = !Double.isNaN(fieldHeadingRad) && !Double.isInfinite(fieldHeadingRad);
        drive(forward, left, turn, slow, field, fieldHeadingRad);
    }

    private void drive(double forward, double left, double turn, boolean slow, boolean field, double h) {
        double band = RobotConstants.Controls.STICK_DEADBAND;
        double scale = slow ? clamp01(RobotConstants.Drive.SLOW_MODE_SCALE) : 1.0;
        double driveScale = clamp01(RobotConstants.Drive.TELEOP_DRIVE_SPEED) * scale;
        double turnScale = clamp01(RobotConstants.Drive.TELEOP_TURN_SPEED) * scale;
        double f = deadband(forward, band) * driveScale;
        double l = deadband(left, band) * driveScale;
        double t = deadband(turn, band) * turnScale;
        if (field) {
            double c = Math.cos(h);
            double s = Math.sin(h);
            double robotForward = f * c + l * s;
            double robotLeft = -f * s + l * c;
            f = robotForward;
            l = robotLeft;
        }
        commandForward = f;
        commandLeft = l;
        commandTurn = t;
        hasCommand = true;
        double[] p = teleOpPowers(f, l, t);
        apply(p[0], p[1], p[2], p[3]);
    }

    /**
     * Wheel powers {fl, fr, bl, br} for robot-relative forward, left, and counter-clockwise turn powers: the project's
     * mecanum math (with its strafe multiplier) plus the turn, then all four scaled down together when one exceeds 1.
     */
    double[] teleOpPowers(double forward, double left, double turn) {
        double[] p = mecanum.wheelSpeeds(forward, left, 0);
        p[DriveIO.FRONT_LEFT] -= turn;
        p[DriveIO.FRONT_RIGHT] += turn;
        p[DriveIO.BACK_LEFT] -= turn;
        p[DriveIO.BACK_RIGHT] += turn;
        return desaturate(p);
    }

    /** Stops all four wheels. */
    @Override
    public void stop() {
        hasCommand = false;
        apply(0, 0, 0, 0);
    }

    // ------------------------------------------------------------------------------------------------ autos

    /** The localizer's pose {x, y, headingRad} in the project frame (inches, radians). */
    @Override
    public double[] pose() {
        return autoDrivetrain.pose();
    }

    /** Resets the localizer to this pose (project frame, inches, radians). */
    @Override
    public void setPose(double x, double y, double headingRad) {
        autoDrivetrain.setPose(x, y, headingRad);
    }

    /**
     * The auto runner's field-relative command (in/s, in/s, rad/s, project frame), turned into wheel powers by
     * {@link KineticDrivetrains#mecanum} and the project's feedforward.
     */
    @Override
    public void driveFieldRelative(double vxInPerS, double vyInPerS, double omegaRadPerS) {
        hasCommand = false;
        autoDrivetrain.driveFieldRelative(vxInPerS, vyInPerS, omegaRadPerS);
        apply(staged[0], staged[1], staged[2], staged[3]);
    }

    // ------------------------------------------------------------------------------------------------ every loop

    /**
     * Call once per loop, after driving: reads the wheel velocities and, when the project's feedforward is in volts,
     * the battery voltage on the first loop and then every {@code RobotConstants.Drive.BATTERY_EVERY_LOOPS} loops
     * (each hub's voltage is a separate bus read, not part of the bulk cache; Kinetic's drive and mechanism tuners use
     * the same spacing by default), then publishes the drive's Kinetic topics. Each reading moves the filtered voltage
     * by {@code RobotConstants.Drive.BATTERY_FILTER} of the difference; volts-mode feedforward divides by the filtered
     * voltage, so a short dip does not jerk the robot.
     */
    @Override
    public void update() {
        io.readVelocities(velocities);
        for (int i = 0; i < 4; i++) if (Math.abs(velocities[i]) > 0) counted[i] = true; // NaN: no reading
        if (mecanum.isVolts() && (!batteryRead
                || ++loopsSinceBattery >= Math.max(1, RobotConstants.Drive.BATTERY_EVERY_LOOPS))) {
            batteryRead = true;
            loopsSinceBattery = 0;
            double v = io.batteryVolts();
            if (v > 0 && !Double.isInfinite(v)) {
                double share = clamp01(RobotConstants.Drive.BATTERY_FILTER);
                filteredVolts = Double.isNaN(filteredVolts) ? v : filteredVolts + share * (v - filteredVolts);
                mecanum.batteryVolts(filteredVolts);
            }
        }
        if (telemetry == null) return;
        telemetry.wheels(powers[0], powers[1], powers[2], powers[3])
                .wheelVelocities(velocities[0], velocities[1], velocities[2], velocities[3]);
        double[] chassis = chassisSpeeds();
        if (chassis != null) telemetry.chassis(chassis[0], chassis[1], chassis[2]);
        if (hasCommand) telemetry.command(commandForward, commandLeft, commandTurn);
        telemetry.send();
    }

    /**
     * The measured robot-relative chassis speeds {forward in/s, left in/s, counter-clockwise rad/s} from the last
     * {@link #update()}'s wheel velocities, {@code RobotConstants.Drive}'s wheel diameter and gear ratio (motor output
     * turns per wheel turn), and the resolved ticks per revolution ({@code Drive.TICKS_PER_REV}, or the drive motor's
     * while it is 0); null when those facts or the project's track width and wheelbase are not usable. The turn rate
     * divides by the project's turn radius ({@code KineticProject.effectiveRadiusIn()}); for an X-drive, forward and
     * left also divide by cos 45 deg, because each wheel rolls cos 45 deg of the chassis motion along its axis.
     */
    public double[] chassisSpeeds() {
        double inPerTick = inPerTick(resolved);
        if (!(inPerTick > 0) || !(turnRadiusIn > 0)) return null;
        double[] out = new double[3];
        motion(velocities[DriveIO.FRONT_LEFT] * inPerTick, velocities[DriveIO.FRONT_RIGHT] * inPerTick,
                velocities[DriveIO.BACK_LEFT] * inPerTick, velocities[DriveIO.BACK_RIGHT] * inPerTick, out);
        return out;
    }

    @Override
    public void askedMotion(double[] out) {
        motion(moving(powers[DriveIO.FRONT_LEFT]) * maxWheelSpeedIn, moving(powers[DriveIO.FRONT_RIGHT]) * maxWheelSpeedIn,
                moving(powers[DriveIO.BACK_LEFT]) * maxWheelSpeedIn, moving(powers[DriveIO.BACK_RIGHT]) * maxWheelSpeedIn,
                out);
    }

    @Override
    public boolean measuredMotion(double[] out) {
        double inPerTick = inPerTick(resolved);
        for (int i = 0; i < counted.length; i++) if (!counted[i]) return false;
        if (!(inPerTick > 0) || !(turnRadiusIn > 0)) return false;
        askedMotion(out);
        double share = rollingShare(powers, velocities, 4, maxWheelSpeedIn, inPerTick);
        for (int i = 0; i < 3; i++) out[i] *= share;
        return true;
    }

    /** Wheel travel per encoder tick in inches; 0 when the wheel diameter, gearing, or motor ticks are not usable. */
    static double inPerTick(Resolved resolved) {
        double ticksPerRev = resolved.driveTicksPerRev();
        double in = Math.PI * RobotConstants.Drive.WHEEL_DIAMETER_IN / (ticksPerRev * RobotConstants.Drive.GEAR_RATIO);
        return ticksPerRev > 0 && in > 0 && !Double.isInfinite(in) ? in : 0;
    }

    /** The part of a motor power that moves the robot: friction takes the first {@link #FRICTION_POWER}. */
    static double moving(double power) {
        return Math.signum(power) * Math.max(0, Math.abs(power) - FRICTION_POWER);
    }

    /**
     * How much of the asked wheel speed the first {@code n} wheels really turn at, from 0 to 1. Only sizes are used, not
     * directions, so an encoder that counts backward or is on another motor's port does no harm here.
     */
    static double rollingShare(double[] powers, double[] velocities, int n, double maxWheelSpeedIn, double inPerTick) {
        double asked = 0, rolls = 0;
        for (int i = 0; i < n; i++) {
            asked += Math.abs(moving(powers[i])) * maxWheelSpeedIn;
            double v = Math.abs(velocities[i]) * inPerTick;
            if (v > 0) rolls += v; // "not a number" counts as standing still
        }
        return asked > 0 ? Math.min(1, rolls / asked) : 0;
    }

    /** The robot's motion {forward, left, turn} from the four wheel speeds (inches per second). */
    private void motion(double fl, double fr, double bl, double br, double[] out) {
        out[0] = (fl + fr + bl + br) / 4 * axisScale;
        out[1] = (-fl + fr + bl - br) / 4 / strafeMultiplier * axisScale;
        out[2] = turnRadiusIn > 0 ? (-fl + fr - bl + br) / 4 / turnRadiusIn : 0;
    }

    /** The filtered battery voltage volts-mode feedforward divides by; NaN before the first good reading. */
    double filteredBatteryVolts() {
        return filteredVolts;
    }

    /** The last power sent to a wheel ({@link DriveIO#FRONT_LEFT} and so on). */
    public double power(int wheel) {
        return powers[wheel];
    }

    // ------------------------------------------------------------------------------------------------ helpers

    private void apply(double fl, double fr, double bl, double br) {
        powers[0] = finite(fl);
        powers[1] = finite(fr);
        powers[2] = finite(bl);
        powers[3] = finite(br);
        io.setPowers(powers[0], powers[1], powers[2], powers[3]);
    }

    /** Divides all four powers by the largest magnitude when it exceeds 1, so their ratios are kept. */
    static double[] desaturate(double[] p) {
        double max = 1;
        for (double v : p) max = Math.max(max, Math.abs(v));
        if (max > 1) {
            for (int i = 0; i < p.length; i++) p[i] /= max;
        }
        return p;
    }

    /** 0 inside the deadband, else the reading unchanged. */
    static double deadband(double value, double band) {
        if (Double.isNaN(value) || Double.isInfinite(value)) return 0;
        return Math.abs(value) <= Math.max(0, band) ? 0 : value;
    }

    static double clamp01(double v) {
        return Double.isNaN(v) ? 0 : Math.max(0, Math.min(1, v));
    }

    static double finite(double v) {
        return Double.isNaN(v) || Double.isInfinite(v) ? 0 : v;
    }

    /** Used when no pose source is given: the robot sits at the origin facing 0. */
    static final KineticDrivetrains.PoseSource NO_POSE = new KineticDrivetrains.PoseSource() {
        @Override
        public double[] pose() {
            return new double[]{0, 0, 0};
        }

        @Override
        public void setPose(double x, double y, double headingRad) {
            // nothing to reset
        }
    };

    /**
     * One wheel as {@link KineticDrivetrains#mecanum} (or {@link KineticDrivetrains#tank}) sees it: an object with
     * {@code setPower(double)}. It only stores the power; the drive's {@code driveFieldRelative} then sends all four to
     * the {@link DriveIO} in one call.
     */
    public static final class Wheel {
        private final double[] target;
        private final int index;

        Wheel(double[] target, int index) {
            this.target = target;
            this.index = index;
        }

        public void setPower(double power) {
            target[index] = power;
        }
    }
}
