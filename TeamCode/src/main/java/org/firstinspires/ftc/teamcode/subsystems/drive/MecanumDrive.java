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

/**
 * The mecanum drive: TeleOp driving (robot-centric or field-centric, with slow mode) and the {@link KineticDrivetrain}
 * the Auto Builder's autos drive through. Both use Kinetic's {@link KineticMecanum} built from the project's robot block
 * (track width, wheelbase, max wheel speed, and strafe multiplier in kinetic.project.json), so TeleOp and autos share
 * one set of wheel math.
 *
 * <pre>
 *   MecanumDrive drive = new MecanumDrive(new DriveIOHardware(hardwareMap), localizer);   // a PoseSource
 *   KineticAuto.configure(drive);                         // autos: the auto runner calls driveFieldRelative
 *   // every TeleOp loop:
 *   drive.drive(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, slowHeld);
 *   drive.update();                                       // once per loop: velocities, battery, and Kinetic topics
 * </pre>
 *
 * <p>Conventions: forward is positive, left is positive, and turning counter-clockwise is positive (the Kinetic
 * convention). A gamepad stick's y reads negative when pushed up and its x reads positive when pushed right, hence the
 * minus signs above.
 *
 * <p>The heading for field-centric driving comes from the {@link KineticDrivetrains.PoseSource} (the localizer), in
 * radians, counter-clockwise positive. With no pose source the drive is robot-centric only.
 *
 * <p>Publishes under "Drive/" through {@link Kinetic#drive(String)}: the four wheel powers and velocities, the measured
 * robot-relative chassis speeds, and the TeleOp command (the app's Mecanum widget and Driver page read them).
 */
public class MecanumDrive implements KineticDrivetrain {
    /** The Kinetic topic group the drive publishes under. */
    public static final String TOPIC_NAME = "Drive";

    private final DriveIO io;
    private final KineticDrivetrains.PoseSource poseSource;
    private final KineticMecanum mecanum;
    private final KineticDrivetrain autoDrivetrain;
    private final KineticDrive telemetry;
    private final double strafeMultiplier;
    private final double turnRadiusIn;

    /** Auto powers land here (through the four {@link Wheel}s), then go to the hardware in one call. */
    private final double[] staged = new double[4];
    private final double[] powers = new double[4];
    private final double[] velocities = new double[4];

    /** The last value seen in {@code RobotConstants.Drive.FIELD_CENTRIC}, so a live change in Kinetic is followed. */
    private boolean fieldCentricConstant = RobotConstants.Drive.FIELD_CENTRIC;
    private boolean fieldCentric = fieldCentricConstant;
    private boolean batteryRead;
    private int loopsSinceBattery;
    private double headingOffsetRad;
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
     * use both).
     */
    public MecanumDrive(DriveIO io, KineticDrivetrains.PoseSource poseSource, KineticProject project,
            KineticDrive telemetry) {
        if (io == null) throw new IllegalArgumentException("MecanumDrive needs a DriveIO");
        KineticProject p = project == null ? KineticProject.defaults() : project;
        KineticRobotConfig robot = p.robot;
        this.io = io;
        this.poseSource = poseSource == null ? NO_POSE : poseSource;
        this.telemetry = telemetry;
        this.mecanum = KineticMecanum.fromProject(p);
        this.strafeMultiplier = robot.strafeMultiplierOrDefault();
        double r = (robot.trackWidthIn + robot.wheelbaseIn) / 2;
        this.turnRadiusIn = r > 0 ? r : 0;
        this.autoDrivetrain = KineticDrivetrains.mecanum(this.poseSource, mecanum, new Wheel(staged, DriveIO.FRONT_LEFT),
                new Wheel(staged, DriveIO.FRONT_RIGHT), new Wheel(staged, DriveIO.BACK_LEFT),
                new Wheel(staged, DriveIO.BACK_RIGHT));
    }

    // ------------------------------------------------------------------------------------------------ TeleOp

    /**
     * Drives from stick values, each from -1 to 1: {@code forward} (positive forward), {@code left} (positive left), and
     * {@code turn} (positive counter-clockwise). Readings inside {@code RobotConstants.Controls.STICK_DEADBAND} count
     * as zero; the drive and turn speed caps and, while {@code slow} is true, the slow mode scale apply; in
     * field-centric mode forward and left are relative to the field (the heading set by {@link #resetHeading()}).
     * When a wheel would need more than full power, all four scale down together, so the direction is kept.
     */
    public void drive(double forward, double left, double turn, boolean slow) {
        double band = RobotConstants.Controls.STICK_DEADBAND;
        double scale = slow ? clamp01(RobotConstants.Drive.SLOW_MODE_SCALE) : 1.0;
        double driveScale = clamp01(RobotConstants.Drive.TELEOP_DRIVE_SPEED) * scale;
        double turnScale = clamp01(RobotConstants.Drive.TELEOP_TURN_SPEED) * scale;
        double f = deadband(forward, band) * driveScale;
        double l = deadband(left, band) * driveScale;
        double t = deadband(turn, band) * turnScale;
        if (isFieldCentric()) {
            double h = heading() - headingOffsetRad;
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
    public void stop() {
        hasCommand = false;
        apply(0, 0, 0, 0);
    }

    /** Makes the robot's current heading "forward" for field-centric driving (the driver's reset button). */
    public void resetHeading() {
        headingOffsetRad = heading();
    }

    /** Sets which heading counts as "forward" for field-centric driving, in radians (counter-clockwise positive). */
    public void setHeadingOffset(double headingRad) {
        headingOffsetRad = Double.isNaN(headingRad) || Double.isInfinite(headingRad) ? 0 : headingRad;
    }

    /** The heading that counts as "forward" for field-centric driving, in radians. */
    public double headingOffset() {
        return headingOffsetRad;
    }

    /**
     * True: the sticks drive relative to the field; false: relative to the robot. Starts from
     * {@code RobotConstants.Drive.FIELD_CENTRIC}, and a live change to that constant switches the mode again.
     */
    public boolean isFieldCentric() {
        followFieldCentricConstant();
        return fieldCentric;
    }

    /** Drives field-centric (true) or robot-centric (false) until the next toggle or change to the constant. */
    public void setFieldCentric(boolean on) {
        followFieldCentricConstant();
        fieldCentric = on;
    }

    /** Switches between field-centric and robot-centric driving (the driver's toggle button). */
    public void toggleFieldCentric() {
        followFieldCentricConstant();
        fieldCentric = !fieldCentric;
    }

    /** Adopts {@code RobotConstants.Drive.FIELD_CENTRIC} when it changed since it was last seen (tuned live). */
    private void followFieldCentricConstant() {
        boolean constant = RobotConstants.Drive.FIELD_CENTRIC;
        if (constant != fieldCentricConstant) {
            fieldCentricConstant = constant;
            fieldCentric = constant;
        }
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
    public void update() {
        io.readVelocities(velocities);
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
     * {@link #update()}'s wheel velocities and {@code RobotConstants.Drive}'s wheel diameter, ticks per revolution, and
     * gear ratio (motor output turns per wheel turn); null when those facts or the project's track width and wheelbase
     * are not usable.
     */
    public double[] chassisSpeeds() {
        double ticksPerRev = RobotConstants.Drive.TICKS_PER_REV;
        double inPerTick = Math.PI * RobotConstants.Drive.WHEEL_DIAMETER_IN
                / (ticksPerRev * RobotConstants.Drive.GEAR_RATIO);
        if (!(ticksPerRev > 0) || !(inPerTick > 0) || Double.isInfinite(inPerTick) || !(turnRadiusIn > 0)) return null;
        double fl = velocities[DriveIO.FRONT_LEFT] * inPerTick;
        double fr = velocities[DriveIO.FRONT_RIGHT] * inPerTick;
        double bl = velocities[DriveIO.BACK_LEFT] * inPerTick;
        double br = velocities[DriveIO.BACK_RIGHT] * inPerTick;
        double forward = (fl + fr + bl + br) / 4;
        double left = (-fl + fr + bl - br) / 4 / strafeMultiplier;
        double omega = (-fl + fr - bl + br) / 4 / turnRadiusIn;
        return new double[]{forward, left, omega};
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

    /** The pose source's heading in radians; 0 when it has none. */
    private double heading() {
        double[] p = poseSource.pose();
        return p != null && p.length > 2 && !Double.isNaN(p[2]) && !Double.isInfinite(p[2]) ? p[2] : 0;
    }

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

    private static double clamp01(double v) {
        return Double.isNaN(v) ? 0 : Math.max(0, Math.min(1, v));
    }

    private static double finite(double v) {
        return Double.isNaN(v) || Double.isInfinite(v) ? 0 : v;
    }

    /** Used when no pose source is given: the robot sits at the origin facing 0. */
    private static final KineticDrivetrains.PoseSource NO_POSE = new KineticDrivetrains.PoseSource() {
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
     * One wheel as {@link KineticDrivetrains#mecanum} sees it: an object with {@code setPower(double)}. It only stores
     * the power; {@link #driveFieldRelative} then sends all four to the {@link DriveIO} in one call.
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
