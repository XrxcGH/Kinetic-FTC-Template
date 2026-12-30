// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.kinetic.Kinetic;
import com.kinetic.KineticDrive;
import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticDrivetrain;
import com.kinetic.auto.KineticDrivetrains;
import com.kinetic.auto.KineticProject;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.Resolved;

/**
 * The tank (differential) drive, for the project's {@code robot.drivetrain = "tank"}: TeleOp arcade driving (forward
 * and turn, with slow mode) and the {@link KineticDrivetrain} the Auto Builder's autos drive through (Kinetic's tank
 * adapter, {@link KineticDrivetrains#tank(KineticDrivetrains.PoseSource, KineticProject, Object[], Object[])}, which
 * reads the project's track width and max wheel speed).
 *
 * <pre>
 *   DriveIOHardware io = DriveIOHardware.tank(hardwareMap);  // front pair; the back pair when both are configured
 *   TankDrive drive = new TankDrive(io, localizer, io.hasBackPair());
 *   drive.drive(-gamepad1.left_stick_y, 0, -gamepad1.right_stick_x, slowHeld);
 *   drive.update();                                          // once per loop: velocities and Kinetic topics
 * </pre>
 *
 * <p>The motors: front left and front right are each side's required motor, and back left and back right an optional
 * second pair (both or neither); each side's motors get the same power. A tank drive cannot move sideways, so the left
 * stick's x is ignored, and field-centric driving drives robot-centric. TeleOp uses the same deadband, speed caps,
 * slow mode, and desaturation as {@link MecanumDrive}: with no strafe, both give the same powers.
 *
 * <p>Publishes under "Drive/" through {@link Kinetic#drive(String)}, as {@link MecanumDrive} does, in the library's
 * two-sided form: the left and right powers and velocities, the measured robot-relative chassis speeds (left is
 * always 0), and the TeleOp command (strafe is always 0).
 */
public class TankDrive implements Drive {
    private final DriveIO io;
    private final boolean backPair;
    private final KineticDrivetrain autoDrivetrain;
    private final KineticDrive telemetry;
    /** The drive ticks per revolution: {@code Drive.TICKS_PER_REV}, or the drive motor's while it is 0. */
    private final Resolved resolved;
    /** Half the track width (in), the turn radius of a tank drive. */
    private final double halfTrackIn;
    private final double maxWheelSpeedIn;

    /** Auto powers land here (through the four {@link MecanumDrive.Wheel}s), then go to the hardware in one call. */
    private final double[] staged = new double[4];
    private final double[] powers = new double[4];
    private final double[] velocities = new double[4];
    /** Whether each wheel's encoder ever counted. */
    private final boolean[] counted = new boolean[4];

    private double commandForward;
    private double commandTurn;
    private boolean hasCommand;

    /**
     * The drive for the robot: the auto adapter from the Auto Builder project ({@link KineticAuto#project()}) and
     * topics under {@link #TOPIC_NAME}. {@code poseSource} may be null (no autos); {@code backPair} is true when back
     * left and back right are configured too ({@link DriveIOHardware#hasBackPair()}).
     */
    public TankDrive(DriveIO io, KineticDrivetrains.PoseSource poseSource, boolean backPair) {
        this(io, poseSource, backPair, KineticAuto.project(), Kinetic.drive(TOPIC_NAME));
    }

    /**
     * The drive with an explicit project (null uses the project defaults) and telemetry (null publishes nothing; tests
     * use both), and the ticks {@code RobotConstants} resolves to ({@link Resolved#fromConstants()}).
     */
    public TankDrive(DriveIO io, KineticDrivetrains.PoseSource poseSource, boolean backPair, KineticProject project,
            KineticDrive telemetry) {
        this(io, poseSource, backPair, project, telemetry, null);
    }

    /**
     * As above, with these resolved ticks (the robot passes its setup's; null uses
     * {@link Resolved#fromConstants()}).
     */
    public TankDrive(DriveIO io, KineticDrivetrains.PoseSource poseSource, boolean backPair, KineticProject project,
            KineticDrive telemetry, Resolved resolved) {
        if (io == null) throw new IllegalArgumentException("TankDrive needs a DriveIO");
        this.resolved = resolved == null ? Resolved.fromConstants() : resolved;
        KineticProject p = project == null ? KineticProject.defaults() : project;
        this.io = io;
        this.backPair = backPair;
        this.telemetry = telemetry;
        this.maxWheelSpeedIn = p.robot.maxWheelSpeedIn;
        double half = p.robot.trackWidthIn / 2;
        this.halfTrackIn = half > 0 ? half : 0;
        KineticDrivetrains.PoseSource source = poseSource == null ? MecanumDrive.NO_POSE : poseSource;
        this.autoDrivetrain = KineticDrivetrains.tank(source, p,
                new Object[]{new MecanumDrive.Wheel(staged, DriveIO.FRONT_LEFT),
                        new MecanumDrive.Wheel(staged, DriveIO.BACK_LEFT)},
                new Object[]{new MecanumDrive.Wheel(staged, DriveIO.FRONT_RIGHT),
                        new MecanumDrive.Wheel(staged, DriveIO.BACK_RIGHT)});
    }

    // ------------------------------------------------------------------------------------------------ TeleOp

    /**
     * Drives from stick values, each from -1 to 1: {@code forward} (positive forward) and {@code turn} (positive
     * counter-clockwise); {@code left} is ignored (a tank drive cannot strafe). Readings inside
     * {@code RobotConstants.Controls.STICK_DEADBAND} count as zero; the drive and turn speed caps and, while
     * {@code slow} is true, the slow mode scale apply. When a side would need more than full power, both sides scale
     * down together, so the arc is kept.
     */
    @Override
    public void drive(double forward, double left, double turn, boolean slow) {
        double band = RobotConstants.Controls.STICK_DEADBAND;
        double scale = slow ? MecanumDrive.clamp01(RobotConstants.Drive.SLOW_MODE_SCALE) : 1.0;
        double driveScale = MecanumDrive.clamp01(RobotConstants.Drive.TELEOP_DRIVE_SPEED) * scale;
        double turnScale = MecanumDrive.clamp01(RobotConstants.Drive.TELEOP_TURN_SPEED) * scale;
        double f = MecanumDrive.deadband(forward, band) * driveScale;
        double t = MecanumDrive.deadband(turn, band) * turnScale;
        commandForward = f;
        commandTurn = t;
        hasCommand = true;
        double[] p = teleOpPowers(f, t);
        apply(p[0], p[1]);
    }

    /** A tank drive cannot move sideways, so field-centric drives robot-centric: the heading is not used. */
    @Override
    public void driveFieldCentric(double forward, double left, double turn, boolean slow, double fieldHeadingRad) {
        drive(forward, left, turn, slow);
    }

    /**
     * Side powers {left, right} for forward and counter-clockwise turn powers (arcade mixing), both scaled down
     * together when one exceeds 1.
     */
    static double[] teleOpPowers(double forward, double turn) {
        return MecanumDrive.desaturate(new double[]{forward - turn, forward + turn});
    }

    /** Stops every wheel. */
    @Override
    public void stop() {
        hasCommand = false;
        apply(0, 0);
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
     * The auto runner's field-relative command (in/s, in/s, rad/s, project frame), turned into side powers by
     * Kinetic's tank adapter: a sideways error becomes a turn toward the path.
     */
    @Override
    public void driveFieldRelative(double vxInPerS, double vyInPerS, double omegaRadPerS) {
        hasCommand = false;
        autoDrivetrain.driveFieldRelative(vxInPerS, vyInPerS, omegaRadPerS);
        apply(staged[DriveIO.FRONT_LEFT], staged[DriveIO.FRONT_RIGHT]);
    }

    // ------------------------------------------------------------------------------------------------ every loop

    /** Call once per loop, after driving: reads the wheel velocities, then publishes the drive's Kinetic topics. */
    @Override
    public void update() {
        io.readVelocities(velocities);
        for (int i = 0; i < 4; i++) if (Math.abs(velocities[i]) > 0) counted[i] = true; // NaN: no reading
        if (telemetry == null) return;
        telemetry.wheels(powers[DriveIO.FRONT_LEFT], powers[DriveIO.FRONT_RIGHT])
                .wheelVelocities(sideVelocity(DriveIO.FRONT_LEFT, DriveIO.BACK_LEFT),
                        sideVelocity(DriveIO.FRONT_RIGHT, DriveIO.BACK_RIGHT));
        double[] chassis = chassisSpeeds();
        if (chassis != null) telemetry.chassis(chassis[0], chassis[1], chassis[2]);
        if (hasCommand) telemetry.command(commandForward, 0, commandTurn);
        telemetry.send();
    }

    /**
     * The measured robot-relative chassis speeds {forward in/s, left in/s (always 0), counter-clockwise rad/s} from
     * the last {@link #update()}'s wheel velocities (each side the mean of its configured motors) and
     * {@code RobotConstants.Drive}'s wheel diameter and gear ratio, and the resolved ticks per revolution
     * ({@code Drive.TICKS_PER_REV}, or the drive motor's while it is 0); null when those facts or the project's track
     * width are not usable.
     */
    public double[] chassisSpeeds() {
        double inPerTick = MecanumDrive.inPerTick(resolved);
        if (!(inPerTick > 0) || !(halfTrackIn > 0)) return null;
        double[] out = new double[3];
        motion(sideVelocity(DriveIO.FRONT_LEFT, DriveIO.BACK_LEFT) * inPerTick,
                sideVelocity(DriveIO.FRONT_RIGHT, DriveIO.BACK_RIGHT) * inPerTick, out);
        return out;
    }

    @Override
    public void askedMotion(double[] out) {
        motion(MecanumDrive.moving(powers[DriveIO.FRONT_LEFT]) * maxWheelSpeedIn,
                MecanumDrive.moving(powers[DriveIO.FRONT_RIGHT]) * maxWheelSpeedIn, out);
    }

    @Override
    public boolean measuredMotion(double[] out) {
        double inPerTick = MecanumDrive.inPerTick(resolved);
        int wheels = backPair ? 4 : 2;
        for (int i = 0; i < wheels; i++) if (!counted[i]) return false;
        if (!(inPerTick > 0) || !(halfTrackIn > 0)) return false;
        askedMotion(out);
        double share = MecanumDrive.rollingShare(powers, velocities, wheels, maxWheelSpeedIn, inPerTick);
        for (int i = 0; i < 3; i++) out[i] *= share;
        return true;
    }

    /** The robot's motion {forward, left, turn} from the two sides' speeds (inches per second). */
    private void motion(double left, double right, double[] out) {
        out[0] = (left + right) / 2;
        out[1] = 0;
        out[2] = halfTrackIn > 0 ? (right - left) / 2 / halfTrackIn : 0;
    }

    /** The last power sent to a wheel ({@link DriveIO#FRONT_LEFT} and so on); each side's motors share one power. */
    public double power(int wheel) {
        return powers[wheel];
    }

    /** Whether back left and back right are driven too. */
    public boolean hasBackPair() {
        return backPair;
    }

    // ------------------------------------------------------------------------------------------------ helpers

    /** One side's velocity (ticks/s): the mean of its front and back motors, or the front motor alone. */
    private double sideVelocity(int front, int back) {
        return backPair ? (velocities[front] + velocities[back]) / 2 : velocities[front];
    }

    private void apply(double left, double right) {
        double l = MecanumDrive.finite(left);
        double r = MecanumDrive.finite(right);
        powers[DriveIO.FRONT_LEFT] = l;
        powers[DriveIO.FRONT_RIGHT] = r;
        powers[DriveIO.BACK_LEFT] = l;
        powers[DriveIO.BACK_RIGHT] = r;
        io.setPowers(l, r, l, r);
    }
}
