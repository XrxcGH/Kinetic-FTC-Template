// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.localization;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.Resolved;

/**
 * The goBILDA Pinpoint odometry computer (the SDK's {@code GoBildaPinpointDriver}): two pods and its own IMU; it
 * computes the pose itself, so this class only sets it up and reads it.
 *
 * <p>Setup from {@code RobotConstants.Localizer}, in goBILDA's own convention (the values Drive Tuning writes, signs
 * kept as goBILDA documents them): {@code PINPOINT_X_POD_OFFSET_IN} is how far left of the tracking center the forward
 * (x) pod is, {@code PINPOINT_Y_POD_OFFSET_IN} how far forward the strafe (y) pod is, and the two pod directions.
 * The pod resolution follows the Pinpoint rule ({@link Resolved#applyPinpoint}): while
 * {@code PINPOINT_POD_TICKS_PER_MM} is 0 and {@code Setup.ODOMETRY_POD} is a goBILDA pod, the driver's own setting for
 * that pod; otherwise the field in mm, so a typed or measured value always reaches the Pinpoint. The Pinpoint keeps
 * none of them through a power cycle, so they are sent every time the localizer is built.
 *
 * <p>Building it resets the pose and recalibrates the Pinpoint's IMU, which takes about a quarter second with the robot
 * still ({@link #status()} shows CALIBRATING meanwhile). One I2C read per {@link #update()}.
 *
 * <p>A read counts only while the Pinpoint says READY; {@link PoseWatch} decides when a run of bad reads means the pose
 * is lost.
 */
public class PinpointLocalizer extends Localizers.Base {
    private final GoBildaPinpointDriver pinpoint;
    private final Resolved resolved;

    /** The Pinpoint named {@code RobotConstants.Hardware.PINPOINT}, set up from {@code RobotConstants.Localizer}. */
    public PinpointLocalizer(HardwareMap hardwareMap) {
        this(hardwareMap, null);
    }

    /**
     * The Pinpoint named {@code RobotConstants.Hardware.PINPOINT}, with these resolved pod ticks (null:
     * {@link Resolved#fromConstants()}).
     */
    public PinpointLocalizer(HardwareMap hardwareMap, Resolved resolved) {
        this(hardwareMap.get(GoBildaPinpointDriver.class, RobotConstants.Hardware.PINPOINT), new VisionCorrection(),
                resolved);
    }

    /** A Pinpoint already taken from the hardware map, set up from {@code RobotConstants.Localizer}. */
    public PinpointLocalizer(GoBildaPinpointDriver pinpoint, VisionCorrection correction) {
        this(pinpoint, correction, null);
    }

    /**
     * A Pinpoint already taken from the hardware map, with these resolved pod ticks (null:
     * {@link Resolved#fromConstants()}).
     *
     * @throws IllegalStateException when the field is 0 and {@code Setup.ODOMETRY_POD} gives no pod (the setup check
     *                               reports it first)
     */
    public PinpointLocalizer(GoBildaPinpointDriver pinpoint, VisionCorrection correction, Resolved resolved) {
        super(correction);
        this.pinpoint = pinpoint;
        this.resolved = resolved == null ? Resolved.fromConstants() : resolved;
        sendSettings();
        pinpoint.resetPosAndIMU();
    }

    @Override
    protected void startAgain() {
        sendSettings();
    }

    private void sendSettings() {
        pinpoint.setOffsets(RobotConstants.Localizer.PINPOINT_X_POD_OFFSET_IN,
                RobotConstants.Localizer.PINPOINT_Y_POD_OFFSET_IN, DistanceUnit.INCH);
        resolved.applyPinpoint(Resolved.sink(pinpoint));
        pinpoint.setEncoderDirections(direction(RobotConstants.Localizer.PINPOINT_X_DIRECTION),
                direction(RobotConstants.Localizer.PINPOINT_Y_DIRECTION));
    }

    @Override
    protected boolean calibrating() {
        return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.CALIBRATING; // read by update()
    }

    @Override
    protected boolean sensorKeepsPose() {
        return true;
    }

    /** Built once; the names are for the Driver Station. */
    @Override
    protected PodWatch pods() {
        return new PodWatch(new String[]{"the Pinpoint's X pod (forward)", "the Pinpoint's Y pod (sideways)",
                        "the Pinpoint's gyro"},
                new String[]{"Localizer.PINPOINT_X_DIRECTION", "Localizer.PINPOINT_Y_DIRECTION",
                        "that the Pinpoint is mounted label up"},
                new boolean[]{false, false, true});
    }

    /** The driver, for anything this class does not cover (for example its yaw scalar). */
    public GoBildaPinpointDriver driver() {
        return pinpoint;
    }

    @Override
    protected void read(double nowMs) {
        pinpoint.update();
        // a Pinpoint that is unplugged, restarting, or missing a pod still gives a pose, only a wrong one
        GoBildaPinpointDriver.DeviceStatus s = pinpoint.getDeviceStatus();
        if (s != GoBildaPinpointDriver.DeviceStatus.READY) {
            // the heading comes from the Pinpoint's own gyro, so a missing pod leaves it right
            if (s == GoBildaPinpointDriver.DeviceStatus.FAULT_X_POD_NOT_DETECTED
                    || s == GoBildaPinpointDriver.DeviceStatus.FAULT_Y_POD_NOT_DETECTED
                    || s == GoBildaPinpointDriver.DeviceStatus.FAULT_NO_PODS_DETECTED) {
                headingAnyway = DeadWheelMath.wrap(pinpoint.getHeading(AngleUnit.RADIANS));
            }
            throw new IllegalStateException("the Pinpoint says " + (s == null ? "nothing" : s.name()));
        }
        double x = pinpoint.getPosX(DistanceUnit.INCH);
        double y = pinpoint.getPosY(DistanceUnit.INCH);
        double h = pinpoint.getHeading(AngleUnit.RADIANS);
        pose[0] = x;
        pose[1] = y;
        pose[2] = DeadWheelMath.wrap(h);
        headingAnyway = pose[2]; // a pod that answers again brings a wrong place, but not a wrong heading
        // the Pinpoint reports field-relative velocity
        double vx = pinpoint.getVelX(DistanceUnit.INCH);
        double vy = pinpoint.getVelY(DistanceUnit.INCH);
        double omega = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        if (Double.isNaN(vx) || Double.isNaN(vy) || Double.isNaN(omega)) return;
        velocity[0] = vx;
        velocity[1] = vy;
        velocity[2] = omega;
    }

    @Override
    protected void writePose(double x, double y, double headingRad) {
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.RADIANS, headingRad));
    }

    @Override
    protected String deviceStatus() {
        GoBildaPinpointDriver.DeviceStatus s = pinpoint.getDeviceStatus(); // read by update(), no extra I2C
        return s == null ? "no status" : s.name();
    }

    @Override
    public String type() {
        return Localizers.PINPOINT;
    }

    private static GoBildaPinpointDriver.EncoderDirection direction(RobotConstants.EncoderDirection d) {
        return d == RobotConstants.EncoderDirection.REVERSED ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                : GoBildaPinpointDriver.EncoderDirection.FORWARD;
    }
}
