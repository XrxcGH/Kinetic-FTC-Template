package org.firstinspires.ftc.teamcode.subsystems.localization;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * The goBILDA Pinpoint odometry computer (the SDK's {@code GoBildaPinpointDriver}): two pods and its own IMU; it
 * computes the pose itself, so this class only sets it up and reads it.
 *
 * <p>Setup from {@code RobotConstants.Localizer}, in goBILDA's own convention (the values Drive Tuning writes, signs
 * kept as goBILDA documents them): {@code PINPOINT_X_POD_OFFSET_IN} is how far left of the tracking center the forward
 * (x) pod is, {@code PINPOINT_Y_POD_OFFSET_IN} how far forward the strafe (y) pod is, {@code PINPOINT_POD_TICKS_PER_MM}
 * the pod resolution, and the two pod directions. The Pinpoint keeps none of them through a power cycle, so they are
 * sent every time the localizer is built.
 *
 * <p>Building it resets the pose and recalibrates the Pinpoint's IMU, which takes about a quarter second with the robot
 * still ({@link #status()} shows CALIBRATING meanwhile). One I2C read per {@link #update()}.
 */
public class PinpointLocalizer extends Localizers.Base {
    private final GoBildaPinpointDriver pinpoint;

    /** The Pinpoint named {@code RobotConstants.Hardware.PINPOINT}, set up from {@code RobotConstants.Localizer}. */
    public PinpointLocalizer(HardwareMap hardwareMap) {
        this(hardwareMap.get(GoBildaPinpointDriver.class, RobotConstants.Hardware.PINPOINT), new VisionCorrection());
    }

    /** A Pinpoint already taken from the hardware map, set up from {@code RobotConstants.Localizer}. */
    public PinpointLocalizer(GoBildaPinpointDriver pinpoint, VisionCorrection correction) {
        super(correction);
        this.pinpoint = pinpoint;
        pinpoint.setOffsets(RobotConstants.Localizer.PINPOINT_X_POD_OFFSET_IN,
                RobotConstants.Localizer.PINPOINT_Y_POD_OFFSET_IN, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(RobotConstants.Localizer.PINPOINT_POD_TICKS_PER_MM, DistanceUnit.MM);
        pinpoint.setEncoderDirections(direction(RobotConstants.Localizer.PINPOINT_X_DIRECTION),
                direction(RobotConstants.Localizer.PINPOINT_Y_DIRECTION));
        pinpoint.resetPosAndIMU();
    }

    /** The driver, for anything this class does not cover (for example its yaw scalar). */
    public GoBildaPinpointDriver driver() {
        return pinpoint;
    }

    @Override
    protected void read(double nowMs) {
        pinpoint.update();
        double x = pinpoint.getPosX(DistanceUnit.INCH);
        double y = pinpoint.getPosY(DistanceUnit.INCH);
        double h = pinpoint.getHeading(AngleUnit.RADIANS);
        // a bad read gives NaN: keep the last pose and velocity
        if (Double.isNaN(x) || Double.isNaN(y) || Double.isNaN(h)) return;
        pose[0] = x;
        pose[1] = y;
        pose[2] = DeadWheelMath.wrap(h);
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
