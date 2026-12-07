package org.firstinspires.ftc.teamcode.subsystems.localization;

import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * The SparkFun Optical Tracking Odometry Sensor (the SDK's {@code SparkFunOTOS}): it computes the pose itself, so this
 * class only sets it up and reads it.
 *
 * <p>Setup from {@code RobotConstants.Localizer}: the offset ({@code OTOS_OFFSET_X_IN}, {@code OTOS_OFFSET_Y_IN},
 * {@code OTOS_OFFSET_HEADING_DEG}) goes to the OTOS as it is, and so do the linear and angular scalars. The pose this
 * class reads is the OTOS's pose as it is, with x as the robot's forward: the OTOS's offset heading is the angle from
 * the robot's front to the sensor's X arrow, counterclockwise, and its offset is then measured in that frame (x
 * forward, y left), as Drive Tuning measures it. The OTOS keeps none of these through a power cycle, so they are sent
 * every time the localizer is built.
 *
 * <p>Building it calibrates the OTOS's IMU (about 0.6 s, robot still) and resets tracking. One I2C read per
 * {@link #update()}.
 */
public class OtosLocalizer extends Localizers.Base {
    private final SparkFunOTOS otos;
    private final SparkFunOTOS.Pose2D p = new SparkFunOTOS.Pose2D();
    private final SparkFunOTOS.Pose2D v = new SparkFunOTOS.Pose2D();
    private final SparkFunOTOS.Pose2D a = new SparkFunOTOS.Pose2D();
    private final String setupStatus;

    /** The OTOS named {@code RobotConstants.Hardware.OTOS}, set up from {@code RobotConstants.Localizer}. */
    public OtosLocalizer(HardwareMap hardwareMap) {
        this(hardwareMap.get(SparkFunOTOS.class, RobotConstants.Hardware.OTOS), new VisionCorrection());
    }

    /** An OTOS already taken from the hardware map, set up from {@code RobotConstants.Localizer}. */
    public OtosLocalizer(SparkFunOTOS otos, VisionCorrection correction) {
        super(correction);
        this.otos = otos;
        otos.setLinearUnit(DistanceUnit.INCH);
        otos.setAngularUnit(AngleUnit.RADIANS);
        otos.setOffset(new SparkFunOTOS.Pose2D(RobotConstants.Localizer.OTOS_OFFSET_X_IN,
                RobotConstants.Localizer.OTOS_OFFSET_Y_IN,
                Math.toRadians(RobotConstants.Localizer.OTOS_OFFSET_HEADING_DEG)));
        boolean linear = otos.setLinearScalar(RobotConstants.Localizer.OTOS_LINEAR_SCALAR);
        boolean angular = otos.setAngularScalar(RobotConstants.Localizer.OTOS_ANGULAR_SCALAR);
        boolean connected = otos.isConnected();
        otos.calibrateImu();
        otos.resetTracking();
        if (!connected) {
            setupStatus = "not connected: check the I2C port and the name " + RobotConstants.Hardware.OTOS;
        } else if (!linear || !angular) {
            setupStatus = "scalar refused: the OTOS takes " + SparkFunOTOS.MIN_SCALAR + " to " + SparkFunOTOS.MAX_SCALAR;
        } else {
            setupStatus = "READY";
        }
    }

    /** The driver, for anything this class does not cover. */
    public SparkFunOTOS driver() {
        return otos;
    }

    @Override
    protected void read(double nowMs) {
        otos.getPosVelAcc(p, v, a); // one I2C burst, in inches and radians (set above)
        if (Double.isNaN(p.x) || Double.isNaN(p.y) || Double.isNaN(p.h)) return;
        pose[0] = p.x;
        pose[1] = p.y;
        pose[2] = DeadWheelMath.wrap(p.h);
        // the OTOS reports field-relative velocity
        velocity[0] = v.x;
        velocity[1] = v.y;
        velocity[2] = v.h;
    }

    @Override
    protected void writePose(double x, double y, double headingRad) {
        otos.setPosition(new SparkFunOTOS.Pose2D(x, y, headingRad));
    }

    @Override
    protected String deviceStatus() {
        return setupStatus;
    }

    @Override
    public String type() {
        return Localizers.OTOS;
    }
}
