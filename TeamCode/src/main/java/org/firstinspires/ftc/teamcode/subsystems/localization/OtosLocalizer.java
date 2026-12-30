// SPDX-License-Identifier: Apache-2.0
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
 * {@link #update()}, and two short ones every {@value #HEALTH_EVERY_MS} ms: an unplugged OTOS reads all zeros, which
 * looks like a real pose, so the OTOS is asked whether it is still there. {@link PoseWatch} decides when the pose is
 * lost.
 */
public class OtosLocalizer extends Localizers.Base {
    /** How often the OTOS is asked whether it is still there and well (two short extra I2C reads). */
    private static final double HEALTH_EVERY_MS = 100;

    private final SparkFunOTOS otos;
    private final SparkFunOTOS.Pose2D p = new SparkFunOTOS.Pose2D();
    private final SparkFunOTOS.Pose2D v = new SparkFunOTOS.Pose2D();
    private final SparkFunOTOS.Pose2D a = new SparkFunOTOS.Pose2D();
    private String setupStatus;
    /** What the last health check found; null while the OTOS is well. */
    private String healthProblem;
    private double healthMs = Double.NaN;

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
        unanswered = !setUp();
        otos.calibrateImu();
        otos.resetTracking();
    }

    /** Sends the settings and renews the status line; false when the OTOS does not answer. */
    private boolean setUp() {
        boolean scalars = sendOffsetAndScalars();
        boolean connected = otos.isConnected();
        if (!connected) {
            setupStatus = "not connected: check the I2C port and the name " + RobotConstants.Hardware.OTOS;
        } else if (!scalars) {
            setupStatus = "scalar refused: the OTOS takes " + SparkFunOTOS.MIN_SCALAR + " to " + SparkFunOTOS.MAX_SCALAR;
        } else {
            setupStatus = "READY";
        }
        return connected;
    }

    /** Sends the offset and both scalars; false when the OTOS refused a scalar. */
    private boolean sendOffsetAndScalars() {
        otos.setOffset(new SparkFunOTOS.Pose2D(RobotConstants.Localizer.OTOS_OFFSET_X_IN,
                RobotConstants.Localizer.OTOS_OFFSET_Y_IN,
                Math.toRadians(RobotConstants.Localizer.OTOS_OFFSET_HEADING_DEG)));
        boolean linear = otos.setLinearScalar(RobotConstants.Localizer.OTOS_LINEAR_SCALAR);
        boolean angular = otos.setAngularScalar(RobotConstants.Localizer.OTOS_ANGULAR_SCALAR);
        return linear && angular;
    }

    @Override
    protected void startAgain() {
        setUp();
    }

    @Override
    protected boolean sensorKeepsPose() {
        return true;
    }

    /** Built once; the names are for the Driver Station. */
    @Override
    protected PodWatch pods() {
        return new PodWatch(new String[]{"the OTOS (forward)", "the OTOS (sideways)", "the OTOS's gyro"},
                new String[]{"Localizer.OTOS_OFFSET_HEADING_DEG", "Localizer.OTOS_OFFSET_HEADING_DEG",
                        "that the OTOS faces the floor"},
                new boolean[]{false, false, true});
    }

    /** Asks the OTOS whether it is there and well, every {@link #HEALTH_EVERY_MS} and every loop while it is not. */
    private void checkHealth(double nowMs) {
        if (healthProblem == null && nowMs - healthMs < HEALTH_EVERY_MS) return;
        healthMs = nowMs;
        healthProblem = null;
        if (!otos.isConnected()) {
            healthProblem = "the OTOS does not answer";
            return;
        }
        SparkFunOTOS.Status s = otos.getStatus();
        if (s.errorPaa || s.errorLsm) healthProblem = "the OTOS reports a broken sensor chip";
    }

    /** The driver, for anything this class does not cover. */
    public SparkFunOTOS driver() {
        return otos;
    }

    @Override
    protected void read(double nowMs) {
        checkHealth(nowMs);
        if (healthProblem != null) throw new IllegalStateException(healthProblem);
        otos.getPosVelAcc(p, v, a); // one I2C burst, in inches and radians (set above)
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
