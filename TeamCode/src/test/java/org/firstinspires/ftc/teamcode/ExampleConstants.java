package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Test helper: gives a test a known robot whatever values the team typed into {@link RobotConstants}, and puts the
 * team's values back afterwards. So the tests keep passing when a team picks another motor, sensor, or mechanism.
 * <pre>
 *   private final ExampleConstants constants = new ExampleConstants();
 *   &#64;Before setUp()    { constants.install(); }
 *   &#64;After  tearDown() { constants.restore(); }
 * </pre>
 */
public final class ExampleConstants {
    private final Map<Field, Object> saved = new LinkedHashMap<Field, Object>();

    /** Remembers every value, then sets a mecanum robot with a Pinpoint, no camera, and no mechanism. */
    public ExampleConstants install() {
        saved.clear();
        save(RobotConstants.class);
        RobotConstants.Setup.DRIVE_MOTOR = "gobilda-5203-312";
        RobotConstants.Setup.ODOMETRY_POD = "gobilda-4bar";
        RobotConstants.Drive.WHEEL_DIAMETER_IN = 4.094;
        RobotConstants.Drive.TICKS_PER_REV = 0;
        RobotConstants.Drive.GEAR_RATIO = 1;
        RobotConstants.Drive.FRONT_LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;
        RobotConstants.Drive.BACK_LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;
        RobotConstants.Drive.FRONT_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
        RobotConstants.Drive.BACK_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
        RobotConstants.Drive.TELEOP_DRIVE_SPEED = 1;
        RobotConstants.Drive.TELEOP_TURN_SPEED = 0.8;
        RobotConstants.Drive.SLOW_MODE_SCALE = 0.4;
        RobotConstants.Drive.FIELD_CENTRIC = true;
        RobotConstants.Localizer.TYPE = "pinpoint";
        RobotConstants.Localizer.PINPOINT_POD_TICKS_PER_MM = 0;
        RobotConstants.Localizer.DEAD_WHEEL_TICKS_PER_IN = 0;
        RobotConstants.Localizer.PINPOINT_X_DIRECTION = RobotConstants.EncoderDirection.FORWARD;
        RobotConstants.Localizer.PINPOINT_Y_DIRECTION = RobotConstants.EncoderDirection.FORWARD;
        RobotConstants.Localizer.PAR_LEFT_DIRECTION = DcMotorSimple.Direction.FORWARD;
        RobotConstants.Localizer.PAR_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
        RobotConstants.Localizer.PERP_DIRECTION = DcMotorSimple.Direction.FORWARD;
        RobotConstants.Localizer.PAR_LEFT_Y_IN = 6;
        RobotConstants.Localizer.PAR_RIGHT_Y_IN = -6;
        RobotConstants.Localizer.PERP_X_IN = -4;
        RobotConstants.Mechanisms.Lift.ENABLED = false;
        RobotConstants.Mechanisms.Arm.ENABLED = false;
        RobotConstants.Mechanisms.Flywheel.ENABLED = false;
        RobotConstants.Mechanisms.Turret.ENABLED = false;
        RobotConstants.Mechanisms.Intake.ENABLED = false;
        RobotConstants.Mechanisms.Claw.ENABLED = false;
        RobotConstants.Vision.ENABLED = false;
        RobotConstants.Vision.FUSION_ENABLED = false;
        RobotConstants.Field.ALLIANCE = RobotConstants.Alliance.RED;
        RobotConstants.Auto.DEFAULT_AUTO = "";
        return this;
    }

    /** Puts the team's values back. */
    public void restore() {
        for (Map.Entry<Field, Object> e : saved.entrySet()) {
            try {
                e.getKey().set(null, e.getValue());
            } catch (IllegalAccessException ex) {
                throw new IllegalStateException(ex);
            }
        }
    }

    private void save(Class<?> c) {
        for (Field f : c.getDeclaredFields()) {
            int m = f.getModifiers();
            if (!Modifier.isStatic(m) || Modifier.isFinal(m) || !Modifier.isPublic(m)) continue;
            try {
                saved.put(f, f.get(null));
            } catch (IllegalAccessException e) {
                throw new IllegalStateException(e);
            }
        }
        for (Class<?> inner : c.getDeclaredClasses()) if (!inner.isEnum()) save(inner);
    }
}
