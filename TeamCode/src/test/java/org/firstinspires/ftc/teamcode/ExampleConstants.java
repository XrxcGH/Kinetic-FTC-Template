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
        controls();
        moving();
        return this;
    }

    /** The template's buttons, on two gamepads. */
    private static void controls() {
        RobotConstants.Controls.OPERATOR_GAMEPAD = 2;
        RobotConstants.Controls.DRIVER_SLOW_MODE = RobotConstants.Button.RIGHT_TRIGGER;
        RobotConstants.Controls.DRIVER_RESET_HEADING = RobotConstants.Button.BACK;
        RobotConstants.Controls.DRIVER_TOGGLE_FIELD_CENTRIC = RobotConstants.Button.LEFT_STICK_BUTTON;
        RobotConstants.Controls.OPERATOR_INTAKE = RobotConstants.Button.RIGHT_BUMPER;
        RobotConstants.Controls.OPERATOR_EJECT = RobotConstants.Button.LEFT_BUMPER;
        RobotConstants.Controls.OPERATOR_SCORE = RobotConstants.Button.Y;
        RobotConstants.Controls.OPERATOR_STOW = RobotConstants.Button.A;
        RobotConstants.Controls.OPERATOR_REHOME = RobotConstants.Button.DPAD_DOWN;
    }

    /** The template's example lift, arm, and turret: their sizes, limits, positions, and gains. */
    private static void moving() {
        RobotConstants.Mechanisms.Lift.LEFT_DIRECTION = DcMotorSimple.Direction.FORWARD;
        RobotConstants.Mechanisms.Lift.HAS_RIGHT_MOTOR = true;
        RobotConstants.Mechanisms.Lift.RIGHT_DIRECTION = DcMotorSimple.Direction.REVERSE;
        RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH = true;
        RobotConstants.Mechanisms.Lift.LIMIT_PRESSED_STATE = false;
        RobotConstants.Mechanisms.Lift.TICKS_PER_IN = 114.4;
        RobotConstants.Mechanisms.Lift.MIN_IN = 0.0;
        RobotConstants.Mechanisms.Lift.MAX_IN = 25.0;
        RobotConstants.Mechanisms.Lift.MAX_POWER = 0.8;
        RobotConstants.Mechanisms.Lift.HOME_VOLTS = 1.5;
        RobotConstants.Mechanisms.Lift.HOME_TIMEOUT_S = 5.0;
        RobotConstants.Mechanisms.Lift.HOME_STALL_TPS = 20.0;
        RobotConstants.Mechanisms.Lift.HOME_STALL_S = 0.3;
        RobotConstants.Mechanisms.Lift.KS = 0.1;
        RobotConstants.Mechanisms.Lift.KG = 0.6;
        RobotConstants.Mechanisms.Lift.KV = 0.3;
        RobotConstants.Mechanisms.Lift.KA = 0.0;
        RobotConstants.Mechanisms.Lift.KP = 0.8;
        RobotConstants.Mechanisms.Lift.KI = 0.0;
        RobotConstants.Mechanisms.Lift.KD = 0.02;
        RobotConstants.Mechanisms.Lift.TOLERANCE_IN = 0.5;
        RobotConstants.Mechanisms.Lift.MAX_VELOCITY = 25.0;
        RobotConstants.Mechanisms.Lift.MAX_ACCELERATION = 80.0;
        RobotConstants.Mechanisms.Lift.STOW_IN = 0.5;
        RobotConstants.Mechanisms.Lift.INTAKE_IN = 1.0;
        RobotConstants.Mechanisms.Lift.SCORE_IN = 22.0;
        RobotConstants.Mechanisms.Arm.DIRECTION = DcMotorSimple.Direction.FORWARD;
        RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = false;
        RobotConstants.Mechanisms.Arm.LIMIT_PRESSED_STATE = false;
        RobotConstants.Mechanisms.Arm.TICKS_PER_DEG = 3.96;
        RobotConstants.Mechanisms.Arm.HORIZONTAL_DEG = 30.0;
        RobotConstants.Mechanisms.Arm.MIN_DEG = 0.0;
        RobotConstants.Mechanisms.Arm.MAX_DEG = 180.0;
        RobotConstants.Mechanisms.Arm.MAX_POWER = 0.7;
        RobotConstants.Mechanisms.Arm.HOME_VOLTS = 1.5;
        RobotConstants.Mechanisms.Arm.HOME_TIMEOUT_S = 4.0;
        RobotConstants.Mechanisms.Arm.HOME_STALL_TPS = 20.0;
        RobotConstants.Mechanisms.Arm.HOME_STALL_S = 0.3;
        RobotConstants.Mechanisms.Arm.KS = 0.15;
        RobotConstants.Mechanisms.Arm.KG = 0.9;
        RobotConstants.Mechanisms.Arm.KV = 0.02;
        RobotConstants.Mechanisms.Arm.KA = 0.0;
        RobotConstants.Mechanisms.Arm.KP = 0.04;
        RobotConstants.Mechanisms.Arm.KI = 0.0;
        RobotConstants.Mechanisms.Arm.KD = 0.001;
        RobotConstants.Mechanisms.Arm.TOLERANCE_DEG = 2.0;
        RobotConstants.Mechanisms.Arm.MAX_VELOCITY = 180.0;
        RobotConstants.Mechanisms.Arm.MAX_ACCELERATION = 360.0;
        RobotConstants.Mechanisms.Arm.STOW_DEG = 5.0;
        RobotConstants.Mechanisms.Arm.INTAKE_DEG = 15.0;
        RobotConstants.Mechanisms.Arm.SCORE_DEG = 120.0;
        RobotConstants.Mechanisms.Turret.DIRECTION = DcMotorSimple.Direction.FORWARD;
        RobotConstants.Mechanisms.Turret.TICKS_PER_DEG = 3.0;
        RobotConstants.Mechanisms.Turret.MIN_DEG = -90.0;
        RobotConstants.Mechanisms.Turret.MAX_DEG = 90.0;
        RobotConstants.Mechanisms.Turret.MAX_POWER = 0.6;
        RobotConstants.Mechanisms.Turret.KS = 0.1;
        RobotConstants.Mechanisms.Turret.KV = 0.01;
        RobotConstants.Mechanisms.Turret.KA = 0.0;
        RobotConstants.Mechanisms.Turret.KP = 0.1;
        RobotConstants.Mechanisms.Turret.KI = 0.0;
        RobotConstants.Mechanisms.Turret.KD = 0.0;
        RobotConstants.Mechanisms.Turret.TOLERANCE_DEG = 1.5;
        RobotConstants.Mechanisms.Turret.MAX_VELOCITY = 180.0;
        RobotConstants.Mechanisms.Turret.MAX_ACCELERATION = 480.0;
        RobotConstants.Mechanisms.Turret.FORWARD_DEG = 0.0;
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
