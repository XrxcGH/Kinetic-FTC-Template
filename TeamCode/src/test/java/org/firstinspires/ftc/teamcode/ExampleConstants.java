// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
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
        if (saved.isEmpty()) save(RobotConstants.class); // a second install() must not save the example as the team's values
        RobotConstants.Setup.DRIVE_MOTOR = "gobilda-5203-312";
        RobotConstants.Setup.ODOMETRY_POD = "gobilda-4bar";
        RobotConstants.Drive.WHEEL_DIAMETER_IN = 4.094;
        RobotConstants.Drive.TICKS_PER_REV = 0;
        RobotConstants.Drive.GEAR_RATIO = 1;
        RobotConstants.Drive.FRONT_LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;
        RobotConstants.Drive.BACK_LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;
        RobotConstants.Drive.FRONT_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
        RobotConstants.Drive.BACK_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
        RobotConstants.Drive.BATTERY_FILTER = 0.1;
        RobotConstants.Drive.BATTERY_EVERY_LOOPS = 5;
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
        RobotConstants.Localizer.PINPOINT_X_POD_OFFSET_IN = 0;
        RobotConstants.Localizer.PINPOINT_Y_POD_OFFSET_IN = 0;
        RobotConstants.Localizer.OTOS_OFFSET_X_IN = 0;
        RobotConstants.Localizer.OTOS_OFFSET_Y_IN = 0;
        RobotConstants.Localizer.OTOS_OFFSET_HEADING_DEG = 0;
        RobotConstants.Localizer.OTOS_LINEAR_SCALAR = 1;
        RobotConstants.Localizer.OTOS_ANGULAR_SCALAR = 1;
        RobotConstants.Localizer.IMU_LOGO_FACING = RobotConstants.HubFacing.UP;
        RobotConstants.Localizer.IMU_USB_FACING = RobotConstants.HubFacing.FORWARD;
        RobotConstants.Mechanisms.Lift.ENABLED = false;
        RobotConstants.Mechanisms.Arm.ENABLED = false;
        RobotConstants.Mechanisms.Flywheel.ENABLED = false;
        RobotConstants.Mechanisms.Turret.ENABLED = false;
        RobotConstants.Mechanisms.Intake.ENABLED = false;
        RobotConstants.Mechanisms.Claw.ENABLED = false;
        RobotConstants.Field.ALLIANCE = RobotConstants.Alliance.RED;
        RobotConstants.Auto.DEFAULT_AUTO = "";
        RobotConstants.Auto.COMMAND_TIMEOUT_S = 5;
        vision();
        controls();
        moving();
        others();
        return this;
    }

    /** The template's buttons, on two gamepads. */
    private static void controls() {
        RobotConstants.Controls.STICK_DEADBAND = 0.05;
        RobotConstants.Controls.TRIGGER_THRESHOLD = 0.5;
        RobotConstants.Controls.OPERATOR_GAMEPAD = 2;
        RobotConstants.Controls.DRIVER_SLOW_MODE = RobotConstants.Button.RIGHT_TRIGGER;
        RobotConstants.Controls.DRIVER_RESET_HEADING = RobotConstants.Button.BACK;
        RobotConstants.Controls.DRIVER_TOGGLE_FIELD_CENTRIC = RobotConstants.Button.LEFT_STICK_BUTTON;
        RobotConstants.Controls.OPERATOR_INTAKE = RobotConstants.Button.RIGHT_BUMPER;
        RobotConstants.Controls.OPERATOR_EJECT = RobotConstants.Button.LEFT_BUMPER;
        RobotConstants.Controls.OPERATOR_SCORE = RobotConstants.Button.Y;
        RobotConstants.Controls.OPERATOR_STOW = RobotConstants.Button.A;
        RobotConstants.Controls.OPERATOR_REHOME = RobotConstants.Button.DPAD_DOWN;
        RobotConstants.Controls.OPERATOR_TURRET_ZERO = RobotConstants.Button.DPAD_UP;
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

    /** The template's example flywheel, intake, and claw. */
    private static void others() {
        RobotConstants.Mechanisms.Flywheel.DIRECTION = DcMotorSimple.Direction.FORWARD;
        RobotConstants.Mechanisms.Flywheel.HAS_FOLLOWER = false;
        RobotConstants.Mechanisms.Flywheel.FOLLOWER_DIRECTION = DcMotorSimple.Direction.REVERSE;
        RobotConstants.Mechanisms.Flywheel.TICKS_PER_REV = 28;
        RobotConstants.Mechanisms.Flywheel.GEAR_RATIO = 1;
        RobotConstants.Mechanisms.Flywheel.MAX_POWER = 1;
        RobotConstants.Mechanisms.Flywheel.MAX_RPM = 5000;
        RobotConstants.Mechanisms.Flywheel.KS = 0.1;
        RobotConstants.Mechanisms.Flywheel.KV = 0.002;
        RobotConstants.Mechanisms.Flywheel.KA = 0;
        RobotConstants.Mechanisms.Flywheel.KP = 0.001;
        RobotConstants.Mechanisms.Flywheel.KI = 0;
        RobotConstants.Mechanisms.Flywheel.KD = 0;
        RobotConstants.Mechanisms.Flywheel.TOLERANCE_RPM = 50;
        RobotConstants.Mechanisms.Flywheel.RAMP_RPM_PER_S = 5000;
        RobotConstants.Mechanisms.Flywheel.IDLE_RPM = 1000;
        RobotConstants.Mechanisms.Flywheel.SHOT_RPM = 3000;
        RobotConstants.Mechanisms.Intake.USE_SERVOS = false;
        RobotConstants.Mechanisms.Intake.DIRECTION = DcMotorSimple.Direction.FORWARD;
        RobotConstants.Mechanisms.Intake.LEFT_SERVO_DIRECTION = DcMotorSimple.Direction.FORWARD;
        RobotConstants.Mechanisms.Intake.RIGHT_SERVO_DIRECTION = DcMotorSimple.Direction.REVERSE;
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = false;
        RobotConstants.Mechanisms.Intake.MAX_POWER = 1;
        RobotConstants.Mechanisms.Intake.SENSOR_DISTANCE_CM = 4;
        RobotConstants.Mechanisms.Intake.IN_POWER = 0.9;
        RobotConstants.Mechanisms.Intake.OUT_POWER = -0.6;
        RobotConstants.Mechanisms.Intake.HOLD_POWER = 0.1;
        RobotConstants.Mechanisms.Claw.REVERSED = false;
        RobotConstants.Mechanisms.Claw.MIN_POSITION = 0;
        RobotConstants.Mechanisms.Claw.MAX_POSITION = 1;
        RobotConstants.Mechanisms.Claw.MOVE_TIME_S = 0.25;
        RobotConstants.Mechanisms.Claw.OPEN_POSITION = 0.6;
        RobotConstants.Mechanisms.Claw.CLOSED_POSITION = 0.3;
    }

    /** The template's example camera, switched off. */
    private static void vision() {
        RobotConstants.Vision.ENABLED = false;
        RobotConstants.Vision.BACKEND = "webcam";
        RobotConstants.Vision.PIPELINE = 0;
        RobotConstants.Vision.WEBCAM_WIDTH_PX = 640;
        RobotConstants.Vision.WEBCAM_HEIGHT_PX = 480;
        RobotConstants.Vision.CAMERA_RIGHT_IN = 0;
        RobotConstants.Vision.CAMERA_FORWARD_IN = 6;
        RobotConstants.Vision.CAMERA_UP_IN = 8;
        RobotConstants.Vision.CAMERA_YAW_DEG = 0;
        RobotConstants.Vision.CAMERA_PITCH_DEG = -90;
        RobotConstants.Vision.CAMERA_ROLL_DEG = 0;
        RobotConstants.Vision.FUSION_ENABLED = false;
        RobotConstants.Vision.FUSION_XY_STD_DEV_IN = 2;
        RobotConstants.Vision.FUSION_HEADING_STD_DEV_DEG = 5;
        RobotConstants.Vision.FUSION_ODOMETRY_XY_STD_DEV_IN = 1;
        RobotConstants.Vision.FUSION_ODOMETRY_HEADING_STD_DEV_DEG = 2.865;
        RobotConstants.Vision.MAX_FRAME_AGE_MS = 250;
    }

    /** The constants whose values {@link #install()} changed, each as "Lift.KG: before, now". */
    List<String> changed() {
        List<String> out = new ArrayList<String>();
        for (Map.Entry<Field, Object> e : saved.entrySet()) {
            Field f = e.getKey();
            try {
                if (f.get(null).equals(e.getValue())) continue;
                out.add(f.getDeclaringClass().getSimpleName() + "." + f.getName() + ": " + e.getValue() + ", " + f.get(null));
            } catch (IllegalAccessException ex) {
                throw new IllegalStateException(ex);
            }
        }
        return out;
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
        saved.clear();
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
