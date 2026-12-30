// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.hardware;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.RobotConstants.Button;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.Collections;
import java.util.List;

import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.IMU;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.PINPOINT;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.GOBILDA;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.check;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.driveMotors;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.messages;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.plain;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.shipped;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

/**
 * The gamepad binding collision row: with {@code Controls.OPERATOR_GAMEPAD = 1} the operator's
 * buttons share the driver's gamepad, so an operator button the driver also uses is a warning, named in the setup
 * report. The shipped bindings do not collide (driver: right trigger, back, left stick button; operator: right
 * bumper, left bumper, Y, A).
 */
public class GamepadCollisionTest {
    private static final Inventory ROBOT = driveMotors(GOBILDA).pinpoint(PINPOINT).imu(IMU).build();

    private final ExampleConstants constants = new ExampleConstants();

    /** The template's own buttons, whatever the team chose. */
    @Before
    public void setUp() {
        constants.install();
    }

    @After
    public void tearDown() {
        constants.restore();
    }

    private static HardwareSelection.Inputs oneGamepad() {
        HardwareSelection.Inputs in = plain();
        in.operatorGamepad = 1;
        return in;
    }

    @Test
    public void theShippedBindingsDoNotCollideOnOneGamepad() {
        assertEquals(Collections.<String>emptyList(), messages(check(oneGamepad(), ROBOT),
                HardwareValidation.Level.WARNING));

        // the shipped RobotConstants, read as INIT reads them, with the operator moved to gamepad 1
        HardwareSelection.Inputs in = shipped();
        assertEquals("the inputs copy the shipped controls", RobotConstants.Controls.OPERATOR_STOW, in.operatorStow);
        in.operatorGamepad = 1;
        for (HardwareValidation.Problem p : check(in, ROBOT)) {
            assertTrue("no controls problem: " + p, p.part != HardwareValidation.Part.CONTROLS);
        }
    }

    @Test
    public void aRebindThatCollidesIsAWarningNamedInTheReport() {
        HardwareSelection.Inputs in = oneGamepad();
        in.operatorStow = Button.BACK;
        List<HardwareValidation.Problem> problems = check(in, ROBOT);
        String message = "Controls.OPERATOR_GAMEPAD = 1: OPERATOR_STOW and DRIVER_RESET_HEADING are both BACK on "
                + "gamepad 1.";
        assertEquals(Collections.singletonList(message), messages(problems, HardwareValidation.Level.WARNING));
        assertEquals(Collections.<String>emptyList(), messages(problems, HardwareValidation.Level.ERROR));

        SetupReport r = SetupReport.build(HardwareSelection.resolve(in, ROBOT), ROBOT, null);
        r.requireDriveReady(); // a warning: INIT goes on
        assertTrue(r.lines().toString(), r.lines().contains("  warn: " + message));
    }

    @Test
    public void everyCollisionIsListed() {
        HardwareSelection.Inputs in = oneGamepad();
        in.operatorIntake = Button.RIGHT_TRIGGER;
        in.operatorScore = Button.LEFT_STICK_BUTTON;
        assertEquals(java.util.Arrays.asList(
                "Controls.OPERATOR_GAMEPAD = 1: OPERATOR_INTAKE and DRIVER_SLOW_MODE are both RIGHT_TRIGGER on "
                        + "gamepad 1.",
                "Controls.OPERATOR_GAMEPAD = 1: OPERATOR_SCORE and DRIVER_TOGGLE_FIELD_CENTRIC are both "
                        + "LEFT_STICK_BUTTON on gamepad 1."),
                messages(check(in, ROBOT), HardwareValidation.Level.WARNING));
    }

    /** Two gamepads or one: a rehome on the score button would drive the lift up and then down. */
    @Test
    public void twoActionsOfOnePersonOnOneButtonAreAWarning() {
        for (int gamepad = 1; gamepad <= 2; gamepad++) {
            HardwareSelection.Inputs in = plain();
            in.operatorGamepad = gamepad;
            in.operatorScore = in.operatorRehome = Button.DPAD_DOWN;
            in.driverSlowMode = in.driverResetHeading = Button.BACK;
            assertEquals(java.util.Arrays.asList(
                    "Controls: DRIVER_SLOW_MODE and DRIVER_RESET_HEADING are both BACK on gamepad 1. Give one of them "
                            + "another button, or NONE.",
                    "Controls: OPERATOR_SCORE and OPERATOR_REHOME are both DPAD_DOWN on the operator's gamepad. Give one "
                            + "of them another button, or NONE."),
                    messages(check(in, ROBOT), HardwareValidation.Level.WARNING));
        }
    }

    /** TeleOp reads the turret's zero button only when there is a turret. */
    @Test
    public void theTurretsButtonIsCheckedOnlyWithATurret() {
        for (int turret = 0; turret < 2; turret++) {
            HardwareSelection.Inputs in = plain();
            in.turretEnabled = turret == 1;
            in.operatorScore = in.operatorTurretZero = Button.DPAD_UP;
            String warnings = messages(check(in, ROBOT), HardwareValidation.Level.WARNING).toString();
            assertEquals(warnings, turret == 1, warnings.contains("OPERATOR_SCORE and OPERATOR_TURRET_ZERO are both DPAD_UP"));
        }
    }

    @Test
    public void twoGamepadsAndUnboundButtonsNeverCollide() {
        HardwareSelection.Inputs in = plain();
        in.operatorStow = Button.BACK; // the same button, but on gamepad 2
        assertEquals(Collections.<String>emptyList(), messages(check(in, ROBOT), HardwareValidation.Level.WARNING));

        in = oneGamepad();
        in.driverResetHeading = in.driverSlowMode = Button.NONE;
        in.operatorStow = in.operatorScore = Button.NONE;
        assertEquals(Collections.<String>emptyList(), messages(check(in, ROBOT), HardwareValidation.Level.WARNING));
    }
}
