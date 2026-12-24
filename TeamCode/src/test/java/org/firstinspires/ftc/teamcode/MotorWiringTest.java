package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;

import org.firstinspires.ftc.teamcode.subsystems.drive.DriveIO;
import org.firstinspires.ftc.teamcode.subsystems.drive.DriveIOHardware;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Lift;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

/** The classes that talk to the motors: each motor gets its own direction and its own power. */
public class MotorWiringTest {
    private final ExampleConstants constants = new ExampleConstants();
    private final FakeHardwareMap hardware = new FakeHardwareMap();

    @Before
    public void setUp() {
        constants.install();
        hardware.battery(12);
    }

    @After
    public void tearDown() {
        constants.restore();
    }

    @Test
    public void eachDriveMotorGetsItsOwnDirectionPowerAndSpeed() {
        FakeHardwareMap.Motor[] motors = {
                hardware.motor(RobotConstants.Hardware.FRONT_LEFT), hardware.motor(RobotConstants.Hardware.FRONT_RIGHT),
                hardware.motor(RobotConstants.Hardware.BACK_LEFT), hardware.motor(RobotConstants.Hardware.BACK_RIGHT)};
        // one reversed motor at a time, so no two motors can be mixed up
        for (int reversed = 0; reversed < 4; reversed++) {
            RobotConstants.Drive.FRONT_LEFT_DIRECTION = reversed == 0 ? Direction.REVERSE : Direction.FORWARD;
            RobotConstants.Drive.FRONT_RIGHT_DIRECTION = reversed == 1 ? Direction.REVERSE : Direction.FORWARD;
            RobotConstants.Drive.BACK_LEFT_DIRECTION = reversed == 2 ? Direction.REVERSE : Direction.FORWARD;
            RobotConstants.Drive.BACK_RIGHT_DIRECTION = reversed == 3 ? Direction.REVERSE : Direction.FORWARD;
            DriveIOHardware io = new DriveIOHardware(hardware.map);
            io.setPowers(0.1, 0.2, 0.3, 0.4);
            for (int i = 0; i < 4; i++) {
                assertSame("motor " + i, i == reversed ? Direction.REVERSE : Direction.FORWARD, motors[i].direction);
                assertEquals("motor " + i, 0.1 * (i + 1), motors[i].power, 1e-9);
                motors[i].rawTicksPerS = 100 * (i + 1);
            }
            double[] v = new double[4];
            io.readVelocities(v);
            assertEquals(reversed == 0 ? -100 : 100, v[DriveIO.FRONT_LEFT], 0);
            assertEquals(reversed == 1 ? -200 : 200, v[DriveIO.FRONT_RIGHT], 0);
            assertEquals(reversed == 2 ? -300 : 300, v[DriveIO.BACK_LEFT], 0);
            assertEquals(reversed == 3 ? -400 : 400, v[DriveIO.BACK_RIGHT], 0);
        }
    }

    @Test
    public void bothLiftMotorsPullTheSameWay() {
        FakeHardwareMap.Motor left = hardware.motor(RobotConstants.Hardware.LIFT_LEFT);
        FakeHardwareMap.Motor right = hardware.motor(RobotConstants.Hardware.LIFT_RIGHT);
        FakeHardwareMap.Input limit = hardware.input(RobotConstants.Hardware.LIFT_LIMIT);
        RobotConstants.Mechanisms.Lift.HAS_RIGHT_MOTOR = true;
        RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH = true;
        RobotConstants.Mechanisms.Lift.LEFT_DIRECTION = Direction.FORWARD;
        RobotConstants.Mechanisms.Lift.RIGHT_DIRECTION = Direction.REVERSE;
        Lift.LiftIOHardware io = new Lift.LiftIOHardware(hardware.map);
        assertSame(Direction.FORWARD, left.direction);
        assertSame(Direction.REVERSE, right.direction);
        for (double power : new double[]{0.5, -0.25, 0}) {
            io.setPower(power);
            assertEquals(power, left.power, 0);
            assertEquals("the same power; the direction turns it around", power, right.power, 0);
        }
        left.rawTicks = 70;
        assertEquals(70, io.positionTicks(), 0);
        limit.state = RobotConstants.Mechanisms.Lift.LIMIT_PRESSED_STATE;
        assertTrue(io.limitPressed());
        limit.state = !limit.state;
        assertFalse(io.limitPressed());
    }
}
