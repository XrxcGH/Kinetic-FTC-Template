// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.FakeHardwareMap;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

/** A hub that lost power for a moment has its motors off. The same command must reach them again. */
public class HubPowerLossTest {
    private final ExampleConstants constants = new ExampleConstants();
    private final FakeHardwareMap hardware = new FakeHardwareMap();
    private TestClock clock;

    @Before
    public void setUp() {
        constants.install();
        clock = new TestClock().install();
        hardware.battery(12);
        RobotConstants.Mechanisms.Lift.HAS_RIGHT_MOTOR = true;
        RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH = false;
        RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = false;
        RobotConstants.Mechanisms.Flywheel.HAS_FOLLOWER = true;
        forgetZeros();
    }

    @After
    public void tearDown() {
        forgetZeros();
        TestClock.uninstall();
        constants.restore();
    }

    private static void forgetZeros() {
        Lift.forgetZero();
        Arm.forgetZero();
        Turret.forgetZero();
    }

    private void check(Runnable update, FakeHardwareMap.Motor... motors) {
        double[] before = new double[motors.length];
        for (int i = 0; i < 5; i++) {
            clock.advance(0.02);
            update.run();
        }
        for (int i = 0; i < motors.length; i++) {
            before[i] = motors[i].power;
            assertTrue("motor " + i + " runs", before[i] != 0);
            motors[i].power = 0;
        }
        clock.advance(0.02);
        update.run();
        for (int i = 0; i < motors.length; i++) assertEquals("motor " + i, before[i], motors[i].power, 0.1);
    }

    @Test
    public void theLiftComesBack() {
        FakeHardwareMap.Motor left = hardware.motor(RobotConstants.Hardware.LIFT_LEFT);
        FakeHardwareMap.Motor right = hardware.motor(RobotConstants.Hardware.LIFT_RIGHT);
        final Lift lift = new Lift(hardware.map); // it homes with a steady push
        check(new Runnable() {
            @Override
            public void run() {
                lift.update();
            }
        }, left, right);
    }

    @Test
    public void theArmComesBack() {
        FakeHardwareMap.Motor motor = hardware.motor(RobotConstants.Hardware.ARM);
        final Arm arm = new Arm(hardware.map);
        check(new Runnable() {
            @Override
            public void run() {
                arm.update();
            }
        }, motor);
    }

    @Test
    public void theTurretComesBack() {
        FakeHardwareMap.Motor motor = hardware.motor(RobotConstants.Hardware.TURRET);
        final Turret turret = new Turret(hardware.map);
        turret.manual(0.2); // a harder push would be watched: the encoder of this fake stands still
        check(new Runnable() {
            @Override
            public void run() {
                turret.update();
            }
        }, motor);
    }

    /** The servo forgets its position with the hub's power (a model: no real hub was tested). */
    @Test
    public void theClawComesBack() {
        FakeHardwareMap.FakeServo servo = hardware.servo(RobotConstants.Hardware.CLAW);
        Claw claw = new Claw(hardware.map);
        claw.close();
        for (int i = 0; i < 5; i++) {
            clock.advance(0.02);
            claw.update();
        }
        double closed = servo.position;
        assertEquals(RobotConstants.Mechanisms.Claw.CLOSED_POSITION, closed, 1e-9);
        servo.position = Double.NaN;
        clock.advance(0.02);
        claw.update();
        assertEquals(closed, servo.position, 0);
    }

    @Test
    public void theFlywheelComesBack() {
        FakeHardwareMap.Motor motor = hardware.motor(RobotConstants.Hardware.FLYWHEEL);
        FakeHardwareMap.Motor second = hardware.motor(RobotConstants.Hardware.FLYWHEEL_FOLLOWER);
        final Flywheel flywheel = new Flywheel(hardware.map);
        flywheel.spinRpm(3000);
        check(new Runnable() {
            @Override
            public void run() {
                flywheel.update();
            }
        }, motor, second);
    }
}
