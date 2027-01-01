// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.subsystems.drive.DriveIO;
import org.firstinspires.ftc.teamcode.subsystems.drive.DriveIOHardware;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Arm;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Claw;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Lift;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Turret;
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
                assertSame("motor " + i, DcMotor.ZeroPowerBehavior.BRAKE, motors[i].zeroPower);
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
        assertSetUp(left, Direction.FORWARD, DcMotor.ZeroPowerBehavior.BRAKE);
        assertSetUp(right, Direction.REVERSE, DcMotor.ZeroPowerBehavior.BRAKE);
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

    /** A lift or an arm without its brake drops when the power is cut. */
    private static void assertSetUp(FakeHardwareMap.Motor motor, Direction direction,
            DcMotor.ZeroPowerBehavior zeroPower) {
        assertSame(direction, motor.direction);
        assertSame(zeroPower, motor.zeroPower);
        assertSame("no encoder reset", DcMotor.RunMode.RUN_WITHOUT_ENCODER, motor.mode);
    }

    @Test
    public void theArmMotorIsSetUp() {
        FakeHardwareMap.Motor arm = hardware.motor(RobotConstants.Hardware.ARM);
        hardware.input(RobotConstants.Hardware.ARM_LIMIT);
        RobotConstants.Mechanisms.Arm.DIRECTION = Direction.REVERSE;
        Arm.ArmIOHardware io = new Arm.ArmIOHardware(hardware.map);
        assertSetUp(arm, Direction.REVERSE, DcMotor.ZeroPowerBehavior.BRAKE);
        io.updateInputs(new Arm.ArmInputs());
        io.setVolts(6);
        assertEquals(0.5, arm.power, 1e-9);
    }

    @Test
    public void theTurretMotorIsSetUp() {
        FakeHardwareMap.Motor turret = hardware.motor(RobotConstants.Hardware.TURRET);
        RobotConstants.Mechanisms.Turret.DIRECTION = Direction.REVERSE;
        Turret.TurretIOHardware io = new Turret.TurretIOHardware(hardware.map);
        assertSetUp(turret, Direction.REVERSE, DcMotor.ZeroPowerBehavior.BRAKE);
        io.setPower(0.3);
        assertEquals(0.3, turret.power, 0);
    }

    @Test
    public void theFlywheelMotorsCoastAndKeepTheirOwnDirections() {
        FakeHardwareMap.Motor motor = hardware.motor(RobotConstants.Hardware.FLYWHEEL);
        FakeHardwareMap.Motor follower = hardware.motor(RobotConstants.Hardware.FLYWHEEL_FOLLOWER);
        RobotConstants.Mechanisms.Flywheel.HAS_FOLLOWER = true;
        RobotConstants.Mechanisms.Flywheel.DIRECTION = Direction.REVERSE;
        RobotConstants.Mechanisms.Flywheel.FOLLOWER_DIRECTION = Direction.FORWARD;
        Flywheel.FlywheelIOHardware io = new Flywheel.FlywheelIOHardware(hardware.map);
        assertSetUp(motor, Direction.REVERSE, DcMotor.ZeroPowerBehavior.FLOAT);
        assertSetUp(follower, Direction.FORWARD, DcMotor.ZeroPowerBehavior.FLOAT);
        io.setPower(0.4);
        assertEquals(0.4, motor.power, 0);
        assertEquals(0.4, follower.power, 0);
    }

    @Test
    public void theIntakeMotorIsSetUp() {
        FakeHardwareMap.Motor intake = hardware.motor(RobotConstants.Hardware.INTAKE);
        RobotConstants.Mechanisms.Intake.USE_SERVOS = false;
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = false;
        RobotConstants.Mechanisms.Intake.DIRECTION = Direction.REVERSE;
        Intake.IntakeIOHardware io = new Intake.IntakeIOHardware(hardware.map);
        assertSetUp(intake, Direction.REVERSE, DcMotor.ZeroPowerBehavior.BRAKE);
        io.setPower(0.6);
        assertEquals(0.6, intake.power, 0);
    }

    @Test
    public void bothIntakeServosAreSetUpAndRun() {
        FakeHardwareMap.FakeCrServo left = hardware.crServo(RobotConstants.Hardware.INTAKE_SERVO_LEFT);
        FakeHardwareMap.FakeCrServo right = hardware.crServo(RobotConstants.Hardware.INTAKE_SERVO_RIGHT);
        // a team with one servo gives both constants its name; RIGHT_SERVO_DIRECTION then sets which way it turns
        if (RobotConstants.Hardware.INTAKE_SERVO_LEFT.equals(RobotConstants.Hardware.INTAKE_SERVO_RIGHT)) left = null;
        RobotConstants.Mechanisms.Intake.USE_SERVOS = true;
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = false;
        // one reversed servo at a time, so no two can be mixed up
        for (Direction reversed : new Direction[]{Direction.FORWARD, Direction.REVERSE}) {
            Direction other = reversed == Direction.FORWARD ? Direction.REVERSE : Direction.FORWARD;
            RobotConstants.Mechanisms.Intake.LEFT_SERVO_DIRECTION = reversed;
            RobotConstants.Mechanisms.Intake.RIGHT_SERVO_DIRECTION = other;
            Intake.IntakeIOHardware io = new Intake.IntakeIOHardware(hardware.map);
            if (left != null) assertSame(reversed, left.direction);
            assertSame(other, right.direction);
            io.setPower(0.7);
            if (left != null) assertEquals(0.7, left.power, 0);
            assertEquals(0.7, right.power, 0);
        }
    }

    @Test
    public void aReversedClawTurnsItsServoAround() {
        FakeHardwareMap.FakeServo claw = hardware.servo(RobotConstants.Hardware.CLAW);
        RobotConstants.Mechanisms.Claw.REVERSED = true;
        Claw.ClawIOHardware io = new Claw.ClawIOHardware(hardware.map);
        assertSame(Servo.Direction.REVERSE, claw.direction);
        io.setPosition(0.25);
        assertEquals(0.25, claw.position, 0);
    }
}
