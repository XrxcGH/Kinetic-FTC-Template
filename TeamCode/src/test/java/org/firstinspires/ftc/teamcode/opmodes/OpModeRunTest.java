package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.Kinetic;
import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticCommands;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.FakeHardwareMap;
import org.firstinspires.ftc.teamcode.FakePinpoint;
import org.firstinspires.ftc.teamcode.PoseHandoff;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Lift;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Turret;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

/** AutoMain and TeleOpMain from INIT to STOP on fake devices ({@link OpModeRig}), with the real Robot inside. */
public class OpModeRunTest {
    private final ExampleConstants constants = new ExampleConstants();
    private OpModeRig rig;
    private FakePinpoint pinpoint;

    @Before
    public void setUp() {
        constants.install();
        OpModeRig.installFiles("mirrorX");
        KineticCommands.setClock(null);
        KineticAuto.reset();
        Kinetic.setAlliance(null);
        PoseHandoff.clear();
    }

    @After
    public void tearDown() {
        if (rig != null) rig.stop();
        KineticAuto.reset();
        OpModeRig.removeFiles();
        KineticAuto.reset();
        Kinetic.setAlliance(null);
        Kinetic.setDriveMode(Kinetic.DriveMode.ROBOT);
        PoseHandoff.clear();
        Lift.forgetZero();
        Turret.forgetZero();
        constants.restore();
    }

    private AutoMain auto() {
        AutoMain auto = new AutoMain();
        rig = new OpModeRig(auto);
        pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        return auto;
    }

    /** Runs loops until the drive moves (at most about a second). */
    private void untilDriving() {
        for (int i = 0; i < 200 && rig.drivePower() < 0.05; i++) rig.loop(1);
        assertTrue("the auto drives; the Driver Station shows:\n" + rig.screen, rig.drivePower() >= 0.05);
    }

    @Test
    public void theAutoDrivesForwardAndHandsItsPoseToTeleOp() {
        auto();
        rig.initAndStart();
        assertEquals("the starting pose reaches the Pinpoint", OpModeRig.START_X * 25.4, pinpoint.xMm, 0.1);
        untilDriving();
        assertTrue(rig.frontLeft.power > 0 && rig.frontRight.power > 0 && rig.backLeft.power > 0
                && rig.backRight.power > 0);
        pinpoint.pose(60.5, 14, Math.PI / 2);
        rig.loop(1);
        rig.stop();
        assertEquals("stopped", 0, rig.drivePower(), 0);
        double[] pose = new double[3];
        assertTrue(PoseHandoff.take(KineticCommands.nowS(), pose));
        assertEquals("the pose as measured, not mirrored", 60.5, pose[0], 0.01);
        assertEquals(14, pose[1], 0.01);
        assertEquals(Math.PI / 2, pose[2], 0.01);
    }

    @Test
    public void aPinpointThatDropsOutStopsTheAuto() {
        for (int fault = 0; fault < 4; fault++) {
            setUp();
            auto();
            rig.initAndStart();
            untilDriving();
            if (fault == 0) pinpoint.unplugged = true;
            if (fault == 1) pinpoint.throwing = true;
            if (fault == 2) pinpoint.xMm = Float.NaN;
            if (fault == 3) {
                // frozen: the same good-looking pose while the wheels roll
                rig.frontLeft.rawTicksPerS = 1500;
                rig.frontRight.rawTicksPerS = 1500;
                rig.backLeft.rawTicksPerS = 1500;
                rig.backRight.rawTicksPerS = 1500;
            }
            rig.loop(fault == 3 ? 250 : 60);
            assertEquals("fault " + fault + ": the drive stands", 0, rig.drivePower(), 0);
            assertEquals("not finished", "error", KineticAuto.status());
            assertTrue(rig.screen.toString(), rig.screen.toString().contains("does not know where it is"));
            assertTrue(rig.screen.toString(), rig.screen.toString().contains("POSE LOST: "));

            pinpoint.unplugged = false;
            pinpoint.throwing = false;
            pinpoint.pose(60, 20, Math.PI / 2);
            rig.loop(40);
            assertEquals("fault " + fault + ": it never drives off again by itself", 0, rig.drivePower(), 0);
            rig.stop();
            assertFalse("a lost pose is not handed to TeleOp", PoseHandoff.take(KineticCommands.nowS(),
                    new double[3]));
        }
    }

    /** A lift with one motor and no switch, already at zero, 5 in up: it holds still with a goal of SCORE. */
    private FakeHardwareMap.Motor lift() {
        RobotConstants.Mechanisms.Lift.ENABLED = true;
        RobotConstants.Mechanisms.Lift.HAS_RIGHT_MOTOR = false;
        RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH = false;
        RobotConstants.Mechanisms.Lift.HOME_STALL_S = 0.02;
        Lift.forgetZero();
        return rig.hardware.motor(RobotConstants.Hardware.LIFT_LEFT);
    }

    @Test
    public void aMechanismWhoseCodeFailsIsSwitchedOffInTheAuto() {
        auto();
        FakeHardwareMap.Motor lift = lift();
        rig.initAndStart();
        rig.loop(1);
        assertTrue("homing pushes down", lift.power < 0);
        lift.throwing = true;
        rig.loop(1);
        assertEquals(0, lift.power, 0);
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("Lift: switched off: its code failed"));
        untilDriving(); // the auto itself goes on
        rig.loop(5);
        assertEquals(0, lift.power, 0);
    }

    @Test
    public void anExceptionInTheRobotsCodeStopsTheAuto() {
        auto();
        FakeHardwareMap.Motor lift = lift();
        lift.rawTicksPerS = -1000; // still on its way down, so homing pushes all the time
        rig.initAndStart();
        untilDriving();
        assertTrue("the lift has power", lift.power < 0);
        rig.frontLeft.throwing = true; // the drive's update reads the wheel speeds
        rig.loop(1);
        rig.frontLeft.throwing = false;
        rig.loop(20);
        assertEquals("the drive stands", 0, rig.drivePower(), 0);
        assertEquals("the lift stands", 0, lift.power, 0);
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("the auto stopped the robot"));
        rig.stop();
        assertFalse(PoseHandoff.take(KineticCommands.nowS(), new double[3]));
    }

    @Test
    public void teleOpDrivesRunsTheMechanismsAndStops() {
        rig = new OpModeRig(new TeleOpMain());
        pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        RobotConstants.Mechanisms.Lift.KG = 0.6;
        FakeHardwareMap.Motor lift = lift();
        RobotConstants.Controls.OPERATOR_GAMEPAD = 2;
        RobotConstants.Controls.OPERATOR_SCORE = RobotConstants.Button.Y;
        RobotConstants.Controls.OPERATOR_REHOME = RobotConstants.Button.DPAD_DOWN;
        rig.initAndStart();
        rig.driver.left_stick_y = -1; // pushed forward
        rig.loop(40);
        assertTrue("all wheels forward", rig.frontLeft.power > 0 && rig.frontRight.power > 0
                && rig.backLeft.power > 0 && rig.backRight.power > 0);
        assertSame("left wheels are mirrored", RobotConstants.Drive.FRONT_LEFT_DIRECTION, rig.frontLeft.direction);
        assertSame(RobotConstants.Drive.FRONT_RIGHT_DIRECTION, rig.frontRight.direction);
        assertEquals("homed", 0, lift.power, 0);

        rig.operator.y = true;
        rig.loop(3);
        assertTrue("score raises the lift", lift.power > 0);
        rig.operator.y = false;
        rig.operator.dpad_down = true;
        long pressed = System.nanoTime();
        rig.loop(20);
        if (System.nanoTime() - pressed < 900000000L) { // on a busy laptop, 20 loops can be a long press
            assertTrue("a short press does not lower a healthy lift", lift.power > 0);
        }
        rig.operator.dpad_down = false;
        rig.loop(1);
        rig.operator.dpad_down = true;
        long end = System.nanoTime() + 1500000000L;
        while (System.nanoTime() < end && lift.power >= 0) rig.loop(1);
        assertTrue("holding it lowers it", lift.power < 0);
        rig.loop(1);
        rig.stop();
        assertEquals("STOP stops the drive", 0, rig.drivePower(), 0);
        assertEquals("and the lift", 0, lift.power, 0);
        rig = null;
    }

    /** A hub that lost power for a moment has every motor off; the same command must reach it again. */
    @Test
    public void theMotorsComeBackAfterAHubLostPower() {
        rig = new OpModeRig(new TeleOpMain());
        pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        RobotConstants.Mechanisms.Intake.ENABLED = true;
        RobotConstants.Mechanisms.Intake.USE_SERVOS = false;
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = false;
        RobotConstants.Controls.OPERATOR_GAMEPAD = 2;
        RobotConstants.Controls.OPERATOR_INTAKE = RobotConstants.Button.X;
        FakeHardwareMap.Motor intake = rig.hardware.motor(RobotConstants.Hardware.INTAKE);
        rig.initAndStart();
        rig.loop(2); // a button that is down at START does not count
        rig.driver.left_stick_y = -1;
        rig.operator.x = true;
        rig.loop(100); // the drive is at full power, and nothing changes any more
        double drive = rig.frontLeft.power;
        double in = intake.power;
        assertTrue("drive " + drive + ", intake " + in + "\n" + rig.screen, drive > 0.3 && in > 0.3);
        rig.frontLeft.power = rig.frontRight.power = rig.backLeft.power = rig.backRight.power = intake.power = 0;
        rig.loop(2);
        assertEquals(drive, rig.frontLeft.power, 0.05);
        assertEquals(drive, rig.backRight.power, 0.05);
        assertEquals(in, intake.power, 0.05);
    }

    /** INIT shows a turret that was not forward at the first INIT, and the held button sets its zero. */
    @Test
    public void initShowsTheTurretsAngleAndSetsItsZero() {
        for (int opMode = 0; opMode < 2; opMode++) {
            Turret.forgetZero();
            RobotConstants.Mechanisms.Turret.ENABLED = true;
            RobotConstants.Controls.OPERATOR_GAMEPAD = 2;
            RobotConstants.Controls.OPERATOR_REHOME = RobotConstants.Button.DPAD_DOWN;
            rig = new OpModeRig(opMode == 0 ? new TeleOpMain() : new AutoMain());
            pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
            FakeHardwareMap.Motor turret = rig.hardware.motor(RobotConstants.Hardware.TURRET);
            rig.init();
            rig.initLoop(5);
            turret.rawTicks += 8 * RobotConstants.Mechanisms.Turret.TICKS_PER_DEG;
            rig.initLoop(5);
            assertTrue(rig.screen.toString(), rig.screen.toString().contains("8 deg from forward"));
            rig.operator.dpad_down = true;
            long end = System.nanoTime() + 1200000000L;
            while (System.nanoTime() < end) rig.initLoop(1);
            assertTrue(rig.screen.toString(), rig.screen.toString().contains("Turret 0 deg from forward"));
            assertEquals("nothing moves during INIT", 0, turret.power, 0);
            rig.stop();
            rig = null;
        }
    }

    /** The robot is turned by hand while TeleOp waits for START: the pose from the Auto must turn with it. */
    @Test
    public void aRobotMovedDuringInitKeepsTheRightPose() {
        PoseHandoff.save(60, 36, Math.PI / 2, KineticCommands.nowS());
        rig = new OpModeRig(new TeleOpMain());
        pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        rig.init();
        rig.initLoop(20);
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("x 60.0 in, y 36.0 in, heading 90.0 deg"));
        for (int deg = 85; deg >= 0; deg -= 5) {
            pinpoint.pose(60, 36, Math.toRadians(deg));
            rig.initLoop(4);
        }
        rig.start();
        rig.loop(5);
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("heading 0.0 deg"));
        Kinetic.setAlliance("red");
        Kinetic.setDriveMode(Kinetic.DriveMode.FIELD);
        rig.driver.left_stick_y = -1; // away from red's wall: where the robot faces now
        rig.loop(3);
        assertTrue("forward, not sideways: " + rig.frontLeft.power + ", " + rig.frontRight.power,
                rig.frontLeft.power > 0.2 && rig.frontRight.power > 0.2);
    }

    /** A camera fix turns the pose by 90 degrees while the driver pushes the stick: the robot must not change direction. */
    @Test
    public void aCameraFixDoesNotTurnTheDriversForward() {
        RobotConstants.Vision.FUSION_ENABLED = true;
        RobotConstants.Drive.FIELD_CENTRIC = true;
        Kinetic.setDriveMode(Kinetic.DriveMode.FIELD);
        TeleOpMain teleOp = new TeleOpMain();
        rig = new OpModeRig(teleOp);
        pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        rig.initAndStart();
        rig.driver.left_stick_y = -1;
        rig.loop(3);
        assertTrue("forward", rig.frontLeft.power > 0.2 && rig.frontRight.power > 0.2);
        for (int i = 0; i < 9; i++) {
            teleOp.builtRobot().localizer().visionCorrection().addCorrection(0, 0, Math.toRadians(10));
            rig.loop(3);
        }
        assertEquals(90, Math.toDegrees(teleOp.builtRobot().state().headingRad), 1);
        assertTrue("still forward: " + rig.frontLeft.power + ", " + rig.frontRight.power, rig.frontLeft.power > 0.2
                && rig.frontRight.power > 0.2 && Math.abs(rig.frontLeft.power - rig.frontRight.power) < 0.05);
    }

    /** "auto" picks a camera: the message is about that camera, not about the word "auto". */
    @Test
    public void autoPicksACamera() {
        RobotConstants.Vision.ENABLED = true;
        RobotConstants.Vision.BACKEND = "auto";
        TeleOpMain teleOp = new TeleOpMain();
        rig = new OpModeRig(teleOp);
        rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        rig.init();
        String status = teleOp.builtRobot().vision().status();
        assertTrue(status, status.contains(RobotConstants.Hardware.WEBCAM) && status.contains("did not start"));
    }

    /** A lost pose ends the auto; the flywheel stops, and the raised lift is not dropped. */
    @Test
    public void afterALostPoseTheMechanismsHoldStill() {
        AutoMain auto = auto();
        FakeHardwareMap.Motor lift = lift();
        RobotConstants.Mechanisms.Lift.TICKS_PER_IN = 100;
        RobotConstants.Mechanisms.Lift.KG = 0.6;
        RobotConstants.Mechanisms.Lift.MIN_IN = 0;
        RobotConstants.Mechanisms.Lift.MAX_IN = 25;
        RobotConstants.Mechanisms.Flywheel.ENABLED = true;
        RobotConstants.Mechanisms.Flywheel.HAS_FOLLOWER = false;
        FakeHardwareMap.Motor flywheel = rig.hardware.motor(RobotConstants.Hardware.FLYWHEEL);
        rig.initAndStart();
        untilDriving();
        for (int i = 0; i < 20; i++) rig.loop(1);
        assertTrue("homed", auto.builtRobot().lift().isHomed());
        auto.builtRobot().superstructure().score();
        for (int i = 0; i < 20; i++) {
            lift.rawTicks += 50; // the lift rises to 10 in
            rig.loop(1);
        }
        assertTrue("the flywheel spins", flywheel.power > 0);
        pinpoint.unplugged = true;
        rig.loop(60);
        assertEquals("error", KineticAuto.status());
        assertEquals("the flywheel stops", 0, flywheel.power, 0);
        assertEquals("the lift stays where it is", 10, auto.builtRobot().lift().goal(), 0.5);
        // the controller needs a moment to end its move; a lift that was switched off would stay at 0
        for (int i = 0; i < 400 && lift.power <= 0; i++) rig.loop(1);
        assertTrue("and is held against gravity", lift.power > 0);
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("hold still"));
    }

    @Test
    public void anAutoWaitsForAPinpointThatStillCalibrates() {
        auto();
        pinpoint.readyAtNs = System.nanoTime() + 300000000L;
        rig.initAndStartAtOnce();
        untilDriving();
        assertEquals("running", KineticAuto.status());
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("late: it waited for the position sensor"));
    }

    /** The Pinpoint gives the old pose for up to three more reads after the start pose was set. */
    @Test
    public void lateReadsOfTheStartPoseDoNotEndTheAuto() {
        auto();
        pinpoint.staleReads = 3;
        rig.initAndStart();
        untilDriving();
        assertEquals("running", KineticAuto.status());
    }

    @Test
    public void anAutoDoesNotStartWithoutAnAnsweringPinpoint() {
        auto();
        pinpoint.unplugged = true;
        rig.initAndStart();
        for (int i = 0; i < 40; i++) {
            rig.loop(1);
            assertEquals(0, rig.drivePower(), 0);
        }
        assertEquals("error", KineticAuto.status());
    }
}
