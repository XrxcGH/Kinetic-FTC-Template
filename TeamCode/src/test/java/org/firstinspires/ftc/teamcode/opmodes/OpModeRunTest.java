// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.Kinetic;
import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticCommands;
import com.kinetic.core.KineticCore;
import com.kinetic.core.LogSink;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.FakeHardwareMap;
import org.firstinspires.ftc.teamcode.FakePinpoint;
import org.firstinspires.ftc.teamcode.PoseHandoff;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.hardware.Resolved;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Lift;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.subsystems.vision.LimelightVisionIOTest;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.locks.LockSupport;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

/** AutoMain and TeleOpMain from INIT to STOP on fake devices ({@link OpModeRig}), with the real Robot inside. */
public class OpModeRunTest {
    private final ExampleConstants constants = new ExampleConstants();
    private OpModeRig rig;
    private FakePinpoint pinpoint;
    /** A simulated clock (seconds): a busy computer must not change what a test sees. */
    private final double[] nowS = {1000};

    @Before
    public void setUp() {
        constants.install();
        OpModeRig.installFiles("mirrorX");
        KineticCommands.setClock(() -> nowS[0]);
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
        KineticCommands.setClock(null);
        constants.restore();
    }

    private AutoMain auto() {
        AutoMain auto = new AutoMain();
        rig = new OpModeRig(auto, nowS);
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

    /** TeleOp must not take the localizer's 0, 0, 0 from INIT as the pose from an Auto that never set a start pose. */
    @Test
    public void anAutoThatNeverStartedHandsNoPoseToTeleOp() {
        for (int how = 0; how < 3; how++) { // no such auto, STOP during INIT, and an INIT that could not build the robot
            setUp();
            RobotConstants.Auto.DEFAULT_AUTO = how == 0 ? "No such auto" : "";
            PoseHandoff.save(60, 36, Math.PI / 2, KineticCommands.nowS()); // left from an earlier run
            AutoMain auto = auto();
            if (how == 2) auto.hardwareMap = new FakeHardwareMap().map; // no device at all
            rig.init();
            rig.initLoop(10);
            if (how == 2) assertTrue(auto.builtRobot() == null);
            if (how == 0) {
                rig.start();
                rig.loop(10);
                assertEquals("error", KineticAuto.status());
            }
            rig.stop();
            rig = null;
            assertFalse("how " + how, PoseHandoff.take(KineticCommands.nowS(), new double[3]));
            constants.restore();
        }
    }

    /** Also when no auto set one: the team's own code did, with robot.setPose() during INIT. */
    @Test
    public void aStartPoseSetThroughTheRobotIsHandedToTeleOp() {
        RobotConstants.Auto.DEFAULT_AUTO = "No such auto";
        AutoMain auto = auto();
        rig.init();
        rig.initLoop(10);
        auto.builtRobot().setPose(60, 12, Math.PI / 2);
        rig.start();
        rig.loop(10);
        rig.stop();
        double[] pose = new double[3];
        assertTrue(PoseHandoff.take(KineticCommands.nowS(), pose));
        assertEquals(60, pose[0], 0.1);
        assertEquals(12, pose[1], 0.1);
        assertEquals(Math.PI / 2, pose[2], 0.01);
    }

    /** An auto's start pose is set during INIT. A later pose is not one, and does not take an earlier one away. */
    @Test
    public void aPoseSetAfterStartIsNotAStartPose() {
        RobotConstants.Auto.DEFAULT_AUTO = "No such auto";
        AutoMain auto = auto();
        rig.initAndStart();
        rig.loop(1); // the robot starts in the first loop
        auto.builtRobot().setPose(60, 12, Math.PI / 2);
        assertFalse(auto.builtRobot().startPoseSet());
        rig.stop();
        assertFalse(PoseHandoff.take(KineticCommands.nowS(), new double[3]));

        auto = auto();
        rig.init();
        auto.builtRobot().setPose(60, 12, Math.PI / 2);
        rig.start();
        rig.loop(1);
        auto.builtRobot().setPose(60, 20, Math.PI / 2);
        assertTrue(auto.builtRobot().startPoseSet());
    }

    /** STOP stops the robot's own parts too, not only the auto. */
    @Test
    public void stopStopsTheMechanisms() {
        AutoMain auto = auto();
        FakeHardwareMap.Motor lift = lift();
        rig.initAndStart();
        rig.loop(1);
        assertTrue("homing pushes down", lift.power < 0);
        rig.stop();
        assertEquals(0, lift.power, 0);
        assertSame(RobotState.Mode.STOPPED, auto.builtRobot().state().mode);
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
        rig = new OpModeRig(new TeleOpMain(), nowS);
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
        rig.loop(20);
        assertTrue("a short press does not lower a healthy lift", lift.power > 0);
        rig.operator.dpad_down = false;
        rig.loop(1);
        rig.operator.dpad_down = true;
        for (int i = 0; i < 300 && lift.power >= 0; i++) rig.loop(1); // 1.5 seconds at most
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
        rig = new OpModeRig(new TeleOpMain(), nowS);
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

    /** Its hub started again in a match: the operator turns the turret forward and holds a button, and it works again. */
    @Test
    public void theOperatorSetsTheZeroOfATurretInTeleOp() {
        Turret.forgetZero();
        RobotConstants.Mechanisms.Turret.ENABLED = true;
        RobotConstants.Controls.OPERATOR_GAMEPAD = 2;
        rig = new OpModeRig(new TeleOpMain(), nowS);
        pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        FakeHardwareMap.Motor turret = rig.hardware.motor(RobotConstants.Hardware.TURRET);
        rig.initAndStart();
        rig.loop(20);
        turret.rawTicks = 5000;
        rig.loop(20);
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("hold DPAD_UP for 1 second in TeleOp"));
        rig.operator.dpad_up = true;
        rig.loop(150); // 0.75 seconds
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("hold the button for 1 second"));
        rig.operator.dpad_up = false;
        rig.loop(100);
        assertTrue("a short press does nothing", rig.screen.toString().contains("Turret: switched off"));
        rig.operator.dpad_up = true;
        for (int i = 0; i < 220; i++) {
            turret.rawTicks += 1; // it still turns
            rig.loop(1);
        }
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("NOT set"));
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("Turret: switched off"));
        rig.operator.dpad_up = false;
        rig.loop(1);
        rig.operator.dpad_up = true;
        rig.loop(220);
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("was set to 0 degrees"));
        assertFalse(rig.screen.toString(), rig.screen.toString().contains("switched off"));
        assertEquals("nothing turns by itself", 0, turret.power, 0);
    }

    /** TeleOp with a turret that works, and the operator's buttons as shipped. */
    private FakeHardwareMap.Motor teleOpWithATurret() {
        Turret.forgetZero();
        RobotConstants.Mechanisms.Turret.ENABLED = true;
        RobotConstants.Controls.OPERATOR_GAMEPAD = 2;
        rig = new OpModeRig(new TeleOpMain(), nowS);
        pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        return rig.hardware.motor(RobotConstants.Hardware.TURRET);
    }

    /** Holds D-pad up until its long press counted, and lets go. */
    private void holdTurretZero() {
        rig.operator.dpad_up = true;
        rig.loop(220);
        rig.operator.dpad_up = false;
    }

    /** Turns the turret by hand, 1 degree in each loop, and lets it stand still. */
    private void turnTurret(FakeHardwareMap.Motor turret, int deg) {
        for (int i = 0; i < Math.abs(deg); i++) {
            turret.rawTicks += Math.signum(deg) * RobotConstants.Mechanisms.Turret.TICKS_PER_DEG;
            rig.loop(1);
        }
        rig.loop(120);
    }

    /** One press at 40 degrees would move both limits by 40 degrees. The good zero knows better than the operator. */
    @Test
    public void aTurretThatWorksRefusesAZeroFarFromItsOwn() {
        FakeHardwareMap.Motor turret = teleOpWithATurret();
        rig.initAndStart();
        turnTurret(turret, 40);
        holdTurretZero();
        String screen = rig.screen.toString();
        assertTrue(screen, screen.contains("NOT set") && screen.contains("40 degrees") && screen.contains("STOP and INIT"));
        assertTrue(screen, screen.contains("Not forward? Steer it there") && screen.contains("hold DPAD_DOWN for 1"));
        assertFalse(screen, screen.contains("Mechanism problem"));
        turnTurret(turret, -20); // a small error can be corrected
        holdTurretZero();
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("was set to 0 degrees"));
        rig.loop(1100); // 5.5 seconds
        assertFalse("the line goes away", rig.screen.toString().contains("Turret zero"));
    }

    /** Far from its zero, and it turns: the reason is that it turns. */
    @Test
    public void theTurretZeroButtonAsksForAStandstillFirst() {
        FakeHardwareMap.Motor turret = teleOpWithATurret();
        rig.initAndStart();
        turnTurret(turret, 70);
        rig.operator.dpad_up = true;
        for (int i = 0; i < 220; i++) {
            turret.rawTicks -= 0.1 * RobotConstants.Mechanisms.Turret.TICKS_PER_DEG; // 20 degrees per second
            rig.loop(1);
        }
        rig.operator.dpad_up = false;
        String screen = rig.screen.toString();
        assertTrue(screen, screen.contains("NOT set, because the turret moves or its hub does not answer"));
    }

    /** Without a rehome button, no text may say "hold NONE". */
    @Test
    public void theTurretsTextsWorkWithoutARehomeButton() {
        RobotConstants.Controls.OPERATOR_REHOME = RobotConstants.Button.NONE;
        FakeHardwareMap.Motor turret = teleOpWithATurret();
        rig.init();
        rig.initLoop(5);
        String texts = rig.screen.toString();
        rig.start();
        turnTurret(turret, 60);
        holdTurretZero();
        texts += rig.screen;
        turret.throwing = true;
        rig.loop(1);
        turret.throwing = false;
        holdTurretZero();
        texts += rig.screen;
        assertFalse(texts, texts.contains("NONE"));
        assertTrue(texts, texts.contains("set OPERATOR_REHOME in RobotConstants first"));
        assertTrue(texts, texts.contains("Press STOP and INIT again, because the turret's code failed"));
    }

    /** Only the turret's own code counts: a lift whose code failed does not lock the turret's button. */
    @Test
    public void theTurretCanBeZeroedWhileTheLiftsCodeFailed() {
        teleOpWithATurret();
        FakeHardwareMap.Motor lift = lift();
        rig.initAndStart();
        rig.loop(1);
        lift.throwing = true;
        rig.loop(120);
        holdTurretZero();
        String screen = rig.screen.toString();
        assertTrue(screen, screen.contains("Lift: switched off: its code failed"));
        assertTrue(screen, screen.contains("was set to 0 degrees"));
    }

    /** A button that is down at START does not count, and a turret with failed code needs the rehome button first. */
    @Test
    public void theTurretZeroButtonSaysWhatItCannotRepair() {
        FakeHardwareMap.Motor turret = teleOpWithATurret();
        rig.init();
        rig.initLoop(10);
        rig.operator.dpad_up = true;
        rig.initLoop(5);
        rig.start();
        rig.loop(250);
        assertFalse(rig.screen.toString(), rig.screen.toString().contains("Turret zero"));
        rig.operator.dpad_up = false;
        turret.throwing = true;
        rig.loop(1);
        turret.throwing = false;
        holdTurretZero();
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("Turret: switched off: its code failed"));
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("NOT set. Hold DPAD_DOWN for 1 second first"));
        rig.operator.dpad_down = true;
        rig.loop(220);
        assertFalse(rig.screen.toString(), rig.screen.toString().contains("switched off"));
    }

    @Test
    public void theTurretZeroButtonDoesNothingWithoutATurret() {
        rig = new OpModeRig(new TeleOpMain(), nowS);
        pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        RobotConstants.Controls.OPERATOR_GAMEPAD = 2;
        rig.initAndStart();
        rig.loop(2);
        holdTurretZero();
        assertFalse(rig.screen.toString(), rig.screen.toString().contains("Turret"));
    }

    /** INIT shows a turret that was not forward at the first INIT, and the held button sets its zero. */
    @Test
    public void initShowsTheTurretsAngleAndSetsItsZero() {
        for (int opMode = 0; opMode < 2; opMode++) {
            Turret.forgetZero();
            RobotConstants.Mechanisms.Turret.ENABLED = true;
            RobotConstants.Controls.OPERATOR_GAMEPAD = 2;
            RobotConstants.Controls.OPERATOR_REHOME = RobotConstants.Button.DPAD_DOWN;
            rig = new OpModeRig(opMode == 0 ? new TeleOpMain() : new AutoMain(), nowS);
            pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
            FakeHardwareMap.Motor turret = rig.hardware.motor(RobotConstants.Hardware.TURRET);
            rig.init();
            rig.initLoop(5);
            turret.rawTicks += 8 * RobotConstants.Mechanisms.Turret.TICKS_PER_DEG;
            rig.initLoop(5);
            assertTrue(rig.screen.toString(), rig.screen.toString().contains("8 deg from forward"));
            assertTrue(rig.screen.toString(), rig.screen.toString().contains("on gamepad 2, hold DPAD_DOWN for 1 second"));
            rig.operator.dpad_down = true;
            rig.initLoop(240); // 1.2 seconds
            assertTrue(rig.screen.toString(), rig.screen.toString().contains("Turret 0 deg from forward"));
            assertEquals("nothing moves during INIT", 0, turret.power, 0);
            rig.stop();
            rig = null;
        }
    }

    /** One person drives and operates. In the Auto, gamepad 1 picks the auto, so the turret's button stays on gamepad 2. */
    @Test
    public void initNamesTheGamepadThatSetsTheTurretsZero() {
        for (int opMode = 0; opMode < 2; opMode++) {
            Turret.forgetZero();
            RobotConstants.Mechanisms.Turret.ENABLED = true;
            RobotConstants.Controls.OPERATOR_GAMEPAD = 1;
            rig = new OpModeRig(opMode == 0 ? new TeleOpMain() : new AutoMain(), nowS);
            pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
            rig.hardware.motor(RobotConstants.Hardware.TURRET);
            rig.init();
            rig.initLoop(3);
            assertTrue(rig.screen.toString(), rig.screen.toString().contains(
                    opMode == 0 ? "on gamepad 1, hold" : "on gamepad 2, hold"));
            rig.stop();
            rig = null;
        }
    }

    /** What the drivers must read before START. */
    @Test
    public void initShowsWhatIsWrong() {
        RobotConstants.Auto.DEFAULT_AUTO = "No such auto";
        RobotConstants.Mechanisms.Claw.ENABLED = true; // and no claw servo in the configuration
        auto();
        rig.init();
        rig.initLoop(20);
        String s = rig.screen.toString();
        assertTrue(s, s.contains("Auto.DEFAULT_AUTO is \"No such auto\""));
        assertTrue(s, s.contains("Claw is off: "));
        assertFalse(s, s.contains("WAIT with START"));
        assertFalse(s, s.contains("kinetic.project.json is not on the robot"));
        pinpoint.unplugged = true;
        rig.initLoop(60);
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("WAIT with START"));
        rig.stop();

        OpModeRig.installFiles("none", null, 90); // the project file is missing
        KineticAuto.reset();
        rig = new OpModeRig(new TeleOpMain(), nowS);
        pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        rig.init();
        rig.initLoop(5);
        s = rig.screen.toString();
        assertTrue(s, s.contains("kinetic.project.json is not on the robot"));
        assertTrue(s, s.contains("drivetrain: mecanum (default)"));
    }

    /** A mechanism that is switched off: the Driver Station, the log, and the light say so. */
    @Test
    public void teleOpShowsAMechanismThatIsSwitchedOff() {
        final List<String> log = new ArrayList<String>();
        TeleOpMain teleOp = new TeleOpMain();
        rig = new OpModeRig(teleOp, nowS);
        pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        FakeHardwareMap.Motor lift = lift();
        KineticCore.get().setLogSink(new LogSink() {
            @Override
            public void log(String level, String src, String msg) {
                if (Robot.NAME.equals(src)) log.add(level + ": " + msg);
            }
        });
        try {
            rig.initAndStart();
            rig.loop(3);
            assertFalse(rig.screen.toString(), rig.screen.toString().contains("Mechanism problem"));
            assertFalse(teleOp.builtRobot().fault());
            assertTrue(log.toString(), log.isEmpty());
            lift.throwing = true;
            rig.loop(5);
            assertTrue(rig.screen.toString(), rig.screen.toString().contains("Mechanism problem Lift: "));
            assertTrue(teleOp.builtRobot().fault());
            assertEquals("one line, not one per loop: " + log, 1, log.size());
            assertTrue(log.get(0), log.get(0).startsWith("error: Lift: "));
        } finally {
            KineticCore.get().setLogSink(null);
        }
    }

    /** What is not a fault: the lift paused, because something holds it or its encoder is dead. */
    @Test
    public void teleOpShowsWhyAMechanismWaits() {
        rig = new OpModeRig(new TeleOpMain(), nowS);
        pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        lift();
        RobotConstants.Controls.OPERATOR_GAMEPAD = 2;
        RobotConstants.Controls.OPERATOR_SCORE = RobotConstants.Button.Y;
        rig.initAndStart();
        rig.loop(40);
        assertFalse(rig.screen.toString(), rig.screen.toString().contains("Mechanism note"));
        rig.operator.y = true;
        for (int i = 0; i < 300 && !rig.screen.toString().contains("Mechanism note"); i++) rig.loop(1);
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("Mechanism note Lift: "));
    }

    @Test
    public void teleOpNamesAHubThatDoesNotAnswer() throws Exception {
        TeleOpMain teleOp = new TeleOpMain();
        rig = new OpModeRig(teleOp, nowS);
        pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        rig.initAndStart();
        rig.loop(2);
        assertFalse(rig.screen.toString(), rig.screen.toString().contains("Hub problem"));
        Robot.Hub silent = new Robot.Hub() {
            @Override
            public String name() {
                return "Expansion Hub 2";
            }

            @Override
            public void read() {
            }

            @Override
            public boolean answers() {
                return false;
            }
        };
        Field hubs = Robot.class.getDeclaredField("hubs");
        hubs.setAccessible(true);
        hubs.set(teleOp.builtRobot(), new Robot.Hub[]{silent});
        rig.loop(2);
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("Hub problem Expansion Hub 2 does not answer. "
                + "Its motors can run on for about 3 seconds: press STOP"));
        assertTrue(teleOp.builtRobot().fault());
    }

    /** TeleOp after an Auto for red, facing 90 degrees: away from red's wall is to the robot's right. */
    private TeleOpMain teleOpAfterAnAuto() {
        Kinetic.setAlliance("red");
        PoseHandoff.save(60, 36, Math.PI / 2, KineticCommands.nowS());
        TeleOpMain teleOp = new TeleOpMain();
        rig = new OpModeRig(teleOp, nowS);
        pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        rig.initAndStart();
        Kinetic.setDriveMode(Kinetic.DriveMode.FIELD);
        rig.driver.left_stick_y = -1;
        rig.loop(5);
        assertDrivesRight();
        return teleOp;
    }

    private void assertDrivesRight() {
        assertTrue("sideways: " + rig.frontLeft.power + ", " + rig.frontRight.power,
                rig.frontLeft.power > 0.2 && rig.frontRight.power < -0.2);
    }

    private void assertDrivesForward() {
        assertTrue("forward: " + rig.frontLeft.power + ", " + rig.frontRight.power, rig.frontLeft.power > 0.2
                && rig.frontRight.power > 0.2 && Math.abs(rig.frontLeft.power - rig.frontRight.power) < 0.05);
    }

    private void turnPoseByCamera(TeleOpMain teleOp, double deg) {
        for (int i = 0; i < 9; i++) {
            teleOp.builtRobot().localizer().visionCorrection().addCorrection(0, 0, Math.toRadians(deg / 9));
            rig.loop(3);
        }
    }

    /** With a wrong heading, field-centric driving goes where the driver does not expect it. */
    @Test
    public void aLostHeadingDrivesRobotCentric() {
        teleOpAfterAnAuto();
        pinpoint.unplugged = true;
        rig.loop(60);
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("robot-centric (heading lost"));
        assertDrivesForward();
    }

    /** After an Auto, forward follows the field: a camera fix makes it better. */
    @Test
    public void aCameraFixAfterAnAutoCorrectsForward() {
        RobotConstants.Vision.FUSION_ENABLED = true;
        turnPoseByCamera(teleOpAfterAnAuto(), -90); // the robot really faces away from the wall
        assertDrivesForward();
    }

    /** Once the driver chose forward, with the gamepad's button or the app's, a camera fix must not turn it. */
    @Test
    public void aCameraFixDoesNotTurnAForwardThatTheDriverChose() {
        for (int button = 0; button < 2; button++) {
            for (double before : new double[]{0, 45}) {
                RobotConstants.Vision.FUSION_ENABLED = true;
                TeleOpMain teleOp = teleOpAfterAnAuto();
                if (before != 0) turnPoseByCamera(teleOp, before);
                if (button == 0) {
                    RobotConstants.Controls.DRIVER_RESET_HEADING = RobotConstants.Button.BACK;
                    rig.driver.back = true;
                } else {
                    Kinetic.resetHeading();
                }
                rig.loop(4);
                rig.driver.back = false;
                assertDrivesForward();
                turnPoseByCamera(teleOp, 90);
                assertDrivesForward();
                rig.stop();
                rig = null;
            }
        }
    }

    /** The same for the app's button during INIT, also when a camera turned the pose before or after it. */
    @Test
    public void aForwardThatWasChosenInInitStays() {
        for (double before : new double[]{0, 45}) {
            RobotConstants.Vision.FUSION_ENABLED = true;
            Kinetic.setAlliance("red");
            PoseHandoff.save(60, 36, Math.PI / 2, KineticCommands.nowS());
            TeleOpMain teleOp = new TeleOpMain();
            rig = new OpModeRig(teleOp, nowS);
            pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
            rig.init();
            rig.initLoop(20);
            Kinetic.resetHeading(); // forward is where the robot faces now, not away from the wall
            rig.initLoop(3);
            if (before != 0) {
                teleOp.builtRobot().localizer().visionCorrection().addCorrection(0, 0, Math.toRadians(before / 4));
                rig.initLoop(3);
                Kinetic.resetHeading();
                rig.initLoop(3);
            }
            rig.start();
            Kinetic.setDriveMode(Kinetic.DriveMode.FIELD);
            rig.driver.left_stick_y = -1;
            rig.loop(5);
            assertDrivesForward();
            turnPoseByCamera(teleOp, -90);
            assertDrivesForward();
            rig.stop();
            rig = null;
        }
    }

    /** STOP before START, and INIT again: the pose from the Auto still counts. After START it does not. */
    @Test
    public void aSecondInitStillKnowsThePoseFromTheAuto() {
        PoseHandoff.save(60, 36, Math.PI / 2, KineticCommands.nowS());
        for (int init = 0; init < 3; init++) {
            rig = new OpModeRig(new TeleOpMain(), nowS);
            pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
            rig.init();
            rig.initLoop(20);
            assertEquals("INIT " + init + ": " + rig.screen, init < 2, rig.screen.toString().contains("heading 90.0 deg"));
            if (init == 1) rig.start();
            rig.stop();
        }
    }

    /** The robot is turned by hand in the first INIT. The second INIT must know that, with a sensor that starts at 0. */
    @Test
    public void aRobotMovedInTheFirstInitKeepsTheRightPoseInTheSecond() {
        PoseHandoff.save(60, 36, Math.PI / 2, KineticCommands.nowS());
        for (int init = 0; init < 2; init++) {
            rig = new OpModeRig(new TeleOpMain(), nowS);
            pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
            rig.init();
            rig.initLoop(20);
            assertTrue(rig.screen.toString(), rig.screen.toString().contains(init == 0 ? "heading 90.0 deg" : "heading 0.0 deg"));
            for (int deg = 85; deg >= 0 && init == 0; deg -= 5) {
                pinpoint.pose(60, 36, Math.toRadians(deg));
                rig.initLoop(4);
            }
            if (init == 1) rig.start();
            rig.stop();
        }
        assertFalse("after START it is old", PoseHandoff.take(KineticCommands.nowS(), new double[3]));
    }

    /** The sensor fails after somebody turned the robot in the first INIT: nobody knows its heading, so the old pose is useless. */
    @Test
    public void aPoseThatWasLostInTheFirstInitIsNotUsedInTheSecond() {
        PoseHandoff.save(60, 36, Math.PI / 2, KineticCommands.nowS());
        for (int init = 0; init < 2; init++) {
            rig = new OpModeRig(new TeleOpMain(), nowS);
            pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
            rig.init();
            rig.initLoop(20);
            assertEquals(rig.screen.toString(), init == 0, rig.screen.toString().contains("pose from the Auto"));
            pinpoint.pose(60, 36, 0);
            rig.initLoop(4);
            pinpoint.unplugged = true;
            rig.initLoop(20);
            rig.stop();
        }
    }

    /** The sensor is dead from the first loop: after a real wait nobody knows how the robot was turned. A short INIT proves nothing. */
    @Test
    public void aSensorThatNeverAnswersInTheFirstInitMakesTheOldPoseUseless() {
        for (int loops : new int[]{10, 160}) { // 0.05 and 0.8 seconds
            PoseHandoff.save(60, 36, Math.PI / 2, KineticCommands.nowS());
            for (int init = 0; init < 2; init++) {
                rig = new OpModeRig(new TeleOpMain(), nowS);
                pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
                pinpoint.unplugged = init == 0;
                rig.init();
                rig.initLoop(loops);
                assertEquals(loops + " loops: " + rig.screen, init == 0 || loops == 10,
                        rig.screen.toString().contains("pose from the Auto"));
                rig.stop();
            }
        }
    }

    /** INIT stopped with a list of problems, so there is no robot. The pose from the Auto still counts. */
    @Test
    public void stopAfterAnInitThatFailedChangesNothing() {
        PoseHandoff.save(60, 36, Math.PI / 2, KineticCommands.nowS());
        new TeleOpMain().stop();
        assertTrue(PoseHandoff.take(KineticCommands.nowS(), new double[3]));
    }

    /** The robot is turned by hand while TeleOp waits for START: the pose from the Auto must turn with it. */
    @Test
    public void aRobotMovedDuringInitKeepsTheRightPose() {
        PoseHandoff.save(60, 36, Math.PI / 2, KineticCommands.nowS());
        rig = new OpModeRig(new TeleOpMain(), nowS);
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
        rig = new OpModeRig(teleOp, nowS);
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

    /** One wheel rolls this far (inches) the way that drives the robot forward. */
    private void roll(FakeHardwareMap.Motor motor, double in) {
        double ticks = in / (Math.PI * RobotConstants.Drive.WHEEL_DIAMETER_IN) * Resolved.fromConstants().driveTicksPerRev()
                * RobotConstants.Drive.GEAR_RATIO;
        motor.rawTicks += motor.direction == DcMotorSimple.Direction.REVERSE ? -ticks : ticks;
    }

    /** One wheel slips at a wall for 2 seconds. The hub IMU is right, so the stick still points along the field. */
    @Test
    public void aSlippingWheelKeepsTheDriveFieldCentric() {
        for (int slips = 0; slips < 4; slips++) {
            RobotConstants.Localizer.TYPE = "driveEncoders";
            Kinetic.setDriveMode(Kinetic.DriveMode.FIELD);
            rig = new OpModeRig(new TeleOpMain(), nowS);
            FakeHardwareMap.Imu imu = rig.hardware.imu(RobotConstants.Hardware.IMU);
            rig.initAndStart();
            rig.driver.right_stick_x = -0.5f;
            turnLeft90(imu);
            rig.driver.right_stick_x = 0;
            rig.driver.left_stick_x = 1;
            FakeHardwareMap.Motor[] wheels = {rig.frontLeft, rig.frontRight, rig.backLeft, rig.backRight};
            for (int i = 0; i < 400; i++) { // 45 inches per second
                roll(wheels[slips], 0.225 * Math.signum(wheels[slips].power));
                rig.loop(1);
            }
            rig.driver.left_stick_x = 0;
            rig.driver.left_stick_y = -1;
            rig.loop(100);
            String screen = rig.screen.toString();
            assertTrue(screen, screen.contains("Drive field-centric"));
            assertFalse(screen, screen.contains("error"));
            assertTrue("away from the driver is the robot's right now", rig.frontLeft.power > 0.3
                    && rig.frontRight.power < -0.3 && rig.backLeft.power < -0.3 && rig.backRight.power > 0.3);
            rig.stop();
        }
    }

    /** Another robot holds this one, and all four wheels slip in a turn. The IMU was not proven yet, so it gets the blame. */
    @Test
    public void theResetHeadingButtonEndsAWrongImuError() {
        RobotConstants.Localizer.TYPE = "driveEncoders";
        Kinetic.setDriveMode(Kinetic.DriveMode.FIELD);
        rig = new OpModeRig(new TeleOpMain(), nowS);
        rig.initAndStart();
        rig.driver.right_stick_x = -1;

        for (int i = 0; i < 200; i++) {
            roll(rig.frontLeft, -0.225);
            roll(rig.backLeft, -0.225);
            roll(rig.frontRight, 0.225);
            roll(rig.backRight, 0.225);
            rig.loop(1);
        }
        rig.driver.right_stick_x = 0;
        rig.loop(20);
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("heading lost; press BACK to try again"));
        rig.driver.back = true;
        rig.loop(5);
        rig.driver.back = false;
        rig.loop(20);
        String screen = rig.screen.toString();
        assertTrue(screen, screen.contains("Drive field-centric"));
        assertFalse(screen, screen.contains("error"));
    }

    /** Something holds the robot in a turn, and all four wheels slip. */
    private void blockedTurn(int loops) {
        for (int i = 0; i < loops; i++) {
            roll(rig.frontLeft, -0.9);
            roll(rig.backLeft, -0.9);
            roll(rig.frontRight, 0.9);
            roll(rig.backRight, 0.9);
            rig.loop(1);
        }
    }

    /** The robot turns 90 degrees to the left, and its wheels and the hub IMU count that. */
    private void turnLeft90(FakeHardwareMap.Imu imu) {
        double radius = KineticAuto.project().effectiveRadiusIn();
        for (int i = 0; i < 100; i++) {
            imu.yawRad += Math.PI / 200;
            roll(rig.frontLeft, -radius * Math.PI / 200);
            roll(rig.backLeft, -radius * Math.PI / 200);
            roll(rig.frontRight, radius * Math.PI / 200);
            roll(rig.backRight, radius * Math.PI / 200);
            rig.loop(1);
        }
    }

    /** The heading comes back while the driver holds the stick: the robot must not suddenly go another way. */
    @Test
    public void aHeadingThatComesBackWaitsForTheStick() {
        aHeadingComesBack();
        String screen = rig.screen.toString();
        assertFalse(screen, screen.contains("error"));
        assertTrue(screen, screen.contains("robot-centric (let go of the left stick once"));
        assertDrivesForward();
        float[][] held = {{1, 0}, {0, -0.3f}}; // fully to the side, and a little forward
        for (float[] stick : held) {
            rig.driver.left_stick_x = stick[0];
            rig.driver.left_stick_y = stick[1];
            rig.loop(20);
            assertTrue(rig.screen.toString(), rig.screen.toString().contains("let go of the left stick once"));
        }

        rig.driver.left_stick_x = 0;
        rig.driver.left_stick_y = 0;
        rig.loop(20);
        rig.driver.left_stick_y = -1;
        rig.loop(20);
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("Drive field-centric"));
        assertDrivesRight();
    }

    /** Few sticks rest at exactly 0. Inside the drive's deadband, or very near the center, the stick counts as let go. */
    @Test
    public void aStickThatRestsOffCenterCountsAsLetGo() {
        double[][] rests = {{0.05, 0.08, 0}, {0.2, 0.15, 0}, {0.15, 0.12, 0.12}}; // deadband, stick x, stick y
        for (double[] rest : rests) {
            RobotConstants.Controls.STICK_DEADBAND = rest[0];
            aHeadingComesBack();
            assertTrue(rig.screen.toString(), rig.screen.toString().contains("let go of the left stick once"));
            rig.driver.left_stick_x = (float) rest[1];
            rig.driver.left_stick_y = (float) rest[2];
            rig.loop(2);
            assertTrue("deadband " + rest[0] + "\n" + rig.screen, rig.screen.toString().contains("Drive field-centric"));
            rig.stop();
        }
    }

    /** The reset heading button makes the robot's front "forward", so nothing jumps, and the driver can keep the stick held. */
    @Test
    public void theResetHeadingButtonDoesNotWaitForTheStick() {
        teleOpAfterAnAuto();
        pinpoint.unplugged = true;
        rig.loop(60);
        pinpoint.unplugged = false;
        rig.loop(20);
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("robot-centric"));
        rig.driver.back = true;
        rig.loop(5);
        rig.driver.back = false;
        assertDrivesForward();
        for (int i = 0; i < 90; i++) { // the robot turns to the left
            pinpoint.headingRad += Math.PI / 180;
            rig.loop(1);
        }
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("Drive field-centric"));
        assertDrivesRight();
    }

    /** A team can leave the reset heading button unbound. Then the lines must not ask for it. */
    @Test
    public void withoutAResetHeadingButtonALostHeadingAsksForInit() {
        teleOpAfterAnAuto();
        RobotConstants.Controls.DRIVER_RESET_HEADING = RobotConstants.Button.NONE;
        pinpoint.unplugged = true;
        rig.loop(60);
        assertAsksForInit();
        rig.stop();

        RobotConstants.Localizer.TYPE = "driveEncoders";
        Kinetic.setDriveMode(Kinetic.DriveMode.FIELD);
        rig = new OpModeRig(new TeleOpMain(), nowS);
        rig.initAndStart();
        rig.driver.left_stick_y = -1;
        blockedTurn(50);
        assertAsksForInit();
    }

    private void assertAsksForInit() {
        String screen = rig.screen.toString();
        assertTrue(screen, screen.contains("robot-centric (heading lost; press STOP and INIT again)"));
        assertTrue(screen, screen.contains("Press STOP and INIT to try again"));
        assertFalse(screen, screen.contains("NONE") || screen.contains("reset heading button"));
    }

    /** A tank drive is never field-centric, so the Drive line must not promise that. */
    @Test
    public void aTankIsNotToldThatItBecomesFieldCentric() {
        OpModeRig.installFiles("mirrorX", "tank", 90);
        aHeadingComesBack();
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("Drive robot-centric (tank)"));
    }

    /** TeleOp, field-centric, with the left stick held forward: the heading is lost, and then it comes back. */
    private void aHeadingComesBack() {
        RobotConstants.Localizer.TYPE = "driveEncoders";
        Kinetic.setDriveMode(Kinetic.DriveMode.FIELD);
        TeleOpMain teleOp = new TeleOpMain();
        rig = new OpModeRig(teleOp, nowS);
        FakeHardwareMap.Imu imu = rig.hardware.imu(RobotConstants.Hardware.IMU);
        rig.initAndStart();
        rig.driver.left_stick_y = -1;
        blockedTurn(50);
        assertTrue(teleOp.builtRobot().localizer().headingLost());
        turnLeft90(imu);
        rig.loop(20);
        assertFalse(teleOp.builtRobot().localizer().headingLost());
    }

    /** The hub IMU error ends the auto. Then another robot turns this one, and the IMU follows: the turn before is missing. */
    @Test
    public void aPoseThatWasLostInTheAutoIsNotHandedOver() {
        RobotConstants.Localizer.TYPE = "driveEncoders";
        rig = new OpModeRig(new AutoMain(), nowS);
        FakeHardwareMap.Imu imu = rig.hardware.imu(RobotConstants.Hardware.IMU);
        rig.initAndStart();
        untilDriving();
        blockedTurn(50);
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("does not know where it is"));
        turnLeft90(imu);
        rig.loop(20);
        String screen = rig.screen.toString();
        assertFalse(screen, screen.contains("does not see it"));
        assertTrue("it still says why the robot stands: " + screen, screen.contains("does not know where it is"));
        rig.stop();
        assertFalse(PoseHandoff.take(KineticCommands.nowS(), new double[3]));
    }

    /** The camera takes the pipeline request at INIT and does not answer: INIT and STOP must not wait for it. */
    @Test(timeout = 20000)
    public void aLimelightThatHangsAtInitDoesNotHoldUpTheOpMode() {
        RobotConstants.Vision.ENABLED = true;
        RobotConstants.Vision.BACKEND = "limelight";
        LimelightVisionIOTest.Camera camera = new LimelightVisionIOTest.Camera();
        camera.hangs = true;
        rig = new OpModeRig(new TeleOpMain(), nowS);
        rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        rig.hardware.add(RobotConstants.Hardware.LIMELIGHT, camera);
        rig.initAndStart();
        rig.driver.left_stick_y = -1;
        rig.loop(100);
        assertTrue(rig.drivePower() > 0.3);
        rig.stop();
        rig = null;
        camera.hangs = false;
    }

    /** The camera takes a request and does not answer: the drivers must keep control of the robot. */
    @Test(timeout = 20000)
    public void theDriveFollowsTheStickWhileTheLimelightHangs() {
        RobotConstants.Vision.ENABLED = true;
        RobotConstants.Vision.BACKEND = "limelight";
        LimelightVisionIOTest.Camera camera = new LimelightVisionIOTest.Camera();
        rig = new OpModeRig(new TeleOpMain(), nowS);
        rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        rig.hardware.add(RobotConstants.Hardware.LIMELIGHT, camera);
        rig.initAndStart();
        rig.driver.left_stick_y = -1;
        rig.loop(100);
        for (int i = 0; i < 1000 && !rig.screen.toString().contains("Vision OK"); i++) {
            LockSupport.parkNanos(2000000); // the camera's thread runs in real time
            rig.loop(1);
        }
        assertTrue(rig.screen.toString(), rig.screen.toString().contains("Vision OK"));
        assertTrue(rig.drivePower() > 0.3);
        camera.hangs = true;
        rig.loop(5);
        rig.driver.left_stick_y = 0;
        rig.loop(100);
        assertEquals("the stick was let go", 0, rig.drivePower(), 0.01);
        camera.hangs = false;
    }

    /** "auto" picks a camera: the message is about that camera, not about the word "auto". */
    @Test
    public void autoPicksACamera() {
        RobotConstants.Vision.ENABLED = true;
        RobotConstants.Vision.BACKEND = "auto";
        TeleOpMain teleOp = new TeleOpMain();
        rig = new OpModeRig(teleOp, nowS);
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
        pinpoint.calibratingReads = 12;
        Robot.START_WAIT_S = 30; // the wait is in real time, and this computer may be slow
        rig.initAndStartAtOnce();
        Robot.START_WAIT_S = 0.5;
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
