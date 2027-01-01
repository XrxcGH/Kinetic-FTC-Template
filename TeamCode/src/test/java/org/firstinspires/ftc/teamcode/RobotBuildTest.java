// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import com.kinetic.Kinetic;
import com.kinetic.auto.KineticClock;
import com.kinetic.auto.KineticCommands;
import com.kinetic.auto.KineticProject;
import com.kinetic.core.KineticCore;
import com.kinetic.core.LogSink;
import com.kinetic.core.Topic;
import com.qualcomm.hardware.motors.GoBILDA5202Series;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.hardware.HardwareValidation;
import org.firstinspires.ftc.teamcode.hardware.HubReads;
import org.firstinspires.ftc.teamcode.hardware.Inventory;
import org.firstinspires.ftc.teamcode.hardware.SetupReport;
import org.firstinspires.ftc.teamcode.subsystems.drive.DriveIO;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.drive.TankDrive;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Arm;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Lift;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.util.LedSignals;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

/**
 * How Robot builds itself (C8): the hardware check first (a drive or localizer problem stops INIT with the whole list,
 * before any part), only ENABLED mechanisms are built, an enabled one whose device is missing logs one plain line and
 * stays off, and the robot still runs; plus RobotState and the lights it drives.
 */
public class RobotBuildTest {
    private final ExampleConstants constants = new ExampleConstants();
    private final List<String> lines = new ArrayList<String>();
    private FakeRobotParts parts;
    private double now = 100;

    @Before
    public void setUp() {
        constants.install();
        KineticCommands.setClock(new KineticClock() {
            @Override
            public double nowS() {
                return now;
            }
        });
        parts = new FakeRobotParts(1);
        Kinetic.setAlliance(null);
        lines.clear();
        KineticCore.get().setLogSink(new LogSink() {
            @Override
            public void log(String level, String src, String msg) {
                if (Robot.NAME.equals(src)) lines.add(level + ": " + msg);
            }
        });
    }

    @After
    public void tearDown() {
        Kinetic.setAlliance(null);
        KineticCore.get().setLogSink(null);
        KineticCommands.setClock(null);
        constants.restore();
        Lift.forgetZero();
        Arm.forgetZero();
        Turret.forgetZero();
    }

    private static void enableAll(boolean on) {
        RobotConstants.Mechanisms.Lift.ENABLED = on;
        RobotConstants.Mechanisms.Arm.ENABLED = on;
        RobotConstants.Mechanisms.Flywheel.ENABLED = on;
        RobotConstants.Mechanisms.Turret.ENABLED = on;
        RobotConstants.Mechanisms.Intake.ENABLED = on;
        RobotConstants.Mechanisms.Claw.ENABLED = on;
    }

    private void update(Robot r) {
        now += 0.02;
        r.update();
    }

    @Test
    public void aLimitSwitchWithADriveMotorsNameTurnsOnlyTheLiftOff() {
        RobotConstants.Mechanisms.Lift.ENABLED = true;
        RobotConstants.Mechanisms.Arm.ENABLED = true;
        parts.renamed.put("LIFT_LIMIT", RobotConstants.Hardware.FRONT_LEFT);
        Robot r = new Robot(parts);
        assertNull(r.lift());
        assertNotNull(r.arm());
        assertNotNull(r.drive());
        assertFalse("the lift is never built", parts.built.contains("Lift"));
        assertEquals("Lift", r.offMechanisms());
    }

    /** With the drive's constant wrong, the lift would be off and the drive would still move its motor. */
    @Test
    public void aDriveMotorWithTheLiftMotorsNameStopsInitBeforeAnyPart() {
        RobotConstants.Mechanisms.Lift.ENABLED = true;
        parts.renamed.put("FRONT_LEFT", RobotConstants.Hardware.LIFT_LEFT);
        try {
            new Robot(parts);
            fail("INIT should stop");
        } catch (IllegalStateException e) {
            String m = e.getMessage();
            assertTrue(m, m.startsWith("1 hardware problem stops INIT:"));
            assertTrue(m, m.contains("Hardware.FRONT_LEFT and RobotConstants.Hardware.LIFT_LEFT are both"));
        }
        assertEquals("no other part was asked for", 0, parts.partsAsked);
    }

    /** Turning one of the two off would leave the other one moving the shared motor, so nothing says to do that. */
    @Test
    public void twoMechanismsWithOneNameAreBothOffAndBothConstantsAreNamed() {
        String[][] pairs = {{"LIFT_LEFT", "ARM", "Lift, Arm"}, {"FLYWHEEL", "TURRET", "Flywheel, Turret"},
                {"INTAKE", "CLAW", "Intake, Claw"}};
        for (String[] pair : pairs) {
            enableAll(true);
            parts = new FakeRobotParts(1);
            parts.renamed.put(pair[0], "shared");
            parts.renamed.put(pair[1], "shared");
            Robot r = new Robot(parts);
            assertEquals(pair[2], r.offMechanisms());
            assertEquals("the other four are built", 4, parts.built.size());
            for (String name : pair[2].split(", ")) assertFalse(name, parts.built.contains(name));
            assertEquals(2, r.offReasons().size());
            for (String why : r.offReasons()) {
                assertTrue(why, why.contains("Hardware." + pair[0] + " and "));
                assertTrue(why, why.contains("Hardware." + pair[1] + " are both \"shared\""));
                assertFalse(why, why.contains("ENABLED"));
            }
        }
    }

    @Test
    public void aLightWithADriveMotorsNameStaysOff() {
        // auto finds a light only when a servo with its name is there
        parts.inventory = FakeRobotParts.defaultBuilder().servo(RobotConstants.Hardware.LED).build();
        parts.renamed.put("LED", RobotConstants.Hardware.FRONT_LEFT);
        Robot r = new Robot(parts);
        assertFalse(r.leds().enabled());
        assertTrue(r.setup().text(), r.setup().text().contains("RobotConstants.Hardware.LED are both"));
    }

    @Test
    public void aCameraWithADriveMotorsNameStaysOffAndTheRobotDrives() {
        RobotConstants.Vision.ENABLED = true;
        parts.renamed.put("WEBCAM", RobotConstants.Hardware.FRONT_LEFT);
        Robot r = new Robot(parts);
        assertFalse(r.vision().enabled());
        String status = r.vision().status();
        assertTrue("names both constants: " + status, status.contains("Hardware.FRONT_LEFT and ")
                && status.contains("Hardware.WEBCAM are both"));
        assertNotNull(r.drive());
        assertTrue("the light shows a fault", r.fault());
    }

    @Test
    public void withEveryMechanismOffNoneIsBuilt() {
        Robot r = new Robot(parts);
        assertTrue("a disabled mechanism is never built", parts.built.isEmpty());
        assertNull(r.lift());
        assertNull(r.arm());
        assertNull(r.flywheel());
        assertNull(r.turret());
        assertNull(r.intake());
        assertNull(r.claw());
        assertTrue(r.superstructure().empty());
        assertEquals("", r.offMechanisms());
        assertTrue("nothing to log", lines.isEmpty());
        assertFalse(r.fault());
        r.start(RobotState.Mode.TELEOP);
        update(r);
        assertFalse("the superstructure's commands are no-ops", r.superstructure().intake());
    }

    @Test
    public void theSetupReportComesFirstAndIsLoggedOnce() {
        final List<String> setupLog = new ArrayList<String>();
        KineticCore.get().setLogSink(new LogSink() {
            @Override
            public void log(String level, String src, String msg) {
                if (SetupReport.LOG_SOURCE.equals(src)) setupLog.add(level + ": " + msg);
            }
        });
        Robot r = new Robot(parts);
        assertEquals("the setup is resolved once", 1, parts.setups);
        assertEquals("the setup comes before any other part", 0, parts.partsAskedBeforeSetup);
        assertTrue("the other parts are built after it", parts.partsAsked > 0);
        // No behavior change: the shipped constants with the default configuration names have no error or warning.
        assertEquals(r.setup().text(), 0, HardwareValidation.at(r.setup().problems(),
                HardwareValidation.Level.ERROR).size());
        assertEquals(r.setup().text(), 0, HardwareValidation.at(r.setup().problems(),
                HardwareValidation.Level.WARNING).size());
        assertEquals(SetupReport.HEADER, r.setup().line(0));
        assertEquals("  " + parts.localizer.type(), r.deviceStatusLabel());
        assertEquals(1, setupLog.size());
        assertEquals("info: " + r.setup().text(), setupLog.get(0));
    }

    @Test
    public void theDefaultProjectBuildsTheMecanumDrive() {
        Robot r = new Robot(parts);
        assertTrue(r.drive() instanceof MecanumDrive);
    }

    /** A tank robot: the one project setting picks TankDrive, with or without the back pair. */
    @Test
    public void aTankProjectBuildsTheTankDrive() {
        parts.project = KineticProject.parse("{\"version\":1,\"robot\":{\"drivetrain\":\"tank\"}}");
        Robot r = new Robot(parts);
        assertEquals(r.setup().text(), 0, HardwareValidation.at(r.setup().problems(),
                HardwareValidation.Level.ERROR).size());
        assertTrue(r.drive() instanceof TankDrive);
        assertTrue("four motors: the back pair drives too", ((TankDrive) r.drive()).hasBackPair());
        r.start(RobotState.Mode.TELEOP);
        r.drive().drive(0.5, 0.5, 0, false);
        double[] p = parts.driveIO.powers;
        assertEquals("no strafe", p[DriveIO.FRONT_LEFT], p[DriveIO.FRONT_RIGHT], 1e-9);
        update(r);

        FakeRobotParts two = new FakeRobotParts(1);
        two.project = parts.project;
        two.inventory = Inventory.builder()
                .motors(Inventory.MotorType.ofSdkClass(GoBILDA5202Series.class), RobotConstants.Hardware.FRONT_LEFT,
                        RobotConstants.Hardware.FRONT_RIGHT)
                .imu(RobotConstants.Hardware.IMU)
                .pinpoint(RobotConstants.Hardware.PINPOINT)
                .build();
        Robot r2 = new Robot(two);
        assertTrue(r2.drive() instanceof TankDrive);
        assertFalse("two motors: no back pair", ((TankDrive) r2.drive()).hasBackPair());
    }

    /** An X-drive robot builds MecanumDrive, with the TeleOp-only warning. */
    @Test
    public void anXDriveProjectBuildsTheMecanumDrive() {
        parts.project = KineticProject.parse("{\"version\":1,\"robot\":{\"drivetrain\":\"xdrive\"}}");
        Robot r = new Robot(parts);
        assertTrue(r.drive() instanceof MecanumDrive);
        assertEquals(r.setup().text(), 1, HardwareValidation.at(r.setup().problems(),
                HardwareValidation.Level.WARNING).size());
    }

    @Test
    public void aDriveOrLocalizerProblemStopsInitWithTheWholeListBeforeAnyPart() {
        final List<String> setupLog = new ArrayList<String>();
        KineticCore.get().setLogSink(new LogSink() {
            @Override
            public void log(String level, String src, String msg) {
                if (SetupReport.LOG_SOURCE.equals(src)) setupLog.add(level + ": " + msg);
            }
        });
        RobotConstants.Mechanisms.Intake.ENABLED = true;
        parts.inventory = Inventory.empty();
        KineticCore.get().topics().remove("Setup/Localizer.TYPE");
        KineticCore.get().topics().remove("Setup/Drive.TICKS_PER_REV");
        try {
            new Robot(parts);
            fail("INIT should stop: nothing is configured");
        } catch (IllegalStateException e) {
            String m = e.getMessage();
            assertTrue(m, m.matches("(?s)\\d+ hardware problems stop INIT:\n.*"));
            for (String name : new String[]{RobotConstants.Hardware.FRONT_LEFT, RobotConstants.Hardware.FRONT_RIGHT,
                    RobotConstants.Hardware.BACK_LEFT, RobotConstants.Hardware.BACK_RIGHT}) {
                assertTrue(m, m.contains("no motor named \"" + name + "\""));
            }
            assertEquals("the same list is logged", Arrays.asList("error: " + m), setupLog);
        }
        assertEquals("no other part was asked for", 0, parts.partsAsked);
        assertTrue("no part was built", parts.built.isEmpty());
        assertTrue("no hub or sensor was touched", parts.events.isEmpty());

        // the resolution is published before INIT stops, so the app still learns it
        Topic type = KineticCore.get().topics().get("Setup/Localizer.TYPE");
        assertNotNull("Setup/Localizer.TYPE is published", type);
        assertEquals(RobotConstants.Localizer.TYPE, type.value());
        Topic ticks = KineticCore.get().topics().get("Setup/Drive.TICKS_PER_REV");
        assertNotNull("Setup/Drive.TICKS_PER_REV is published", ticks);
        assertTrue(String.valueOf(ticks.value()), ticks.value() instanceof Double);
    }

    @Test
    public void everyEnabledMechanismIsBuilt() {
        enableAll(true);
        Robot r = new Robot(parts);
        assertEquals(Arrays.asList("Lift", "Arm", "Flywheel", "Turret", "Intake", "Claw"), parts.built);
        assertNotNull(r.lift());
        assertNotNull(r.arm());
        assertNotNull(r.flywheel());
        assertNotNull(r.turret());
        assertNotNull(r.intake());
        assertNotNull(r.claw());
        assertTrue(lines.isEmpty());
        r.start(RobotState.Mode.TELEOP);
        update(r);
        assertTrue(parts.count("lift.read") > 0);
        assertEquals(1, parts.count("arm.read"));
        assertTrue(parts.count("turret.read") > 0);
    }

    @Test
    public void aMissingDeviceTurnsThatMechanismOffWithOneLine() {
        RobotConstants.Mechanisms.Lift.ENABLED = true;
        RobotConstants.Mechanisms.Claw.ENABLED = true;
        parts.missing.add("Lift");
        Robot r = new Robot(parts);
        assertNull("the lift stays off", r.lift());
        assertNotNull("the claw is built", r.claw());
        assertEquals("Lift", r.offMechanisms());
        assertEquals(1, lines.size());
        String line = lines.get(0);
        assertTrue(line, line.startsWith("warn: Lift is off: "));
        assertTrue("names the device: " + line, line.contains("\"liftMotor\""));
        assertTrue("names the fix: " + line, line.contains("RobotConstants.Mechanisms.Lift.ENABLED to false"));
        assertTrue("one sentence each, no double period: " + line, !line.contains(".."));

        r.start(RobotState.Mode.TELEOP);
        update(r);
        assertTrue("the light shows a fault", r.fault());
        assertSame(LedSignals.Signal.FAULT, r.leds().shown());
        assertTrue("the claw still works", r.superstructure().eject());
        assertEquals("still one line", 1, lines.size());
    }

    /** With ticks of 0 or less, a mechanism would push away from its goal. */
    @Test
    public void aMechanismWithImpossibleTicksStaysOffAndSaysWhy() {
        for (double ticks : new double[]{0, -114.4, Double.NaN}) {
            lines.clear();
            enableAll(true);
            RobotConstants.Mechanisms.Lift.TICKS_PER_IN = ticks;
            RobotConstants.Mechanisms.Arm.TICKS_PER_DEG = ticks;
            RobotConstants.Mechanisms.Flywheel.TICKS_PER_REV = ticks;
            RobotConstants.Mechanisms.Turret.TICKS_PER_DEG = ticks;
            Robot r = new Robot(parts);
            assertEquals("Lift, Arm, Flywheel, Turret", r.offMechanisms());
            assertNull(r.lift());
            assertNotNull("the others work", r.intake());
            assertEquals(4, r.offReasons().size());
            String why = r.offReasons().get(0);
            assertTrue(why, why.startsWith("Lift is off: Mechanisms.Lift.TICKS_PER_IN is " + ticks));
            assertTrue(why, why.contains("Correct it in RobotConstants"));
            assertTrue(r.fault());
        }
    }

    @Test
    public void twoMissingDevicesLogTwoLines() {
        enableAll(true);
        parts.missing.add("Arm");
        parts.missing.add("Intake");
        Robot r = new Robot(parts);
        assertEquals("Arm, Intake", r.offMechanisms());
        assertEquals(2, lines.size());
        assertNull(r.arm());
        assertNull(r.intake());
        assertNotNull(r.lift());
    }

    @Test
    public void aMissingCameraIsAFault() {
        RobotConstants.Vision.ENABLED = true;
        Robot ok = new Robot(parts);
        assertFalse(ok.fault());
        parts.cameraMissing = true;
        Robot missing = new Robot(parts);
        assertFalse(missing.vision().enabled());
        assertTrue("an enabled camera that is missing is a fault", missing.fault());
        update(missing);
        assertSame(LedSignals.Signal.FAULT, missing.leds().shown());
        RobotConstants.Vision.ENABLED = false;
        Robot off = new Robot(parts);
        assertFalse("vision turned off on purpose is no fault", off.fault());
    }

    @Test
    public void aLostPoseIsAFaultAndIsLoggedOnceAfterStart() {
        Robot r = new Robot(parts);
        update(r);
        assertFalse(r.fault());
        parts.localizer.lost = true;
        update(r);
        assertTrue(r.fault());
        assertTrue("INIT shows it already", lines.isEmpty());
        r.start(RobotState.Mode.TELEOP);
        for (int i = 0; i < 5; i++) update(r);
        assertEquals(lines.toString(), 1, lines.size());
        assertTrue(lines.get(0), lines.get(0).startsWith("error: The robot does not know where it is. POSE LOST: "));
        assertSame(LedSignals.Signal.FAULT, r.leds().shown());
        parts.localizer.lost = false;
        update(r);
        assertFalse(r.fault());
    }

    @Test
    public void aSilentHubIsLoggedOnce() {
        Robot r = new Robot(parts);
        r.start(RobotState.Mode.TELEOP);
        update(r);
        assertTrue(lines.toString(), lines.isEmpty());
        parts.hubs[0].answers = false;
        for (int i = 0; i < 5; i++) update(r);
        assertEquals(lines.toString(), 1, lines.size());
        assertTrue(lines.get(0), lines.get(0).startsWith("error: a fake hub does not answer"));
    }

    /** What a hub said in the last OpMode says nothing about the devices of the next one. */
    @Test
    public void theHubsAreForgottenWhenTheOpModeEnds() {
        Robot r = new Robot(parts);
        FakeHardwareMap hardware = new FakeHardwareMap();
        hardware.motor("m");
        HubReads.open(new HubReads("a silent hub", FakeHardwareMap.HUB, new HubReads.Source() {
            @Override
            public boolean read() {
                return false;
            }
        }));
        DcMotorEx motor = hardware.map.get(DcMotorEx.class, "m");
        assertFalse(HubReads.of(motor).answers());
        r.stop();
        assertTrue(HubReads.of(motor).answers());
    }

    @Test
    public void aCameraThatStopsAnsweringIsAFault() {
        RobotConstants.Vision.ENABLED = true;
        Robot r = new Robot(parts);
        for (int i = 0; i < 100; i++) update(r);
        assertFalse(r.fault());
        parts.camera.status = "ERROR";
        update(r);
        assertTrue(r.vision().failed());
        assertTrue(r.fault());
    }

    /** A pod that did not count in a short, slow move is not enough to stop an auto, but the log says it. */
    @Test
    public void theEndOfAnAutoWarnsAboutAPodThatDidNotCount() {
        for (RobotState.Mode mode : new RobotState.Mode[]{RobotState.Mode.AUTO, RobotState.Mode.TELEOP}) {
            lines.clear();
            Robot r = new Robot(parts);
            r.start(mode);
            update(r);
            parts.localizer.podWarning = "the left pod did not count";
            r.stop();
            assertEquals(lines.toString(), mode == RobotState.Mode.AUTO ? 1 : 0, lines.size());
        }
    }

    @Test
    public void theDriveHeadingIsInKineticsFieldFrame() {
        // the template names no Kinetic frame (Pedro), so a Pedro project's heading passes through
        Robot r = new Robot(parts);
        parts.localizer.pose[2] = 0.25;
        update(r);
        assertEquals(0.25, r.driveHeadingRad(), 1e-9);
        // an FTC-frame project: red's "forward" is +90 deg there and 0 in Pedro, so a quarter turn comes off
        assertEquals(0.25 - Math.PI / 2, Robot.headingInFrame(0.25, "ftc", "pedro"), 1e-9);
        assertEquals(0.25 + Math.PI / 2, Robot.headingInFrame(0.25, "pedro", "ftc"), 1e-9);
        assertEquals(0.25, Robot.headingInFrame(0.25, "ftc", "ftc"), 1e-9);
    }

    @Test
    public void robotStateFollowsTheRobot() {
        RobotConstants.Mechanisms.Intake.ENABLED = true;
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = true;
        Robot r = new Robot(parts);
        RobotState s = r.state();
        assertSame(RobotState.Mode.INIT, s.mode);
        assertSame(RobotConstants.Field.ALLIANCE, s.alliance);
        s.alliance("Blue");
        assertSame(RobotConstants.Alliance.BLUE, s.alliance);
        s.alliance("purple");
        assertSame("an unknown name is ignored", RobotConstants.Alliance.BLUE, s.alliance);
        update(r);
        assertSame("no match-wide alliance: Field.ALLIANCE", RobotConstants.Field.ALLIANCE, s.alliance);
        Kinetic.setAlliance("blue");
        parts.localizer.pose[0] = 12;
        parts.localizer.pose[1] = -3;
        parts.localizer.pose[2] = 0.25;
        update(r);
        assertEquals(12, s.x, 1e-9);
        assertEquals(-3, s.y, 1e-9);
        assertEquals(0.25, s.headingRad, 1e-9);
        assertSame("the match-wide alliance", RobotConstants.Alliance.BLUE, s.alliance);
        assertSame(RobotState.PoseSource.ODOMETRY, s.poseSource);
        assertTrue(s.heldKnown);
        assertEquals(0, s.heldCount);
        assertSame("INIT: ready", LedSignals.Signal.READY, r.leds().shown());

        r.start(RobotState.Mode.TELEOP);
        update(r);
        assertSame("after START: the alliance color", LedSignals.Signal.ALLIANCE_BLUE, r.leds().shown());
        r.superstructure().intake();
        update(r);
        assertSame(Superstructure.State.INTAKE, s.superstructure);
        assertSame(LedSignals.Signal.INTAKING, r.leds().shown());
        parts.intakeIO.distanceCm = 0;
        for (int i = 0; i < 6; i++) update(r); // the intake reads its sensor only every 0.1 seconds
        assertEquals(1, s.heldCount);
        assertTrue(s.holdsPiece());
        assertSame("a held piece stows", Superstructure.State.STOW, s.superstructure);
        assertSame(LedSignals.Signal.HAS_GAME_PIECE, r.leds().shown());
    }
}
