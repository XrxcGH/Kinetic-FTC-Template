// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import com.kinetic.auto.KineticClock;
import com.kinetic.auto.KineticCommands;
import com.kinetic.core.KineticCore;
import com.kinetic.core.Topic;

import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Arm;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Lift;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Turret;
import org.junit.After;
import org.junit.Assume;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Method;
import java.util.List;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

/**
 * Robot.update() on fakes: one read per hub before the first read, the localizer before vision before the
 * publishes, the mechanisms only after START, one Kinetic.loop() per update and last, setPose resetting vision with the
 * localizer (directly and through the drive the autos use), stop, and no allocation per loop.
 */
public class RobotUpdateOrderTest {
    private static final String LOOP = "kinetic.loop";

    private final ExampleConstants constants = new ExampleConstants();
    private boolean flywheelEnabled;
    private boolean intakeEnabled;
    private boolean visionEnabled;
    private boolean hasSensor;
    private FakeRobotParts parts;
    private double now = 100;

    @Before
    public void setUp() {
        constants.install();
        flywheelEnabled = RobotConstants.Mechanisms.Flywheel.ENABLED;
        intakeEnabled = RobotConstants.Mechanisms.Intake.ENABLED;
        visionEnabled = RobotConstants.Vision.ENABLED;
        hasSensor = RobotConstants.Mechanisms.Intake.HAS_SENSOR;
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = true;
        RobotConstants.Mechanisms.Flywheel.ENABLED = true;
        RobotConstants.Mechanisms.Intake.ENABLED = true;
        RobotConstants.Vision.ENABLED = true;
        KineticCommands.setClock(new KineticClock() {
            @Override
            public double nowS() {
                return now;
            }
        });
        parts = new FakeRobotParts(2);
    }

    @After
    public void tearDown() {
        RobotConstants.Mechanisms.Flywheel.ENABLED = flywheelEnabled;
        RobotConstants.Mechanisms.Intake.ENABLED = intakeEnabled;
        RobotConstants.Vision.ENABLED = visionEnabled;
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = hasSensor;
        KineticCommands.setClock(null);
        Lift.forgetZero();
        Arm.forgetZero();
        Turret.forgetZero();
        constants.restore();
    }

    private Robot robot() {
        return new Robot(parts, new Runnable() {
            @Override
            public void run() {
                parts.record(LOOP);
            }
        });
    }

    private Robot started() {
        Robot r = robot();
        r.start(RobotState.Mode.TELEOP);
        return r;
    }

    private void update(Robot r) {
        now += 0.02;
        r.update();
    }

    private static int first(List<String> events, String suffix) {
        for (int i = 0; i < events.size(); i++) {
            if (events.get(i).endsWith(suffix)) return i;
        }
        return -1;
    }

    private static int last(List<String> events, String suffix) {
        for (int i = events.size() - 1; i >= 0; i--) {
            if (events.get(i).endsWith(suffix)) return i;
        }
        return -1;
    }

    // ------------------------------------------------------------------------------------------------ order

    @Test
    public void eachHubIsReadOnceBeforeTheFirstSensor() {
        Robot r = started();
        assertEquals(2, r.hubCount());
        for (int loop = 0; loop < 3; loop++) {
            parts.events.clear();
            update(r);
            List<String> e = parts.events;
            assertEquals("hub 0, once per loop", 1, parts.count("hub0.readAll"));
            assertEquals("hub 1, once per loop", 1, parts.count("hub1.readAll"));
            int hubsRead = Math.max(e.indexOf("hub0.readAll"), e.indexOf("hub1.readAll"));
            assertEquals("the hubs are read first", 1, hubsRead);
            for (int i = 0; i < e.size(); i++) {
                String event = e.get(i);
                if (event.endsWith(".read") || event.equals("localizer.update")) {
                    assertTrue(event + " after the hubs", i > hubsRead);
                }
            }
        }
    }

    @Test
    public void theLocalizerComesBeforeVisionBeforeThePublishes() {
        Robot r = started();
        parts.events.clear();
        update(r);
        List<String> e = parts.events;
        int localizer = e.indexOf("localizer.update");
        int visionHeading = e.indexOf("vision.heading");
        int visionRead = e.indexOf("vision.read");
        int intake = e.indexOf("intake.read");
        int flywheel = e.indexOf("flywheel.read");
        int drive = e.indexOf("drive.read");
        int publish = e.indexOf("localizer.publish");
        assertTrue(localizer >= 0 && visionRead >= 0 && intake >= 0 && flywheel >= 0 && drive >= 0 && publish >= 0);
        assertTrue("vision gets the heading after the localizer's update", localizer < visionHeading);
        assertTrue("the localizer before vision", localizer < visionRead);
        assertTrue("vision before the drive", visionRead < drive);
        assertTrue("vision before the mechanisms", visionRead < intake && visionRead < flywheel);
        assertTrue("every read before the publishes",
                last(e, ".read") < publish && e.indexOf("localizer.update") < publish);
        assertEquals("the loop call is last", e.size() - 1, e.indexOf(LOOP));
    }

    @Test
    public void visionPublishesAfterTheLocalizerAndBeforeTheLoopCall() {
        final String[] seen = new String[2];
        parts.localizer.onPublish = new Runnable() {
            @Override
            public void run() {
                seen[0] = status();
            }
        };
        Robot r = new Robot(parts, new Runnable() {
            @Override
            public void run() {
                seen[1] = status();
            }
        });
        r.start(RobotState.Mode.TELEOP);
        update(r);
        String lastLoop = r.vision().inputs().status;
        update(r);
        String thisLoop = r.vision().inputs().status;
        assertFalse("the fake camera alternates", lastLoop.equals(thisLoop));
        assertEquals("not yet published when the localizer publishes", lastLoop, seen[0]);
        assertEquals("published before Kinetic.loop()", thisLoop, seen[1]);
    }

    private static String status() {
        Topic t = KineticCore.get().topics().get("Vision/status");
        return t == null ? null : (String) t.value();
    }

    @Test
    public void oneKineticLoopPerUpdateAndLast() {
        Robot r = robot();
        for (int i = 1; i <= 5; i++) {
            update(r);
            assertEquals(i, parts.count(LOOP));
            assertEquals(LOOP, parts.events.get(parts.events.size() - 1));
        }
        r.start(RobotState.Mode.AUTO);
        for (int i = 6; i <= 10; i++) {
            update(r);
            assertEquals(i, parts.count(LOOP));
            assertEquals(LOOP, parts.events.get(parts.events.size() - 1));
        }
    }

    @Test
    public void noMechanismRunsBeforeStart() {
        Robot r = robot();
        for (int i = 0; i < 3; i++) update(r);
        assertEquals("INIT reads no mechanism", 0, parts.count("intake.read") + parts.count("flywheel.read"));
        assertEquals("INIT still reads the localizer and vision", 3, parts.count("localizer.update"));
        assertEquals(3, parts.count("vision.read"));
        assertSame(RobotState.Mode.INIT, r.state().mode);
        r.start(RobotState.Mode.TELEOP);
        update(r);
        assertEquals(1, parts.count("intake.read"));
        assertEquals(1, parts.count("flywheel.read"));
        assertTrue(r.started());
        assertSame(RobotState.Mode.TELEOP, r.state().mode);
    }

    // ------------------------------------------------------------------------------------------------ poses

    @Test
    public void setPoseResetsVisionWithTheLocalizer() {
        Robot r = started();
        update(r);
        r.setPose(10, 20, 0.5);
        assertEquals(1, parts.localizer.setPoses);
        assertEquals(10, parts.localizer.pose[0], 1e-9);
        assertNotNull(r.vision().estimator());
        assertEquals("the estimator starts at the same pose", 10, r.vision().estimator().x(), 1e-9);
        assertEquals(20, r.vision().estimator().y(), 1e-9);
        assertEquals(0.5, r.vision().estimator().heading(), 1e-9);
        assertEquals(10, r.state().x, 1e-9);
        assertEquals(20, r.state().y, 1e-9);
    }

    @Test
    public void theAutosDriveResetsVisionToo() {
        Robot r = started();
        update(r);
        // the auto runner sets the starting pose through the drivetrain it was given
        r.drive().setPose(-30, 40, 1.0);
        assertEquals(1, parts.localizer.setPoses);
        assertEquals(-30, parts.localizer.pose[0], 1e-9);
        assertEquals(-30, r.vision().estimator().x(), 1e-9);
        assertEquals(40, r.vision().estimator().y(), 1e-9);
        assertEquals(1.0, r.vision().estimator().heading(), 1e-9);
        double[] p = r.drive().pose();
        assertEquals(-30, p[0], 1e-9);
        assertEquals(40, p[1], 1e-9);
    }

    @Test
    public void inShadowVisionNeverMovesTheLocalizer() {
        boolean fusion = RobotConstants.Vision.FUSION_ENABLED;
        RobotConstants.Vision.FUSION_ENABLED = false;
        try {
            Robot r = started();
            for (int i = 0; i < 10; i++) update(r);
            assertEquals("no pose set by vision", 0, parts.localizer.setPoses);
            assertSame(RobotState.PoseSource.ODOMETRY, r.state().poseSource);
            assertFalse(r.vision().correctionHandedOver());
        } finally {
            RobotConstants.Vision.FUSION_ENABLED = fusion;
        }
    }

    @Test
    public void stopStopsTheCameraAndTheMechanisms() {
        Robot r = started();
        r.superstructure().intake();
        update(r);
        assertTrue(parts.intakeIO.power != 0);
        r.stop();
        assertTrue(parts.camera.stopped);
        assertEquals(0, parts.intakeIO.power, 1e-9);
        assertSame(Superstructure.State.IDLE, r.superstructure().state());
        assertSame(RobotState.Mode.STOPPED, r.state().mode);
        assertFalse(r.started());
        assertEquals("the light goes off", 0, parts.light.position, 1e-9);
    }

    @Test
    public void aFailureInOnePartDoesNotKeepTheOthersRunning() {
        Robot r = started();
        r.superstructure().intake();
        update(r);
        parts.driveIO.failing = true;
        parts.camera.failing = true;
        try {
            r.stop();
        } catch (IllegalStateException expected) {
            // the Driver Station shows it
        }
        assertEquals(0, parts.intakeIO.power, 1e-9);
        assertTrue(parts.camera.stopped);
        assertEquals("the light goes off", 0, parts.light.position, 1e-9);
    }

    @Test
    public void onlyAnAutoWatchesThePodsWhileItDrives() {
        Robot r = started();
        r.drive().drive(1, 0, 0, false);
        update(r);
        assertNull("a driver may push a wall", parts.localizer.askedMotion);
        r.start(RobotState.Mode.AUTO);
        r.drive().drive(1, 0, 0, false);
        update(r);
        assertTrue(parts.localizer.askedMotion[0] > 20);
        assertNull("no drive encoder counts", parts.localizer.measuredMotion);
    }

    // ------------------------------------------------------------------------------------------------ allocation

    /**
     * The bytes this thread allocated so far, from the desktop JVM's {@code com.sun.management.ThreadMXBean} (read by
     * reflection: the Android compile classpath has no java.lang.management); -1 where that is not available.
     */
    private static long allocatedBytes() {
        try {
            Object bean = Class.forName("java.lang.management.ManagementFactory").getMethod("getThreadMXBean")
                    .invoke(null);
            Class<?> sun = Class.forName("com.sun.management.ThreadMXBean");
            if (!sun.isInstance(bean)) return -1;
            if (!(Boolean) sun.getMethod("isThreadAllocatedMemorySupported").invoke(bean)) return -1;
            sun.getMethod("setThreadAllocatedMemoryEnabled", boolean.class).invoke(bean, true);
            Method bytes = sun.getMethod("getThreadAllocatedBytes", long.class);
            return (Long) bytes.invoke(bean, Thread.currentThread().getId());
        } catch (Exception e) {
            return -1;
        }
    }

    @Test
    public void aSilentHubIsNamedAndLightsTheFaultLight() {
        Robot r = started();
        update(r);
        assertEquals("", r.hubProblem());
        assertFalse(r.fault());
        parts.hubs[1].answers = false;
        update(r);
        assertTrue(r.hubProblem(), r.hubProblem().startsWith("a fake hub does not answer"));
        assertTrue(r.fault());
        parts.hubs[1].answers = true;
        update(r);
        assertEquals("", r.hubProblem());
        assertFalse(r.fault());
    }

    /**
     * Robot's own loop (hubs, localizer, vision, drive, superstructure, state, lights, and publishing) allocates
     * nothing. The mechanisms are left out: Kinetic's KineticMechanismControl.update allocates in the library
     * (reported), which this class cannot change.
     */
    @Test
    public void noAllocationPerLoop() {
        Assume.assumeTrue("the JVM reports allocated bytes", allocatedBytes() >= 0);
        RobotConstants.Mechanisms.Flywheel.ENABLED = false;
        RobotConstants.Mechanisms.Intake.ENABLED = false;
        Robot r = new Robot(parts, new Runnable() {
            @Override
            public void run() {
                // Kinetic.loop() allocates only in its once-a-second publish; this test runs on a fake clock
            }
        });
        parts.recording = false;
        r.start(RobotState.Mode.TELEOP);
        for (int i = 0; i < 500; i++) update(r); // warm up: topics created, handles cached, classes loaded
        allocatedBytes();
        int loops = 2000;
        long before = allocatedBytes();
        for (int i = 0; i < loops; i++) update(r);
        long bytes = allocatedBytes() - before;
        // any object made every loop is at least 16 bytes; the reading itself and rare store events cost a little
        assertTrue("allocated " + bytes + " bytes in " + loops + " loops", bytes < 4L * loops);
    }
}
