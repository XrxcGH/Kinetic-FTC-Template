// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.localization;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.FakeHardwareMap;
import org.firstinspires.ftc.teamcode.FakeOtos;
import org.firstinspires.ftc.teamcode.FakePinpoint;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/**
 * The Pinpoint and OTOS localizers with the SDK's own drivers on a fake I2C bus: the settings they send, the units and
 * signs of the pose, and what happens when the sensor drops out. No real sensor is involved.
 */
public class SensorLocalizerTest {
    private static final double EPS = 0.02;
    private final ExampleConstants constants = new ExampleConstants();
    private final FakeHardwareMap hardware = new FakeHardwareMap();
    private double now = 1000;

    @Before
    public void setUp() {
        constants.install();
    }

    @After
    public void tearDown() {
        constants.restore();
    }

    private void run(Localizers.Base l, int loops) {
        for (int i = 0; i < loops; i++) l.update(now += 20);
    }

    private static void assertStopsTheAuto(String why, Localizer l) {
        assertTrue(why, l.poseLost());
        assertTrue(why, l.headingLost());
        assertTrue(why, Double.isNaN(l.asPoseSource().pose()[0]));
        assertTrue(l.status(), l.status().startsWith("POSE LOST: "));
        assertArrayEquals("no speed left over", new double[3], l.velocity(), 0);
    }

    private static void assertPose(Localizer l, double x, double y, double h) {
        assertArrayEquals(new double[]{x, y, h}, l.pose(), EPS);
        assertFalse(l.status(), l.poseLost());
    }

    // ------------------------------------------------------------------------------------------------ Pinpoint

    private FakePinpoint pinpoint;

    private PinpointLocalizer pinpointAt(double x, double y, double h) {
        pinpoint = hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        PinpointLocalizer l = new PinpointLocalizer(hardware.map);
        run(l, 5);
        l.setPose(x, y, h);
        run(l, 5);
        assertPose(l, x, y, h);
        return l;
    }

    @Test
    public void thePinpointGetsItsSettingsAndKeepsItsSigns() {
        RobotConstants.Localizer.PINPOINT_X_POD_OFFSET_IN = 3;
        RobotConstants.Localizer.PINPOINT_Y_POD_OFFSET_IN = -4;
        RobotConstants.Localizer.PINPOINT_X_DIRECTION = RobotConstants.EncoderDirection.REVERSED;
        RobotConstants.Localizer.PINPOINT_Y_DIRECTION = RobotConstants.EncoderDirection.FORWARD;
        PinpointLocalizer l = pinpointAt(10, 20, 1);
        assertEquals(3 * 25.4, pinpoint.xPodOffsetMm, 1e-3);
        assertEquals(-4 * 25.4, pinpoint.yPodOffsetMm, 1e-3);
        assertEquals("the goBILDA 4-Bar pod", 19.894, pinpoint.ticksPerMm, 1e-3);
        assertEquals("x reversed, y forward", 1 << 4 | 1 << 3, pinpoint.directions);
        assertEquals("the pose set reaches the Pinpoint", 508, pinpoint.yMm, 1e-3);

        pinpoint.pose(11, 18.5, 0.9);
        pinpoint.xVelMm = 254;
        pinpoint.yVelMm = -508;
        run(l, 1);
        assertPose(l, 11, 18.5, 0.9);
        assertEquals(10, l.velocity()[0], EPS);
        assertEquals(-20, l.velocity()[1], EPS);
    }

    @Test
    public void aPinpointThatDropsOutLosesThePose() {
        for (int firmware = 1; firmware <= 3; firmware++) {
            for (int fault = 0; fault < 3; fault++) {
                String name = "firmware " + firmware + ", fault " + fault;
                pinpoint = hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
                pinpoint.firmware = firmware;
                PinpointLocalizer l = new PinpointLocalizer(hardware.map);
                run(l, 5);
                l.setPose(60, 12, 1.5);
                run(l, 5);
                if (fault == 0) pinpoint.unplugged = true;
                if (fault == 1) pinpoint.throwing = true;
                if (fault == 2) pinpoint.xMm = Float.NaN;
                run(l, 2);
                assertPose(l, 60, 12, 1.5);
                run(l, 10);
                assertStopsTheAuto(name, l);
                assertEquals(name + ": the last good pose stays", 60, l.pose()[0], EPS);

                pinpoint.unplugged = false;
                pinpoint.throwing = false;
                pinpoint.status = FakePinpoint.READY;
                pinpoint.pose(61, 12, 1.5);
                run(l, 50);
                assertStopsTheAuto(name + ", back again", l);
                l.setPose(60, 12, 1.5);
                run(l, 1);
                assertPose(l, 60, 12, 1.5);
            }
        }
    }

    /** The Pinpoint's heading comes from its own gyro, so a driver keeps field-centric driving without a pod. */
    @Test
    public void aPinpointWithoutAPodLosesThePoseAndKeepsTheHeading() {
        PinpointLocalizer l = pinpointAt(60, 12, 1.5);
        pinpoint.status = FakePinpoint.NO_X_POD;
        run(l, 10);
        pinpoint.headingRad = 1.6f;
        run(l, 1);
        assertTrue(l.poseLost());
        assertTrue(l.status(), l.status().contains("FAULT_X_POD_NOT_DETECTED"));
        assertFalse(l.headingLost());
        assertEquals(1.6, l.pose()[2], EPS);
        l.setPose(60, 12, 1.6); // the driver pressed reset heading
        run(l, 10);
        assertTrue(l.poseLost());
        assertFalse("also after a reset", l.headingLost());
        pinpoint.restart();
        run(l, 1);
        assertTrue("a gyro that started again is not believed", l.headingLost());
        run(l, 50);
        assertTrue(l.headingLost());
    }

    /** A pod that is gone for a moment comes back with all of its way at once. The gyro was right all the time. */
    @Test
    public void aPodThatComesBackWithAJumpLeavesTheHeading() {
        for (int gone = 1; gone <= 3; gone++) {
            PinpointLocalizer l = pinpointAt(60, 12, 1.5);
            pinpoint.status = FakePinpoint.NO_X_POD;
            run(l, gone);
            pinpoint.status = FakePinpoint.READY;
            pinpoint.pose(75, 12, 1.5);
            run(l, 10);
            assertTrue(gone + " bad reads: " + l.status(), l.poseLost());
            assertFalse(gone + " bad reads", l.headingLost());
            assertEquals(1.5, l.pose()[2], EPS);
        }
    }

    /** A Pinpoint that starts again forgets where it is and where it faces, also when that is not far from 0 degrees. */
    @Test
    public void aPinpointThatStartsAgainLosesASmallHeadingToo() {
        for (double deg : new double[]{10, 20, 30, 90}) {
            for (int gap = 0; gap <= 3; gap++) {
                PinpointLocalizer l = pinpointAt(40, 20, Math.toRadians(deg));
                pinpoint.throwing = true;
                run(l, gap);
                pinpoint.throwing = false;
                pinpoint.pose(0, 0, 0);
                run(l, 20);
                assertStopsTheAuto(deg + " degrees, " + gap + " reads failed", l);
            }
        }
    }

    /** A pod that counts the wrong way: the line names what to check once, without a second advice about a cable. */
    @Test
    public void theLineOfABackwardPodNamesOneThingToCheck() {
        PinpointLocalizer l = pinpointAt(60, 12, 0);
        l.driveMotion(new double[]{40, 0, 0}, null);
        for (int i = 1; i <= 60; i++) {
            pinpoint.pose(60 - 0.8 * i, 12, 0);
            run(l, 1);
        }
        assertTrue(l.status(), l.status().contains("PINPOINT_X_DIRECTION"));
        assertFalse(l.status(), l.status().contains("Check the sensor's cable"));
    }

    /** A pod's plug that makes contact again, and one bad read in between: the gyro was right all the time. */
    @Test
    public void aPodThatComesBackKeepsTheHeading() {
        PinpointLocalizer l = pinpointAt(60, 12, 1.5);
        pinpoint.status = FakePinpoint.NO_X_POD;
        for (int i = 1; i <= 40; i++) {
            pinpoint.throwing = i == 20;
            pinpoint.pose(60, 12 + 0.7 * i, 1.5 + 0.02 * i);
            run(l, 1);
        }
        assertTrue(l.poseLost());
        assertFalse(l.headingLost());
        pinpoint.status = FakePinpoint.READY;
        for (int i = 41; i <= 60; i++) {
            pinpoint.pose(60, 12 + 0.7 * i, 1.5 + 0.02 * i);
            run(l, 1);
        }
        assertTrue("x and y are not believed again", l.poseLost());
        assertFalse(l.headingLost());
        assertEquals("the heading goes on", 1.5 + 0.02 * 60, l.pose()[2], EPS);
    }

    @Test
    public void aGlitchAtFullSpeedLosesNothing() {
        for (int gap = 100; gap <= 200; gap += 50) {
            PinpointLocalizer l = pinpointAt(20, 12, 0);
            pinpoint.throwing = true;
            l.update(now + gap / 3.0);
            l.update(now + gap * 2 / 3.0);
            pinpoint.throwing = false;
            pinpoint.pose(20 + 0.07 * gap, 12, 0);
            l.update(now += gap);
            assertPose(l, 20 + 0.07 * gap, 12, 0);

            FakeOtos otos = hardware.otos(RobotConstants.Hardware.OTOS);
            OtosLocalizer o = new OtosLocalizer(hardware.map);
            run(o, 5);
            o.setPose(20, 12, 0);
            run(o, 5);
            otos.throwing = true;
            o.update(now + gap / 3.0);
            o.update(now + gap * 2 / 3.0);
            otos.throwing = false;
            otos.pose(20 + 0.07 * gap, 12, 0);
            o.update(now += gap);
            assertPose(o, 20 + 0.07 * gap, 12, 0);
        }
    }

    @Test
    public void aPinpointThatRestartsLosesThePoseAndGetsItsSettingsAgain() {
        PinpointLocalizer l = pinpointAt(60, 12, 1.5);
        pinpoint.restart();
        run(l, 10);
        assertStopsTheAuto("restarted at zero", l);
        l.setPose(60, 12, 1.5);
        assertEquals("the settings went out again", 19.894, pinpoint.ticksPerMm, 1e-3);
        run(l, 1);
        assertPose(l, 60, 12, 1.5);
    }

    @Test
    public void aFrozenPinpointIsNoticedOnlyWhileTheWheelsRoll() {
        PinpointLocalizer l = pinpointAt(60, 12, 1.5);
        run(l, 5000);
        assertPose(l, 60, 12, 1.5);
        double[] forward = {40, 0, 0};
        l.driveMotion(forward, forward);
        run(l, 100);
        assertStopsTheAuto("80 in of wheel travel", l);
    }

    @Test
    public void aPinpointThatNeverAnsweredHasNoPose() {
        pinpoint = hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        pinpoint.unplugged = true;
        PinpointLocalizer l = new PinpointLocalizer(hardware.map);
        run(l, 50);
        assertTrue(l.poseLost());
        assertTrue(l.status(), l.status().contains("the Pinpoint says"));
        l.setPose(60, 12, 1.5);
        assertTrue("an auto must not start", Double.isNaN(l.asPoseSource().pose()[0]));
        pinpoint.unplugged = false;
        l.setPose(60, 12, 1.5);
        assertEquals("plugged in and set again: at once", 60, l.asPoseSource().pose()[0], EPS);
    }

    /** Plugged in during INIT: the settings that were sent while it did not answer are sent again. */
    @Test
    public void aPinpointThatAnswersLateGetsItsSettings() {
        RobotConstants.Localizer.PINPOINT_X_POD_OFFSET_IN = 3;
        RobotConstants.Localizer.PINPOINT_Y_POD_OFFSET_IN = -4;
        RobotConstants.Localizer.PINPOINT_X_DIRECTION = RobotConstants.EncoderDirection.REVERSED;
        pinpoint = hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        pinpoint.unplugged = true;
        PinpointLocalizer l = new PinpointLocalizer(hardware.map);
        run(l, 10);
        pinpoint.unplugged = false;
        run(l, 1);
        assertPose(l, 0, 0, 0);
        assertEquals(19.894, pinpoint.ticksPerMm, 1e-3);
        assertEquals(1 << 4 | 1 << 3, pinpoint.directions);
        assertEquals(3 * 25.4, pinpoint.xPodOffsetMm, 1e-3);
        assertEquals(-4 * 25.4, pinpoint.yPodOffsetMm, 1e-3);

        pinpoint.ticksPerMm = -1;
        run(l, 10);
        assertEquals("sent once, not after every good read", -1, pinpoint.ticksPerMm, 0);
    }

    @Test
    public void oneBadReadDoesNotSendTheSettingsAgain() {
        PinpointLocalizer l = pinpointAt(60, 12, 1.5);
        pinpoint.ticksPerMm = -1;
        pinpoint.unplugged = true;
        run(l, 1);
        pinpoint.unplugged = false;
        run(l, 5);
        assertPose(l, 60, 12, 1.5);
        assertEquals("not sent again", -1, pinpoint.ticksPerMm, 0);
    }

    /** New settings can move the Pinpoint's own pose, so the pose is written back after them. */
    @Test
    public void lateSettingsDoNotMoveThePose() {
        pinpoint = hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        pinpoint.unplugged = true;
        PinpointLocalizer l = new PinpointLocalizer(hardware.map);
        run(l, 10);
        pinpoint.pose(60, 12, 1.5);
        pinpoint.offsetMovesXMm = 25.4f;
        pinpoint.unplugged = false;
        run(l, 5);
        assertPose(l, 60, 12, 1.5);
    }

    @Test
    public void aPinpointThatOnlyCalibratesGetsItsSettingsOnce() {
        pinpoint = hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        pinpoint.calibratingReads = 5;
        PinpointLocalizer l = new PinpointLocalizer(hardware.map);
        pinpoint.ticksPerMm = -1;
        run(l, 10);
        assertPose(l, 0, 0, 0);
        assertEquals("not sent again", -1, pinpoint.ticksPerMm, 0);
    }

    // ------------------------------------------------------------------------------------------------ OTOS

    /** Plugged in during INIT, or later with a reset: the settings go out, and the line says READY. */
    @Test
    public void anOtosThatAnswersLateGetsItsSettingsAndSaysReady() {
        RobotConstants.Localizer.OTOS_LINEAR_SCALAR = 1.05;
        RobotConstants.Localizer.OTOS_OFFSET_X_IN = 5;
        for (int how = 0; how < 3; how++) { // before the first read, after bad reads, and after a reset on top
            otos = hardware.otos(RobotConstants.Hardware.OTOS);
            otos.unplugged = true;
            OtosLocalizer l = new OtosLocalizer(hardware.map);
            if (how > 0) run(l, 10);
            if (how == 2) l.setPose(0, 0, 0);
            otos.unplugged = false;
            run(l, 1);
            assertEquals("how " + how, "READY", l.status());
            assertPose(l, 0, 0, 0);
            assertEquals("how " + how, 50, otos.linearScalar());
            assertEquals("how " + how, 5 * 0.0254 * 3276.8, otos.offsetX(), 1);
        }
    }

    private FakeOtos otos;

    private OtosLocalizer otosAt(double x, double y, double h) {
        otos = hardware.otos(RobotConstants.Hardware.OTOS);
        OtosLocalizer l = new OtosLocalizer(hardware.map);
        run(l, 5);
        l.setPose(x, y, h);
        run(l, 5);
        assertPose(l, x, y, h);
        return l;
    }

    @Test
    public void theOtosGetsItsSettingsAndKeepsItsSigns() {
        RobotConstants.Localizer.OTOS_LINEAR_SCALAR = 1.05;
        RobotConstants.Localizer.OTOS_ANGULAR_SCALAR = 0.98;
        RobotConstants.Localizer.OTOS_OFFSET_X_IN = 5;
        OtosLocalizer l = otosAt(10, 20, 1);
        assertEquals("READY", l.status());
        assertEquals(50, otos.linearScalar());
        assertEquals(-20, otos.angularScalar(), 1);
        assertEquals(5 * 0.0254 * 3276.8, otos.offsetX(), 1);
        otos.pose(11, 18.5, 0.9);
        run(l, 1);
        assertPose(l, 11, 18.5, 0.9);
    }

    @Test
    public void anOtosThatDropsOutLosesThePose() {
        for (double[] at : new double[][]{{60, 12, 1.5}, {0, 0, 0}}) {
            for (int fault = 0; fault < 3; fault++) {
                String name = "at " + at[0] + ", fault " + fault;
                OtosLocalizer l = otosAt(at[0], at[1], at[2]);
                if (fault == 0) otos.unplugged = true; // all zeros: at (0, 0, 0) that looks like a real pose
                if (fault == 1) otos.throwing = true;
                if (fault == 2) otos.status(0x80);
                run(l, 15);
                assertStopsTheAuto(name, l);
                otos.unplugged = false;
                otos.throwing = false;
                otos.status(0);
                run(l, 50);
                assertStopsTheAuto(name + ", back again", l);
                l.setPose(at[0], at[1], at[2]);
                run(l, 1);
                assertPose(l, at[0], at[1], at[2]);
            }
        }
    }

    @Test
    public void anOtosThatRestartsLosesThePoseAndGetsItsSettingsAgain() {
        RobotConstants.Localizer.OTOS_LINEAR_SCALAR = 1.05;
        OtosLocalizer l = otosAt(60, 12, 1.5);
        otos.restart();
        run(l, 10);
        assertStopsTheAuto("restarted at zero", l);
        l.setPose(60, 12, 1.5);
        assertEquals(50, otos.linearScalar());
    }

    @Test
    public void anOtosThatStandsStillKeepsItsPose() {
        OtosLocalizer l = otosAt(60, 12, 1.5);
        run(l, 5000);
        assertPose(l, 60, 12, 1.5);
        double[] forward = {40, 0, 0};
        l.driveMotion(forward, forward);
        run(l, 100);
        assertStopsTheAuto("frozen while the wheels roll", l);
    }
}
