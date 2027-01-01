// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.localization;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

/** PoseWatch: when a run of bad reads or a jump means the pose is lost, and when it does not. */
public class PoseWatchTest {
    private static final double LOOP_MS = 20;
    private final PoseWatch watch = new PoseWatch();
    private double now = 1000;

    private void good(int loops) {
        for (int i = 0; i < loops; i++) watch.good(now += LOOP_MS);
    }

    private void bad(int loops) {
        for (int i = 0; i < loops; i++) watch.bad(now += LOOP_MS, "a test");
    }

    @Test
    public void nothingIsTrustedBeforeTheFirstGoodRead() {
        assertFalse(watch.trusted());
        bad(100);
        assertFalse(watch.trusted());
        assertFalse("never had a pose, so none was lost", watch.lost());
        good(1);
        assertTrue(watch.trusted());
    }

    @Test
    public void aShortGlitchIsForgiven() {
        good(5);
        bad(4);
        assertTrue(watch.trusted());
        good(1);
        assertNull(watch.reason());
        bad(4);
        assertTrue("the count starts again", watch.trusted());
    }

    /** The pose is set while the sensor works: two late reads of the old pose, in slow loops, after an earlier glitch. */
    @Test
    public void lateReadsAfterThePoseWasSetAreNotALoss() {
        good(5);
        for (int i = 0; i < 2; i++) watch.bad(now += 50, "a glitch just before");
        watch.poseSet();
        for (int i = 0; i < 2; i++) watch.bad(now += 50, "the old pose");
        assertTrue(watch.trusted());
        watch.good(now += 50);
        assertTrue(watch.trusted());
        assertNull(watch.reason());
    }

    @Test
    public void oneSlowLoopIsNotALoss() {
        good(5);
        now += 500;
        bad(1);
        now += 500;
        bad(1);
        assertTrue("two bad reads are too few, however long they took", watch.trusted());
    }

    @Test
    public void aRunOfBadReadsLosesThePoseUntilItIsSet() {
        good(5);
        bad(6);
        assertTrue(watch.lost());
        assertEquals("a test", watch.reason());
        good(100);
        assertTrue("a sensor that comes back is not believed: the robot moved meanwhile", watch.lost());
        watch.poseSet();
        assertFalse(watch.lost());
        assertFalse(watch.trusted());
        good(1);
        assertTrue(watch.trusted());
    }

    @Test
    public void countsThatStartAgainAreNotARoll() {
        good(1);
        assertTrue(watch.canRoll(4, now + LOOP_MS));
        assertFalse(watch.canRoll(-60, now + LOOP_MS));
        assertTrue("a slow loop allows a longer way", watch.canRoll(40, now + 300));
        assertTrue(watch.canTurn(0.5, now + LOOP_MS));
        assertFalse(watch.canTurn(-1.5, now + LOOP_MS));
    }

    @Test
    public void aJumpIsImplausibleAndFastDrivingIsNot() {
        double[] from = {10, 20, 3.1};
        good(1);
        assertNull(watch.implausible(from, new double[]{12, 20, -3.1}, now + LOOP_MS, true));
        assertNotNull(watch.implausible(from, new double[]{0, 0, 0}, now + LOOP_MS, true));
        assertNotNull(watch.implausible(from, new double[]{10, 20, 1.5}, now + LOOP_MS, true));
        assertNull("a slow loop allows a longer way", watch.implausible(from, new double[]{40, 20, 3.1}, now + 300,
                true));
        assertNull("wheels that count from zero have no jump", watch.implausible(from, new double[]{0, 0, 0}, now,
                false));
        assertNotNull(watch.implausible(from, new double[]{Double.NaN, 0, 0}, now, false));
        assertNotNull(watch.implausible(from, new double[]{0, Double.POSITIVE_INFINITY, 0}, now, false));
    }

    /** A gyro that starts again at zero is 90 degrees off: waiting must not make that possible. */
    @Test
    public void aWrongNumberDoesNotBecomePossibleByWaiting() {
        good(1);
        double at = now;
        for (int i = 0; i < 6; i++) {
            assertFalse(watch.canTurn(1.57, now + LOOP_MS));
            assertFalse(watch.canRoll(16, now + LOOP_MS));
            assertNotNull(watch.implausible(new double[3], new double[]{0, 0, 1.57}, now + LOOP_MS, true));
            bad(1);
        }
        assertTrue(now - at > PoseWatch.LOST_AFTER_MS);
        assertTrue(watch.lost());
    }

    /** 70 in/s and 5 rad/s through a glitch of 100, 150, and 200 ms. */
    @Test
    public void aFastRobotSurvivesAGlitch() {
        for (int gap = 100; gap <= 200; gap += 50) {
            now = 1000;
            good(1);
            double start = now;
            watch.bad(start + gap / 3.0, "a glitch");
            watch.bad(start + gap * 2 / 3.0, "a glitch");
            assertTrue(gap + " ms", watch.trusted());
            double in = 0.07 * gap;
            assertTrue(gap + " ms", watch.canRoll(in, start + gap));
            assertTrue(gap + " ms", watch.canTurn(0.005 * gap, start + gap));
            assertNull(watch.implausible(new double[3], new double[]{in, 0, 0.005 * gap}, start + gap, true));
            watch.good(start + gap);
        }
    }

    @Test
    public void afterThePoseIsSetTheSensorMustAgreeWithIt() {
        double[] set = {60, 12, 1.57};
        assertNull("nothing to compare with yet", watch.implausible(set, new double[]{0, 0, 0}, now, true));
        watch.poseSet();
        assertNotNull(watch.implausible(set, new double[]{0, 0, 0}, now + 60000, true));
        assertNull(watch.implausible(set, new double[]{60, 12.1, 1.57}, now + 60000, true));
    }
}
