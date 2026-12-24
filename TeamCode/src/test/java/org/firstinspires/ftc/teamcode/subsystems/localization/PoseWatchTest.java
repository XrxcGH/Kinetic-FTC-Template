package org.firstinspires.ftc.teamcode.subsystems.localization;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

/** PoseWatch: when a run of bad reads, a jump, or a frozen pose means the pose is lost, and when it does not. */
public class PoseWatchTest {
    private static final double LOOP_MS = 20;
    private final PoseWatch watch = new PoseWatch();
    private double now = 1000;

    private void good(int loops, boolean changed) {
        for (int i = 0; i < loops; i++) watch.good(now += LOOP_MS, changed);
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
        good(1, true);
        assertTrue(watch.trusted());
    }

    @Test
    public void aShortGlitchIsForgiven() {
        good(5, true);
        bad(4);
        assertTrue(watch.trusted());
        good(1, true);
        assertNull(watch.reason());
        bad(4);
        assertTrue("the count starts again", watch.trusted());
    }

    /** The pose is set while the sensor works: two late reads of the old pose, in slow loops, after an earlier glitch. */
    @Test
    public void lateReadsAfterThePoseWasSetAreNotALoss() {
        good(5, true);
        for (int i = 0; i < 2; i++) watch.bad(now += 50, "a glitch just before");
        watch.poseSet();
        for (int i = 0; i < 2; i++) watch.bad(now += 50, "the old pose");
        assertTrue(watch.trusted());
        watch.good(now += 50, true);
        assertTrue(watch.trusted());
        assertNull(watch.reason());
    }

    @Test
    public void oneSlowLoopIsNotALoss() {
        good(5, true);
        now += 500;
        bad(1);
        now += 500;
        bad(1);
        assertTrue("two bad reads are too few, however long they took", watch.trusted());
    }

    @Test
    public void aRunOfBadReadsLosesThePoseUntilItIsSet() {
        good(5, true);
        bad(6);
        assertTrue(watch.lost());
        assertEquals("a test", watch.reason());
        good(100, true);
        assertTrue("a sensor that comes back is not believed: the robot moved meanwhile", watch.lost());
        watch.poseSet();
        assertFalse(watch.lost());
        assertFalse(watch.trusted());
        good(1, true);
        assertTrue(watch.trusted());
    }

    @Test
    public void standingStillIsNeverALoss() {
        good(1, true);
        good(100000, false);
        assertTrue(watch.trusted());
        watch.wheelSpeed(Double.NaN);
        good(1000, false);
        assertTrue("an unknown wheel speed is no evidence", watch.trusted());
    }

    @Test
    public void aPoseThatStandsStillWhileTheWheelsRollIsFrozen() {
        good(1, true);
        watch.wheelSpeed(30);
        good(9, false); // 5.4 in
        assertTrue(watch.trusted());
        good(1, true);
        good(9, false);
        assertTrue("one change starts the count again", watch.trusted());
        good(2, false);
        assertTrue(watch.lost());
    }

    @Test
    public void aJumpIsImplausibleAndFastDrivingIsNot() {
        double[] from = {10, 20, 3.1};
        good(1, true);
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

    @Test
    public void afterThePoseIsSetTheSensorMustAgreeWithIt() {
        double[] set = {60, 12, 1.57};
        assertNull("nothing to compare with yet", watch.implausible(set, new double[]{0, 0, 0}, now, true));
        watch.poseSet();
        assertNotNull(watch.implausible(set, new double[]{0, 0, 0}, now + 60000, true));
        assertNull(watch.implausible(set, new double[]{60, 12.1, 1.57}, now + 60000, true));
    }
}
