// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.localization;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/**
 * VisionCorrection: trust weighting (gain q / (q + r / trust)), stale results ignored, latency compensated through the
 * pose history, off by default, the odometry trust read from RobotConstants, and handed-over corrections applied in
 * full. Settings in most cases: odometry 1 in and 2 degrees, vision 2 in and 4 degrees, so
 * the gain is 1 / (1 + 4 / trust) for both position and heading.
 */
public class VisionCorrectionTest {
    private static final double EPS = 1e-9;

    private static VisionCorrection on() {
        return new VisionCorrection(true, 2.0, 4.0, 250.0, 1.0, 2.0);
    }

    /** Records a still robot at the origin every 10 ms from 0 to 100 ms. */
    private static double[] still(VisionCorrection c) {
        double[] pose = new double[3];
        for (int t = 0; t <= 100; t += 10) c.record(pose, t);
        return pose;
    }

    @Test
    public void fullTrustUsesTheConfiguredGain() {
        VisionCorrection c = on();
        double[] pose = still(c);
        c.addMeasurement(10, -5, 0.5, 90, 1.0);
        assertTrue(c.apply(pose, 100));
        // k = 1 / (1 + 4) = 0.2
        assertEquals(2.0, pose[0], EPS);
        assertEquals(-1.0, pose[1], EPS);
        assertEquals(0.1, pose[2], EPS);
        assertEquals(VisionCorrection.Result.APPLIED, c.lastResult());
        assertEquals(1, c.appliedCount());
    }

    @Test
    public void lowerTrustMovesThePoseLess() {
        VisionCorrection c = on();
        double[] pose = still(c);
        c.addMeasurement(9, 0, Double.NaN, 90, 0.5);
        assertTrue(c.apply(pose, 100));
        // trust 0.5 doubles the vision variance: k = 1 / (1 + 8) = 1/9
        assertEquals(1.0, pose[0], EPS);
        assertEquals(0.0, pose[2], EPS); // no heading given: heading untouched
        assertEquals(1.0 / 9, VisionCorrection.gain(1, 2, 0.5), EPS);
        assertEquals(0.2, VisionCorrection.gain(1, 2, 1), EPS);
        assertEquals(0.2, VisionCorrection.gain(1, 2, 3), EPS); // trust above 1 counts as 1
        assertEquals(0.0, VisionCorrection.gain(1, 0, 1), EPS);
    }

    @Test
    public void zeroTrustIsIgnored() {
        VisionCorrection c = on();
        double[] pose = still(c);
        c.addMeasurement(10, 10, 0, 90, 0);
        assertFalse(c.apply(pose, 100));
        assertEquals(VisionCorrection.Result.UNTRUSTED, c.lastResult());
        c.addMeasurement(Double.NaN, 10, 0, 90, 1);
        assertFalse(c.apply(pose, 100));
        assertEquals(0.0, pose[0], 0);
        assertEquals(0.0, pose[1], 0);
    }

    @Test
    public void staleResultsAreIgnored() {
        VisionCorrection c = on();
        double[] pose = new double[3];
        for (int t = 0; t <= 1000; t += 10) c.record(pose, t);
        // 251 ms old with a 250 ms limit
        c.addMeasurement(10, 10, 0, 749, 1);
        assertFalse(c.apply(pose, 1000));
        assertEquals(VisionCorrection.Result.STALE, c.lastResult());
        assertEquals(0.0, pose[0], 0);
        // exactly at the limit is still used
        c.addMeasurement(10, 0, Double.NaN, 750, 1);
        assertTrue(c.apply(pose, 1000));
        assertEquals(2.0, pose[0], EPS);
    }

    @Test
    public void resultsOlderThanTheHistoryAreIgnored() {
        VisionCorrection c = on();
        double[] pose = new double[3];
        c.record(pose, 500);
        c.record(pose, 510);
        c.addMeasurement(10, 0, 0, 450, 1); // fresh enough, but before the history starts
        assertFalse(c.apply(pose, 510));
        assertEquals(VisionCorrection.Result.STALE, c.lastResult());
        // and after setPose clears the history, a result from before it is ignored too
        c.clearHistory();
        c.record(pose, 520);
        c.addMeasurement(10, 0, 0, 515, 1);
        assertFalse(c.apply(pose, 520));
        assertEquals(VisionCorrection.Result.STALE, c.lastResult());
    }

    @Test
    public void latencyIsCompensated() {
        // the robot drives +x at 1 in per 10 ms; the camera saw it at 50 ms (x = 5) exactly where odometry had it, so
        // the motion since then is not error
        VisionCorrection c = on();
        double[] pose = new double[3];
        for (int t = 0; t <= 100; t += 10) {
            pose[0] = t / 10.0;
            c.record(pose, t);
        }
        c.addMeasurement(5, 0, 0, 50, 1);
        assertTrue(c.apply(pose, 100));
        assertEquals(10.0, pose[0], EPS);
        // between two entries the past pose is interpolated: at 55 ms odometry had 5.5, vision says 7.5
        c.addMeasurement(7.5, 0, Double.NaN, 55, 1);
        assertTrue(c.apply(pose, 100));
        assertEquals(10.4, pose[0], EPS);
    }

    @Test
    public void historyMovesWithTheCorrection() {
        // the same result twice: the second is measured against the corrected history, so it moves the pose by
        // k * (1 - k) * error, not k * error again
        VisionCorrection c = on();
        double[] pose = still(c);
        c.addMeasurement(10, 0, Double.NaN, 90, 1);
        assertTrue(c.apply(pose, 100));
        c.addMeasurement(10, 0, Double.NaN, 90, 1);
        assertTrue(c.apply(pose, 100));
        assertEquals(2.0 + 0.2 * 8.0, pose[0], EPS);
    }

    @Test
    public void headingErrorTakesTheShortWayAround() {
        VisionCorrection c = on();
        double[] pose = {0, 0, Math.PI - 0.1};
        for (int t = 0; t <= 100; t += 10) c.record(pose, t);
        c.addMeasurement(0, 0, -Math.PI + 0.1, 100, 1); // 0.2 rad counterclockwise, across the wrap
        assertTrue(c.apply(pose, 100));
        assertEquals(DeadWheelMath.wrap(Math.PI - 0.1 + 0.04), pose[2], EPS);
    }

    @Test
    public void itAddsUpHowFarItTurnedThePose() {
        VisionCorrection c = on();
        double[] pose = still(c);
        c.addCorrection(1, 2, 0.3);
        assertTrue(c.apply(pose, 100));
        c.addCorrection(0, 0, -0.1);
        assertTrue(c.apply(pose, 110));
        assertEquals(0.2, c.turnedRad(), EPS);
        c.addCorrection(0, 0, 1);
        c.clearHistory(); // the pose was set: this correction is never applied
        assertFalse(c.apply(pose, 120));
        assertEquals(0.2, c.turnedRad(), EPS);
    }

    @Test
    public void onlyTheNewestResultIsKept() {
        VisionCorrection c = on();
        double[] pose = still(c);
        c.addMeasurement(100, 0, Double.NaN, 90, 1);
        c.addMeasurement(10, 0, Double.NaN, 95, 1);
        assertTrue(c.apply(pose, 100));
        assertEquals(2.0, pose[0], EPS);
        assertFalse(c.apply(pose, 100)); // nothing pending
        assertEquals(VisionCorrection.Result.NONE, c.lastResult());
    }

    @Test
    public void aFutureTimestampCountsAsNow() {
        VisionCorrection c = on();
        double[] pose = still(c);
        c.addMeasurement(10, 0, Double.NaN, 130, 1);
        assertTrue(c.apply(pose, 100));
        assertEquals(2.0, pose[0], EPS);
    }

    @Test
    public void offDoesNothing() {
        VisionCorrection c = new VisionCorrection(false, 2.0, 4.0, 250.0, 1.0, 2.0);
        double[] pose = still(c);
        c.addMeasurement(10, 10, 1, 90, 1);
        assertFalse(c.apply(pose, 100));
        assertEquals(VisionCorrection.Result.OFF, c.lastResult());
        assertEquals(0.0, pose[0], 0);
    }

    @Test
    public void followsTheConstantsWhenFusionIsOff() {
        boolean was = RobotConstants.Vision.FUSION_ENABLED;
        try {
            RobotConstants.Vision.FUSION_ENABLED = false;
            VisionCorrection c = new VisionCorrection();
            assertFalse(c.enabled());
            double[] pose = still(c);
            c.addMeasurement(10, 10, 1, 90, 1);
            assertFalse(c.apply(pose, 100));
            assertEquals(0.0, pose[0], 0);
        } finally {
            RobotConstants.Vision.FUSION_ENABLED = was;
        }
    }

    @Test
    public void followsTheConstantsWhenFusionIsTurnedOn() {
        boolean was = RobotConstants.Vision.FUSION_ENABLED;
        try {
            RobotConstants.Vision.FUSION_ENABLED = true;
            VisionCorrection c = new VisionCorrection();
            assertTrue(c.enabled());
            double[] pose = still(c);
            c.addMeasurement(10, 0, Double.NaN, 90, 1);
            assertTrue(c.apply(pose, 100));
            double k = VisionCorrection.gain(RobotConstants.Vision.FUSION_ODOMETRY_XY_STD_DEV_IN,
                    RobotConstants.Vision.FUSION_XY_STD_DEV_IN, 1);
            assertEquals(10 * k, pose[0], EPS);
        } finally {
            RobotConstants.Vision.FUSION_ENABLED = was;
        }
    }

    @Test
    public void readsTheOdometryTrustFromTheConstants() {
        boolean was = RobotConstants.Vision.FUSION_ENABLED;
        double xy = RobotConstants.Vision.FUSION_ODOMETRY_XY_STD_DEV_IN;
        double hd = RobotConstants.Vision.FUSION_ODOMETRY_HEADING_STD_DEV_DEG;
        double vxy = RobotConstants.Vision.FUSION_XY_STD_DEV_IN;
        double vhd = RobotConstants.Vision.FUSION_HEADING_STD_DEV_DEG;
        try {
            RobotConstants.Vision.FUSION_ENABLED = true;
            RobotConstants.Vision.FUSION_XY_STD_DEV_IN = 2.0;
            RobotConstants.Vision.FUSION_HEADING_STD_DEV_DEG = 4.0;
            // odometry trust 2 in and 4 deg: q = r, so the gain is 1/2 for position and heading
            RobotConstants.Vision.FUSION_ODOMETRY_XY_STD_DEV_IN = 2.0;
            RobotConstants.Vision.FUSION_ODOMETRY_HEADING_STD_DEV_DEG = 4.0;
            VisionCorrection c = new VisionCorrection();
            double[] pose = still(c);
            c.addMeasurement(10, -4, 0.4, 90, 1);
            assertTrue(c.apply(pose, 100));
            assertEquals(5.0, pose[0], EPS);
            assertEquals(-2.0, pose[1], EPS);
            assertEquals(0.2, pose[2], EPS);
            // a change takes effect at the next update: odometry 1 in against vision 2 in gives 1/5
            RobotConstants.Vision.FUSION_ODOMETRY_XY_STD_DEV_IN = 1.0;
            c.addMeasurement(15, -2, Double.NaN, 100, 1);
            assertTrue(c.apply(pose, 100));
            assertEquals(5.0 + 0.2 * 10, pose[0], EPS);
        } finally {
            RobotConstants.Vision.FUSION_ENABLED = was;
            RobotConstants.Vision.FUSION_ODOMETRY_XY_STD_DEV_IN = xy;
            RobotConstants.Vision.FUSION_ODOMETRY_HEADING_STD_DEV_DEG = hd;
            RobotConstants.Vision.FUSION_XY_STD_DEV_IN = vxy;
            RobotConstants.Vision.FUSION_HEADING_STD_DEV_DEG = vhd;
        }
    }

    @Test
    public void aHandedOverCorrectionIsAppliedInFull() {
        VisionCorrection c = on();
        double[] pose = still(c);
        c.addCorrection(1.5, -0.5, 0.1);
        c.addCorrection(0.5, 0, 0); // two before an update add up
        assertTrue(c.apply(pose, 100));
        assertEquals(2.0, pose[0], EPS);
        assertEquals(-0.5, pose[1], EPS);
        assertEquals(0.1, pose[2], EPS);
        assertEquals(VisionCorrection.Result.APPLIED, c.lastResult());
        assertEquals(1, c.appliedCount());
        assertFalse("applied once", c.apply(pose, 110));
        assertEquals(2.0, pose[0], EPS);
        // the history moved with it: a result at the old pose's time is measured against the corrected path
        c.addMeasurement(2.0, -0.5, Double.NaN, 90, 1);
        assertTrue(c.apply(pose, 100));
        assertEquals("no error left, so no move", 2.0, pose[0], EPS);
        assertEquals(-0.5, pose[1], EPS);
    }

    @Test
    public void aWrittenBackPoseReplacesWhatWaitsAndKeepsTheMotionSince() {
        VisionCorrection c = on();
        double[] pose = still(c);
        pose[0] = 10;
        pose[2] = 3.1;
        c.addCorrection(5, 5, 0.5);
        c.writeBack(pose, 12, 1, 3.0);
        c.writeBack(pose, 13, 2, -3.1); // the newest one counts, and the heading goes the short way
        c.writeBack(pose, Double.NaN, 0, 0); // not a number: ignored
        pose[0] += 0.5; // the robot moved before the next update
        assertTrue(c.apply(pose, 100));
        assertEquals(13.5, pose[0], EPS);
        assertEquals(2.0, pose[1], EPS);
        assertEquals(-3.1, pose[2], EPS);
        assertEquals(2 * Math.PI - 6.2, c.turnedRad(), EPS);
        assertFalse("applied once", c.apply(pose, 110));
    }

    @Test
    public void aHandedOverCorrectionNeedsFusionOnAndAFreshPose() {
        VisionCorrection off = new VisionCorrection(false, 2.0, 4.0, 250.0, 1.0, 2.0);
        double[] pose = still(off);
        off.addCorrection(3, 3, 0.3);
        assertFalse(off.apply(pose, 100));
        assertEquals(VisionCorrection.Result.OFF, off.lastResult());
        assertEquals(0.0, pose[0], 0);

        VisionCorrection c = on();
        pose = still(c);
        c.addCorrection(3, 3, 0.3);
        c.clearHistory(); // setPose: the correction was for the old pose
        assertFalse(c.apply(pose, 100));
        assertEquals(0.0, pose[0], 0);
        c.addCorrection(Double.NaN, 1, 0); // not a number: ignored
        assertFalse(c.apply(pose, 100));
        assertEquals(0.0, pose[1], 0);
    }
}
