// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.localization;

import org.junit.Test;

import java.util.Random;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

/** PodWatch: which pods are broken, and every normal motion that must not look like one. */
public class PodWatchTest {
    private static final double DT = 0.02;
    private final PodWatch watch = new PodWatch(new String[]{"x pod", "y pod", "gyro"}, new String[]{"X", "Y", "G"},
            new boolean[]{false, false, true});
    private final Random random = new Random(1);
    /** The share of its speed that each pod and the gyro measures: 1 is right. */
    private double x = 1, y = 1, gyro = 1;
    private double noiseIn;

    /** Runs loops with this motion (inches and radians per second); returns the first problem. */
    private String run(double seconds, double forward, double left, double turn, boolean encoders) {
        double[] m = {forward, left, turn};
        for (double t = 0; t < seconds; t += DT) {
            watch.driveMotion(m, encoders ? m : null);
            watch.step(DT);
            watch.pod(0, watch.forward(), x * watch.forward() * DT + noise());
            watch.pod(1, watch.left(), y * watch.left() * DT + noise());
            watch.pod(2, watch.turn() * 7, gyro * watch.turn() * 7 * DT + noise());
            String wrong = watch.check();
            if (wrong != null) return wrong;
        }
        return null;
    }

    private double noise() {
        return noiseIn * (random.nextDouble() - 0.5);
    }

    @Test
    public void healthyPodsAreNeverBlamed() {
        noiseIn = 0.02;
        for (int i = 0; i < 300; i++) {
            assertNull(run(0.5, 60 * (random.nextDouble() - 0.5), 60 * (random.nextDouble() - 0.5),
                    8 * (random.nextDouble() - 0.5), i % 2 == 0));
        }
    }

    @Test
    public void aPodIsNotBlamedForAMotionAlongTheOther() {
        y = 0;
        assertNull("straight ahead", run(20, 60, 0, 0, false));
        assertNull("a small push sideways", run(20, 60, 7, 0, false));
        x = 0;
        assertNull("turning in place", run(20, 0, 0, 5, false));
        assertNull("standing still", run(20, 0, 0, 0, true));
    }

    @Test
    public void aSlowOrSlippingRobotIsNotBlamed() {
        x = y = gyro = 0.2;
        assertNull(run(20, 40, 30, 3, false));
    }

    /** Too slow or too short to stop an auto for: a line in the log at its end. */
    @Test
    public void aSlowOrShortMotionWithADeadPodGivesAWarning() {
        assertNull(run(4, 5, 0, 0, false));
        assertNull("a healthy robot", watch.warning());
        x = 0;
        assertNull(run(1.5, 5, 0, 0, false));
        assertNotNull(watch.warning());
        assertTrue(watch.warning(), watch.warning().startsWith("x pod did not count at the end"));
        x = 1;
        run(1, 5, 0, 0, false);
        assertNull("it counts again", watch.warning());
        x = 0;
        assertNull(run(0.5, 20, 0, 0, true));
        assertNotNull(watch.warning());
        watch.restart();
        assertNull("the pose was set", watch.warning());
        assertNull(run(0.4, 5, 0, 0, false));
        assertNull("2 in says nothing", watch.warning());
    }

    @Test
    public void aDeadPodIsNamed() {
        x = 0;
        String wrong = run(5, 40, 40, 0, false);
        assertNotNull(wrong);
        assertTrue(wrong, wrong.startsWith("x pod does not count although the robot drives"));
        assertFalse("the gyro still works", watch.headingBroken());
    }

    @Test
    public void aDeadGyroIsNamedAndTheHeadingIsWrong() {
        gyro = 0;
        String wrong = run(5, 20, 0, 4, false);
        assertNotNull(wrong);
        assertTrue(wrong, wrong.startsWith("gyro does not count"));
        assertTrue(watch.headingBroken());
    }

    /** A gyro that flickers in the last digits must not hide a pod that stands still. */
    @Test
    public void noiseDoesNotHideAPoseThatStandsStill() {
        noiseIn = 0.01;
        x = y = gyro = 0;
        assertNull("10 in of wheel travel", run(10.0 / 40, 40, 0, 0, true));
        assertNotNull(run(1, 40, 0, 0, true));
    }

    @Test
    public void aReversedPodIsNamedButARobotThatIsPushedBackIsNot() {
        x = -1;
        assertEquals("x pod counts the wrong way; check X and the drive motor directions", run(5, 40, 0, 0, false));
        watch.restart();
        x = 1;
        assertNull(run(1, 40, 0, 0, false));
        x = -1;
        assertNull("it counted right before", run(5, 40, 0, 0, false));
    }

    @Test
    public void whileADriverDrivesNothingIsWatched() {
        x = y = gyro = 0;
        run(0.2, 40, 0, 0, false);
        watch.driveMotion(null, null);
        for (int i = 0; i < 1000; i++) {
            watch.step(DT);
            watch.pod(0, 60, 0);
            assertNull(watch.check());
        }
    }

    /** A pod near the center may count a little either way in a turn, so a turn alone never judges it. */
    @Test
    public void aTurnThatWorksAgainstTheStraightMotionIsNotJudged() {
        assertEquals(20, PodWatch.whileTurning(20, 5), 0);
        assertEquals(20, PodWatch.whileTurning(20, -8), 0);
        assertEquals(0, PodWatch.whileTurning(20, -15), 0);
        assertEquals(0, PodWatch.whileTurning(20, -40), 0);
        assertEquals(0, PodWatch.whileTurning(0, 30), 0);
    }
}
