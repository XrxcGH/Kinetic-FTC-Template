// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import org.junit.After;
import org.junit.Test;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/** The Auto-to-TeleOp pose hand-off: taken once, only when fresh, and never a pose that is not a number. */
public class PoseHandoffTest {
    private static final double EPS = 1e-9;

    @After
    public void tearDown() {
        PoseHandoff.clear();
    }

    @Test
    public void aFreshPoseStaysUntilTeleOpStarts() {
        PoseHandoff.save(12, -30, 1.5, 100);
        double[] out = new double[3];
        assertTrue(PoseHandoff.take(100 + PoseHandoff.MAX_AGE_S, out));
        assertArrayEquals(new double[]{12, -30, 1.5}, out, EPS);
        assertTrue("INIT was pressed again", PoseHandoff.take(101, new double[3]));
        PoseHandoff.moved(5, 6, 0.5); // in the first INIT
        assertTrue(PoseHandoff.take(100 + PoseHandoff.MAX_AGE_S, out));
        assertEquals(5, out[0], 0);
        assertEquals(0.5, out[2], 0);
        PoseHandoff.clear(); // START
        PoseHandoff.moved(5, 6, 0.5);
        assertFalse("a second TeleOp does not reuse it", PoseHandoff.take(101, out));
    }

    @Test
    public void aStalePoseIsDropped() {
        PoseHandoff.save(12, -30, 1.5, 100);
        double[] out = {7, 8, 9};
        assertFalse(PoseHandoff.take(100 + PoseHandoff.MAX_AGE_S + 0.1, out));
        assertArrayEquals("out is left alone", new double[]{7, 8, 9}, out, EPS);
        assertFalse("and forgotten", PoseHandoff.take(101, out));
    }

    @Test
    public void nothingSavedClearedOrNotANumberGivesNoPose() {
        double[] out = new double[3];
        assertFalse(PoseHandoff.take(100, out));
        PoseHandoff.save(1, 2, 3, 100);
        PoseHandoff.clear();
        assertFalse("an Auto stopped in INIT clears it", PoseHandoff.take(100, out));
        PoseHandoff.save(Double.NaN, 2, 3, 100);
        assertFalse(PoseHandoff.take(100, out));
        PoseHandoff.save(1, 2, 3, 100);
        assertFalse("a clock that went backward", PoseHandoff.take(99, out));
        PoseHandoff.save(1, 2, 3, 100);
        assertFalse("no room for the pose", PoseHandoff.take(100, new double[2]));
    }
}
