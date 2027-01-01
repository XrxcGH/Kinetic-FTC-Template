// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.util;

import com.kinetic.auto.KineticFrames;
import com.kinetic.auto.KineticProject;

import org.firstinspires.ftc.teamcode.RobotConstants.Alliance;
import org.junit.Test;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

/** AllianceFlip against hand-worked poses and against the Kinetic library's KineticFrames, in both frames. */
public class AllianceFlipTest {
    private static final double EPS = 1e-9;
    private static final String[] FLIPS = {"none", "mirrorX", "mirrorY", "rotate180"};
    private static final String[] FRAMES = {"pedro", "ftc"};
    private static final double[][] POSES = {
            {10, 20, 30}, {0, 0, 0}, {72, 72, 90}, {130.5, 4.25, -135}, {-50, 33, 180}, {141.348, 0, -90.5}};

    @Test
    public void handPosesInPedro() {
        double s = 144;
        assertArrayEquals(new double[]{134, 20, 150},
                new AllianceFlip("mirrorX", "pedro", s, Alliance.RED).pose(new double[]{10, 20, 30}), EPS);
        assertArrayEquals(new double[]{10, 124, -30},
                new AllianceFlip("mirrorY", "pedro", s, Alliance.RED).pose(new double[]{10, 20, 30}), EPS);
        assertArrayEquals(new double[]{134, 124, -150},
                new AllianceFlip("rotate180", "pedro", s, Alliance.RED).pose(new double[]{10, 20, 30}), EPS);
        assertArrayEquals(new double[]{10, 20, 30},
                new AllianceFlip("none", "pedro", s, Alliance.RED).pose(new double[]{10, 20, 30}), EPS);
    }

    @Test
    public void handPosesInFtc() {
        double s = 144;
        // ftc (10, 20, 30) is pedro (92, 62, -60)
        assertArrayEquals(new double[]{-10, -20, -150},
                new AllianceFlip("rotate180", "ftc", s, Alliance.RED).pose(new double[]{10, 20, 30}), EPS);
        // mirrorX in pedro (x' = S - x) is a mirror of ftc y: (10, -20), heading 30 -> -30
        assertArrayEquals(new double[]{10, -20, -30},
                new AllianceFlip("mirrorX", "ftc", s, Alliance.RED).pose(new double[]{10, 20, 30}), EPS);
        // mirrorY in pedro (y' = S - y) is a mirror of ftc x: (-10, 20), heading 30 -> 150
        assertArrayEquals(new double[]{-10, 20, 150},
                new AllianceFlip("mirrorY", "ftc", s, Alliance.RED).pose(new double[]{10, 20, 30}), EPS);
    }

    @Test
    public void matchesKineticFramesEverywhere() {
        double[] sizes = {144, KineticProject.DEFAULT_FIELD_SIZE_IN};
        double[] out = new double[3];
        for (String flip : FLIPS) {
            for (String frame : FRAMES) {
                for (double s : sizes) {
                    AllianceFlip f = new AllianceFlip(flip, frame, s, Alliance.RED);
                    for (double[] p : POSES) {
                        String where = flip + " " + frame + " " + s + " (" + p[0] + ", " + p[1] + ", " + p[2] + ")";
                        double[] want = KineticFrames.flipPose(flip, frame, s, p);
                        assertPose(where, want, f.pose(p));
                        f.poseInto(p[0], p[1], p[2], out);
                        assertPose(where + " into", want, out);
                        assertEquals(where, want[2], f.headingDeg(p[2]), EPS);
                        double rad = f.headingRad(Math.toRadians(p[2]));
                        assertEquals(where + " rad", 0,
                                Units.wrapRadians(rad - Math.toRadians(want[2])), EPS);
                        assertTrue(where + " rad range", rad > -Math.PI - EPS && rad <= Math.PI + EPS);
                    }
                }
            }
        }
    }

    @Test
    public void flippingTwiceReturnsThePose() {
        for (String flip : FLIPS) {
            for (String frame : FRAMES) {
                AllianceFlip f = new AllianceFlip(flip, frame, 144, Alliance.RED);
                for (double[] p : POSES) {
                    double[] back = f.pose(f.pose(p));
                    assertEquals(flip + frame, p[0], back[0], EPS);
                    assertEquals(flip + frame, p[1], back[1], EPS);
                    assertEquals(flip + frame, 0, Units.wrapDegrees(back[2] - p[2]), EPS);
                }
            }
        }
    }

    @Test
    public void flipsOnlyForTheOtherAlliance() {
        AllianceFlip red = new AllianceFlip("mirrorX", "pedro", 144, Alliance.RED);
        assertFalse(red.flipsFor(Alliance.RED));
        assertTrue(red.flipsFor(Alliance.BLUE));
        assertFalse(red.flipsFor(null));
        double[] p = {10, 20, 30};
        assertArrayEquals(p, red.poseFor(Alliance.RED, p), EPS);
        assertArrayEquals(new double[]{134, 20, 150}, red.poseFor(Alliance.BLUE, p), EPS);
        assertEquals(30, red.headingDegFor(Alliance.RED, 30), EPS);
        assertEquals(150, red.headingDegFor(Alliance.BLUE, 30), EPS);
        assertEquals(Math.toRadians(150), red.headingRadFor(Alliance.BLUE, Math.toRadians(30)), EPS);
        assertEquals(0.5, red.headingRadFor(Alliance.RED, 0.5), EPS);

        AllianceFlip blue = new AllianceFlip("rotate180", "pedro", 144, Alliance.BLUE);
        assertTrue(blue.flipsFor(Alliance.RED));
        assertFalse(blue.flipsFor(Alliance.BLUE));

        AllianceFlip none = new AllianceFlip("none", "pedro", 144, Alliance.RED);
        assertFalse(none.flipsFor(Alliance.BLUE));
        assertArrayEquals(p, none.poseFor(Alliance.BLUE, p), EPS);
    }

    @Test
    public void followsTheProject() {
        KineticProject d = KineticProject.defaults();
        for (String flip : FLIPS) {
            KineticProject p = d.withAllianceFlip(flip);
            AllianceFlip f = AllianceFlip.fromProject(p);
            assertEquals(flip, f.flip());
            assertEquals(p.frame, f.frame());
            assertEquals(p.fieldSizeIn, f.fieldSizeIn(), 0);
            assertEquals(Alliance.RED, f.drawnFor());
            assertEquals(KineticFrames.isMirror(flip), f.isMirror());
            for (Alliance a : Alliance.values()) {
                assertEquals(flip + " " + a, p.flipsFor(AllianceFlip.projectName(a)), f.flipsFor(a));
            }
        }
        assertEquals("red", AllianceFlip.projectName(Alliance.RED));
        assertEquals("blue", AllianceFlip.projectName(Alliance.BLUE));
    }

    @Test
    public void unknownFlipsAndFramesFallBack() {
        AllianceFlip f = new AllianceFlip("sideways", "FTC-ish", 144, null);
        assertEquals("none", f.flip());
        assertEquals("pedro", f.frame());
        assertSame(Alliance.RED, f.drawnFor());
        assertFalse(f.flipsFor(Alliance.BLUE));
        assertEquals(1.25, f.headingRad(1.25), 0);
        double[] bad = {0, -1, Double.NaN, Double.POSITIVE_INFINITY};
        for (double s : bad) {
            try {
                new AllianceFlip("mirrorX", "pedro", s, Alliance.RED);
                fail("accepted field size " + s);
            } catch (IllegalArgumentException expected) {
                // refused
            }
        }
    }

    private static void assertPose(String where, double[] want, double[] got) {
        assertEquals(where + " x", want[0], got[0], EPS);
        assertEquals(where + " y", want[1], got[1], EPS);
        assertEquals(where + " heading", want[2], got[2], EPS);
    }
}
