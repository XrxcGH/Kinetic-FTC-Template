// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.localization;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.fail;

/**
 * DeadWheelMath against hand-computed cases. Geometry: left parallel pod 6 in left of center, right parallel pod 6 in
 * right (y = -6), perpendicular pod 4 in behind (x = -4). A parallel pod at y rolls dx - y * dTheta; the perpendicular
 * pod at x rolls dy + x * dTheta.
 */
public class DeadWheelMathTest {
    private static final double LEFT_Y = 6;
    private static final double RIGHT_Y = -6;
    private static final double PERP_X = -4;
    private static final double EPS = 1e-9;

    private static double[] three(double l, double r, double p) {
        double[] out = new double[3];
        DeadWheelMath.threeWheelTwist(l, r, p, LEFT_Y, RIGHT_Y, PERP_X, out);
        return out;
    }

    private static void assertPose(double x, double y, double h, double[] pose) {
        assertEquals("x", x, pose[0], 1e-6);
        assertEquals("y", y, pose[1], 1e-6);
        assertEquals("heading", h, pose[2], 1e-6);
    }

    @Test
    public void straightForward() {
        // 10 in forward: both parallel pods roll 10, the perpendicular pod 0
        double[] t = three(10, 10, 0);
        assertPose(10, 0, 0, t);
        double[] pose = new double[3];
        DeadWheelMath.integrate(pose, t[0], t[1], t[2]);
        assertPose(10, 0, 0, pose);
    }

    @Test
    public void straightWhileFacingLeft() {
        // facing +y (90 degrees), 10 in forward moves the robot 10 in along the field's y
        double[] pose = {0, 0, Math.PI / 2};
        DeadWheelMath.integrate(pose, 10, 0, 0);
        assertPose(0, 10, Math.PI / 2, pose);
    }

    @Test
    public void strafeLeft() {
        // 5 in left: only the perpendicular pod rolls
        double[] t = three(0, 0, 5);
        assertPose(0, 5, 0, t);
        double[] pose = new double[3];
        DeadWheelMath.integrate(pose, t[0], t[1], t[2]);
        assertPose(0, 5, 0, pose);
    }

    @Test
    public void spinInPlace() {
        // a quarter turn counterclockwise about the center: the left pod rolls -6 * pi/2 = -3 pi, the right pod
        // +3 pi, and the perpendicular pod (4 in behind) -4 * pi/2 = -2 pi
        double[] t = three(-3 * Math.PI, 3 * Math.PI, -2 * Math.PI);
        assertPose(0, 0, Math.PI / 2, t);
        double[] pose = {12, -7, 0};
        DeadWheelMath.integrate(pose, t[0], t[1], t[2]);
        assertPose(12, -7, Math.PI / 2, pose);
    }

    @Test
    public void quarterCircleArc() {
        // a counterclockwise quarter circle of radius 20 in: the center travels 20 * pi/2 = 10 pi, the left pod
        // 10 pi - 3 pi = 7 pi, the right pod 13 pi, the perpendicular pod -2 pi; it ends at (20, 20) facing +y
        double[] t = three(7 * Math.PI, 13 * Math.PI, -2 * Math.PI);
        assertPose(10 * Math.PI, 0, Math.PI / 2, t);
        double[] pose = new double[3];
        DeadWheelMath.integrate(pose, t[0], t[1], t[2]);
        assertPose(20, 20, Math.PI / 2, pose);
    }

    @Test
    public void arcInTwoStepsMatchesOneStep() {
        // the arc model is exact, so two eighth circles end where one quarter circle does
        double[] pose = new double[3];
        double[] t = three(3.5 * Math.PI, 6.5 * Math.PI, -Math.PI);
        DeadWheelMath.integrate(pose, t[0], t[1], t[2]);
        // halfway: 45 degrees around the circle centered at (0, 20)
        assertPose(20 * Math.sin(Math.PI / 4), 20 - 20 * Math.cos(Math.PI / 4), Math.PI / 4, pose);
        DeadWheelMath.integrate(pose, t[0], t[1], t[2]);
        assertPose(20, 20, Math.PI / 2, pose);
    }

    @Test
    public void clockwiseArcFromAHeading() {
        // facing +y at (0, 0), a clockwise quarter circle of radius 10 (center at (10, 0)) ends at (10, 10) facing +x
        double[] pose = {0, 0, Math.PI / 2};
        DeadWheelMath.integrate(pose, 10 * Math.PI / 2, 0, -Math.PI / 2);
        assertPose(10, 10, 0, pose);
    }

    @Test
    public void twoWheelMatchesThreeWheel() {
        // the same quarter circle, the parallel pod at y = 6 and the heading change from the IMU
        double[] t = new double[3];
        DeadWheelMath.twoWheelTwist(7 * Math.PI, -2 * Math.PI, Math.PI / 2, LEFT_Y, PERP_X, t);
        assertPose(10 * Math.PI, 0, Math.PI / 2, t);
        double[] pose = new double[3];
        DeadWheelMath.integrate(pose, t[0], t[1], t[2]);
        assertPose(20, 20, Math.PI / 2, pose);
        // and a spin in place: the parallel pod rolls -3 pi, the perpendicular pod -2 pi
        DeadWheelMath.twoWheelTwist(-3 * Math.PI, -2 * Math.PI, Math.PI / 2, LEFT_Y, PERP_X, t);
        assertPose(0, 0, Math.PI / 2, t);
    }

    @Test
    public void tinyTurnUsesTheSeries() {
        // a turn below the series threshold still moves the robot almost straight
        double[] pose = new double[3];
        DeadWheelMath.integrate(pose, 10, 0, 1e-9);
        assertEquals(10, pose[0], EPS);
        assertEquals(5e-9, pose[1], 1e-12);
    }

    @Test
    public void velocityToField() {
        double[] v = new double[3];
        DeadWheelMath.toField(10, 0, 1, Math.PI / 2, v);
        assertPose(0, 10, 1, v);
        DeadWheelMath.toField(0, 5, 0, Math.PI, v);
        assertPose(0, -5, 0, v);
    }

    @Test
    public void headingWrapsAndTicksConvert() {
        assertEquals(-Math.PI / 2, DeadWheelMath.wrap(3 * Math.PI / 2), EPS);
        assertEquals(Math.PI / 2, DeadWheelMath.wrap(-3 * Math.PI / 2 - 2 * Math.PI), EPS);
        assertEquals(1.0, DeadWheelMath.wrap(1.0), 0);
        double[] pose = {0, 0, 3};
        DeadWheelMath.integrate(pose, 0, 0, 1);
        assertEquals(4 - 2 * Math.PI, pose[2], EPS);
        assertEquals(2.0, DeadWheelMath.inches(1010.6, 505.3), EPS);
        assertEquals(Double.NaN, DeadWheelMath.inches(100, 0), 0);
    }

    @Test
    public void parallelPodsAtTheSamePlaceAreRefused() {
        try {
            DeadWheelMath.threeWheelTwist(1, 1, 0, 3, 3, 0, new double[3]);
            fail("expected IllegalArgumentException");
        } catch (IllegalArgumentException e) {
            assertEquals(true, e.getMessage().contains("PAR_LEFT_Y_IN"));
        }
    }
}
