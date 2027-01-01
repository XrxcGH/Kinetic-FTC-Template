// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.util;

import com.kinetic.auto.KineticAutoMath;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

/** Units: known values, round trips, angle wrapping (matching the Kinetic library's), and wheel math. */
public class UnitsTest {
    private static final double EPS = 1e-9;

    @Test
    public void lengths() {
        assertEquals(0.0254, Units.inchesToMeters(1), EPS);
        assertEquals(1, Units.metersToInches(0.0254), EPS);
        assertEquals(39.37007874015748, Units.metersToInches(1), EPS);
        assertEquals(25.4, Units.inchesToMm(1), EPS);
        assertEquals(4.094, Units.mmToInches(104), 0.001);
        assertEquals(1500, Units.metersToMm(1.5), EPS);
        assertEquals(0.104, Units.mmToMeters(104), EPS);
        for (double v : new double[]{-12.5, 0, 3.75, 144}) {
            assertEquals(v, Units.metersToInches(Units.inchesToMeters(v)), EPS);
            assertEquals(v, Units.mmToInches(Units.inchesToMm(v)), EPS);
            assertEquals(v, Units.mmToMeters(Units.metersToMm(v)), EPS);
        }
    }

    @Test
    public void angles() {
        assertEquals(Math.PI, Units.degreesToRadians(180), EPS);
        assertEquals(90, Units.radiansToDegrees(Math.PI / 2), EPS);
        assertEquals(180, Units.wrapDegrees(180), EPS);
        assertEquals(180, Units.wrapDegrees(-180), EPS);
        assertEquals(-90, Units.wrapDegrees(270), EPS);
        assertEquals(0, Units.wrapDegrees(720), EPS);
        assertEquals(Math.PI, Units.wrapRadians(-Math.PI), EPS);
        assertEquals(-Math.PI / 2, Units.wrapRadians(3 * Math.PI / 2), EPS);
        for (double d = -1000; d <= 1000; d += 12.5) {
            assertEquals("wrap " + d, KineticAutoMath.wrapDeg(d), Units.wrapDegrees(d), EPS);
            double r = Units.wrapRadians(Math.toRadians(d));
            assertTrue("wrap rad range " + d, r > -Math.PI && r <= Math.PI);
            // at exactly ±180° rounding may pick either end of the range, which is the same angle
            double diff = Math.abs(Math.toRadians(KineticAutoMath.wrapDeg(d)) - r);
            assertTrue("wrap rad " + d, diff < 1e-9 || Math.abs(diff - 2 * Math.PI) < 1e-9);
        }
    }

    @Test
    public void rotationSpeeds() {
        assertEquals(2 * Math.PI, Units.rpmToRadiansPerSecond(60), EPS);
        assertEquals(60, Units.radiansPerSecondToRpm(2 * Math.PI), EPS);
        assertEquals(360, Units.rpmToDegreesPerSecond(60), EPS);
        assertEquals(60, Units.degreesPerSecondToRpm(360), EPS);
        // a 312 RPM motor with 537.7 ticks per revolution
        assertEquals(312 * 537.7 / 60, Units.rpmToTicksPerSecond(312, 537.7), EPS);
        assertEquals(312, Units.ticksPerSecondToRpm(Units.rpmToTicksPerSecond(312, 537.7), 537.7), EPS);
        assertEquals(6000, Units.ticksPerSecondToRpm(2800, 28), EPS);
    }

    @Test
    public void wheels() {
        double perTick = Units.inchesPerTick(4, 500, 1);
        assertEquals(Math.PI * 4 / 500, perTick, EPS);
        // the gear ratio is motor output turns per wheel turn: geared down 2:1, the wheel rolls half as far per tick
        assertEquals(perTick / 2, Units.inchesPerTick(4, 500, 2), EPS);
        assertEquals(perTick * 2, Units.inchesPerTick(4, 500, 0.5), EPS);
        assertEquals(500, Units.inchesPerSecondToTicksPerSecond(Math.PI * 4, 4, 500, 1), EPS);
        assertEquals(1000, Units.inchesPerSecondToTicksPerSecond(Math.PI * 4, 4, 500, 2), EPS);
    }
}
