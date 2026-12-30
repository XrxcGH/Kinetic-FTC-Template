// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.util;

import com.kinetic.auto.KineticClock;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.fail;

/** SlewRateLimiter on a fake clock: rise and fall limits, unlimited directions, reset, and bad input. */
public class SlewRateLimiterTest {
    private static final double EPS = 1e-9;

    /** A clock the test moves by hand, in seconds. */
    private static final class FakeClock implements KineticClock {
        double t;

        @Override
        public double nowS() {
            return t;
        }
    }

    @Test
    public void risesNoFasterThanTheRiseRate() {
        FakeClock clock = new FakeClock();
        SlewRateLimiter s = new SlewRateLimiter(2, 2, 0, clock);
        clock.t = 0.1;
        assertEquals(0.2, s.calculate(1), EPS);
        clock.t = 0.3;
        assertEquals(0.6, s.calculate(1), EPS);
        clock.t = 1.0;
        assertEquals(1.0, s.calculate(1), EPS);
        clock.t = 2.0;
        assertEquals(1.0, s.calculate(1), EPS);
    }

    @Test
    public void fallsAtItsOwnRate() {
        FakeClock clock = new FakeClock();
        SlewRateLimiter s = new SlewRateLimiter(1, 4, 1, clock);
        clock.t = 0.1;
        assertEquals(0.6, s.calculate(-1), EPS);
        clock.t = 0.2;
        assertEquals(0.2, s.calculate(-1), EPS);
        clock.t = 0.3;
        assertEquals(0.3, s.calculate(1), EPS);
        assertEquals(0.3, s.lastValue(), EPS);
    }

    @Test
    public void anInfiniteRateJumpsAndAZeroRateHolds() {
        FakeClock clock = new FakeClock();
        SlewRateLimiter s = new SlewRateLimiter(0, Double.POSITIVE_INFINITY, 0.5, clock);
        clock.t = 1;
        assertEquals(0.5, s.calculate(1), EPS);
        assertEquals(-1, s.calculate(-1), EPS);
    }

    @Test
    public void noTimeMeansNoChange() {
        FakeClock clock = new FakeClock();
        SlewRateLimiter s = new SlewRateLimiter(3, 3, 0, clock);
        assertEquals(0, s.calculate(1), EPS);
        clock.t = -1;
        assertEquals(0, s.calculate(1), EPS);
        clock.t = -0.5;
        assertEquals(1.5, s.calculate(5), EPS);
    }

    @Test
    public void resetJumpsAndRestartsTheTimer() {
        FakeClock clock = new FakeClock();
        SlewRateLimiter s = new SlewRateLimiter(1, 1, 0, clock);
        clock.t = 10;
        s.reset(0.8);
        assertEquals(0.8, s.lastValue(), EPS);
        clock.t = 10.1;
        assertEquals(0.9, s.calculate(5), EPS);
    }

    @Test
    public void nanInputHoldsTheValue() {
        FakeClock clock = new FakeClock();
        SlewRateLimiter s = new SlewRateLimiter(1, 1, 0.25, clock);
        clock.t = 1;
        assertEquals(0.25, s.calculate(Double.NaN), EPS);
        clock.t = 1.1;
        assertEquals(0.35, s.calculate(1), EPS);
    }

    @Test
    public void newRatesApplyOnTheNextCall() {
        FakeClock clock = new FakeClock();
        SlewRateLimiter s = new SlewRateLimiter(1, 1, 0, clock);
        s.setRate(10);
        assertEquals(10, s.riseRatePerS(), EPS);
        assertEquals(10, s.fallRatePerS(), EPS);
        clock.t = 0.05;
        assertEquals(0.5, s.calculate(1), EPS);
    }

    @Test
    public void refusesNegativeOrNanRates() {
        double[][] bad = {{-1, 1}, {1, -0.1}, {Double.NaN, 1}};
        for (double[] b : bad) {
            try {
                new SlewRateLimiter(b[0], b[1]);
                fail("accepted " + b[0] + ", " + b[1]);
            } catch (IllegalArgumentException expected) {
                // refused
            }
        }
    }
}
