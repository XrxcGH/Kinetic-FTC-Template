// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.util;

import com.kinetic.auto.KineticClock;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

/** Debounce on a fake clock: rising, falling, and both, a zero time, gaps between calls, and reset. */
public class DebounceTest {
    /** A clock the test moves by hand, in seconds. */
    private static final class FakeClock implements KineticClock {
        double t;

        @Override
        public double nowS() {
            return t;
        }
    }

    @Test
    public void risingWaitsToTurnOnAndTurnsOffAtOnce() {
        FakeClock c = new FakeClock();
        Debounce d = new Debounce(0.1, Debounce.Type.RISING, false, c);
        assertFalse(d.calculate(true));
        c.t = 0.05;
        assertFalse(d.calculate(true));
        c.t = 0.1;
        assertTrue(d.calculate(true));
        assertTrue(d.get());
        c.t = 0.11;
        assertFalse(d.calculate(false));
        c.t = 0.12;
        assertFalse(d.calculate(true));
    }

    @Test
    public void risingIgnoresABlip() {
        FakeClock c = new FakeClock();
        Debounce d = new Debounce(0.25, Debounce.Type.RISING, false, c);
        assertFalse(d.calculate(true));
        c.t = 0.125;
        assertFalse(d.calculate(false));
        c.t = 0.25;
        assertFalse(d.calculate(true));
        c.t = 0.375;
        assertFalse(d.calculate(true));
        c.t = 0.5;
        assertTrue(d.calculate(true));
    }

    @Test
    public void fallingWaitsToTurnOffAndTurnsOnAtOnce() {
        FakeClock c = new FakeClock();
        Debounce d = new Debounce(0.2, Debounce.Type.FALLING, false, c);
        assertTrue("FALLING starts on", d.get());
        assertTrue(d.calculate(false));
        c.t = 0.19;
        assertTrue(d.calculate(false));
        c.t = 0.2;
        assertFalse(d.calculate(false));
        assertTrue(d.calculate(true));
    }

    @Test
    public void bothWaitsEitherWay() {
        FakeClock c = new FakeClock();
        Debounce d = new Debounce(0.25, Debounce.Type.BOTH, false, c);
        assertFalse(d.calculate(true));
        c.t = 0.25;
        assertTrue(d.calculate(true));
        c.t = 0.375;
        assertTrue(d.calculate(false));
        c.t = 0.5;
        assertTrue(d.calculate(true));
        c.t = 0.625;
        assertTrue(d.calculate(false));
        c.t = 0.75;
        assertTrue(d.calculate(false));
        c.t = 0.875;
        assertFalse(d.calculate(false));
    }

    @Test
    public void bothCanStartOn() {
        FakeClock c = new FakeClock();
        Debounce d = new Debounce(0.1, Debounce.Type.BOTH, true, c);
        assertTrue(d.get());
        assertTrue(d.calculate(false));
        c.t = 0.1;
        assertFalse(d.calculate(false));
    }

    @Test
    public void aGapBetweenCallsDoesNotAgeAChange() {
        FakeClock c = new FakeClock();
        Debounce d = new Debounce(0.25, Debounce.Type.RISING, false, c);
        c.t = 5;
        assertFalse("the first call that sees the change starts its timer", d.calculate(true));
        c.t = 5.25;
        assertTrue(d.calculate(true));
    }

    @Test
    public void zeroTimePassesEveryChange() {
        FakeClock c = new FakeClock();
        for (Debounce.Type type : Debounce.Type.values()) {
            Debounce d = new Debounce(0, type, false, c);
            assertTrue(type.name(), d.calculate(true));
            assertFalse(type.name(), d.calculate(false));
            assertTrue(type.name(), d.calculate(true));
        }
    }

    @Test
    public void resetSettlesAtOnce() {
        FakeClock c = new FakeClock();
        Debounce both = new Debounce(1, Debounce.Type.BOTH, false, c);
        both.reset(true);
        assertTrue(both.get());
        assertTrue(both.calculate(true));
        Debounce rising = new Debounce(1, Debounce.Type.RISING, false, c);
        rising.calculate(true);
        rising.reset(true);
        assertFalse("RISING always resets off", rising.get());
        c.t = 0.5;
        assertFalse("reset restarts the timer", rising.calculate(true));
        Debounce falling = new Debounce(1, Debounce.Type.FALLING, false, c);
        falling.reset(false);
        assertTrue("FALLING always resets on", falling.get());
    }

    @Test
    public void newTimeAppliesAndBadTimesAreRefused() {
        FakeClock c = new FakeClock();
        Debounce d = new Debounce(1, Debounce.Type.RISING, false, c);
        d.setTime(0.25);
        assertEquals(0.25, d.timeS(), 0);
        assertEquals(Debounce.Type.RISING, d.type());
        d.calculate(true);
        c.t = 0.25;
        assertTrue(d.calculate(true));
        double[] bad = {-0.1, Double.NaN, Double.POSITIVE_INFINITY};
        for (double b : bad) {
            try {
                d.setTime(b);
                fail("accepted " + b);
            } catch (IllegalArgumentException expected) {
                // refused
            }
        }
    }
}
