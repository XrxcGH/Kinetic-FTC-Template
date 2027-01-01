// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems;

import com.kinetic.core.KineticCore;
import com.kinetic.core.LogSink;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.util.LedSignals;
import org.firstinspires.ftc.teamcode.util.LedSignals.Signal;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

/**
 * Leds on a fake PWM light: each signal's color to its servo position, priorities, blinking, writes only on a change,
 * requests forgotten after each update, and a missing light (one log line, then nothing).
 */
public class LedsTest {
    private static final double EPS = 1e-9;

    /** A PWM output that remembers what it was sent. */
    static final class FakeLight implements Leds.Light {
        double position = Double.NaN;
        int writes;

        @Override
        public void setPosition(double p) {
            position = p;
            writes++;
        }
    }

    private final List<String> lines = new ArrayList<String>();
    private FakeLight light;
    private Leds leds;

    @Before
    public void setUp() {
        light = new FakeLight();
        leds = new Leds(light);
        lines.clear();
        KineticCore.get().setLogSink(new LogSink() {
            @Override
            public void log(String level, String src, String msg) {
                if (Leds.NAME.equals(src)) lines.add(level + ": " + msg);
            }
        });
    }

    @After
    public void tearDown() {
        KineticCore.get().setLogSink(null);
    }

    @Test
    public void aSolidSignalSendsItsColorsPosition() {
        leds.request(Signal.HAS_GAME_PIECE);
        leds.update(0);
        assertSame(Signal.HAS_GAME_PIECE, leds.shown());
        assertEquals(Leds.position(LedSignals.Color.GREEN), light.position, EPS);
        assertEquals(0.5, light.position, EPS);
        assertTrue(leds.enabled());
        assertEquals("OK", leds.status());
    }

    @Test
    public void everyColorHasItsOwnPositionAndOffIsZero() {
        LedSignals.Color[] colors = LedSignals.Color.values();
        for (int i = 0; i < colors.length; i++) {
            double p = Leds.position(colors[i]);
            assertTrue(colors[i] + " in range", p >= 0 && p <= 1);
            for (int j = 0; j < i; j++) {
                assertNotEquals(colors[i] + " differs from " + colors[j], Leds.position(colors[j]), p, EPS);
            }
        }
        assertEquals(0, Leds.position(LedSignals.Color.OFF), EPS);
        assertEquals(0, Leds.position(null), EPS);
    }

    @Test
    public void theHighestPriorityRequestWins() {
        leds.request(Signal.ALLIANCE_BLUE);
        leds.request(Signal.HAS_GAME_PIECE);
        leds.request(Signal.READY);
        leds.update(0);
        assertSame(Signal.HAS_GAME_PIECE, leds.shown());
        leds.request(Signal.ALLIANCE_BLUE);
        leds.requestIf(false, Signal.FAULT);
        leds.update(0);
        assertSame(Signal.ALLIANCE_BLUE, leds.shown());
        assertEquals(Leds.position(LedSignals.Color.BLUE), light.position, EPS);
    }

    @Test
    public void aBlinkingSignalTurnsOffAndOn() {
        double period = Signal.FAULT.periodS;
        leds.request(Signal.FAULT);
        leds.update(0);
        assertEquals("lit at the start of a period", Leds.position(LedSignals.Color.RED), light.position, EPS);
        leds.request(Signal.FAULT);
        leds.update(period * 0.75);
        assertEquals("dark in the second half", 0, light.position, EPS);
        leds.request(Signal.FAULT);
        leds.update(period * 1.25);
        assertEquals(Leds.position(LedSignals.Color.RED), light.position, EPS);
    }

    @Test
    public void requestsLastOneUpdateAndNothingRequestedIsOff() {
        leds.request(Signal.INTAKING);
        leds.update(0);
        assertSame(Signal.INTAKING, leds.shown());
        leds.update(0);
        assertSame("forgotten after the update", Signal.OFF, leds.shown());
        assertEquals(0, light.position, EPS);
    }

    @Test
    public void thePositionIsSentWhenItChangesAndOnceASecond() {
        for (int i = 0; i < 100; i++) {
            leds.request(Signal.READY);
            leds.update(i * 0.03);
        }
        assertEquals("a hub that lost power gets it again", 3, light.writes);
        assertEquals(Leds.position(LedSignals.Color.WHITE), leds.sentPosition(), EPS);
        leds.request(Signal.ALLIANCE_RED);
        leds.update(11);
        assertEquals(4, light.writes);
    }

    @Test
    public void aMissingLightLogsOneLineAndDoesNothing() {
        Leds off = Leds.create(new Leds.Finder() {
            @Override
            public Leds.Light find() {
                throw new IllegalArgumentException("Unable to find a hardware device with name \"led\"");
            }
        });
        assertFalse(off.enabled());
        assertEquals(1, lines.size());
        assertTrue(lines.get(0), lines.get(0).startsWith("warn: "));
        assertTrue(lines.get(0), lines.get(0).contains("\"" + RobotConstants.Hardware.LED + "\""));
        assertTrue(lines.get(0), lines.get(0).contains("RobotConstants.Hardware.LED"));
        assertEquals(off.status(), lines.get(0).substring("warn: ".length()));
        off.request(Signal.FAULT);
        off.update(0);
        assertSame("the signal is still chosen, for telemetry", Signal.FAULT, off.shown());
        assertTrue("nothing sent", Double.isNaN(off.sentPosition()));
        assertEquals("still one line", 1, lines.size());
    }

    @Test
    public void noneLogsNothing() {
        Leds none = Leds.none();
        assertFalse(none.enabled());
        none.update(0);
        assertEquals(0, lines.size());
    }
}
