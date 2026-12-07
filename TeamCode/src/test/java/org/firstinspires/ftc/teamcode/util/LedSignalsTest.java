package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.hardware.rev.RevBlinkinLedDriver;

import org.firstinspires.ftc.teamcode.util.LedSignals.Color;
import org.firstinspires.ftc.teamcode.util.LedSignals.Mode;
import org.firstinspires.ftc.teamcode.util.LedSignals.Requests;
import org.firstinspires.ftc.teamcode.util.LedSignals.Signal;
import org.junit.Test;

import java.util.HashSet;
import java.util.Set;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

/** LedSignals: valid colors and Blinkin names, distinct signals, blinking, and priority picking. */
public class LedSignalsTest {
    @Test
    public void colorsAreInRangeAndNameRealBlinkinPatterns() {
        for (Color c : Color.values()) {
            for (double v : new double[]{c.red, c.green, c.blue}) {
                assertTrue(c + " channel " + v, v >= 0 && v <= 1);
            }
            assertNotNull(c.name(), RevBlinkinLedDriver.BlinkinPattern.valueOf(c.blinkinPattern));
        }
        assertEquals("BLACK", Color.OFF.blinkinPattern);
    }

    @Test
    public void everySignalLooksDifferentAndAlertsBlink() {
        Set<String> looks = new HashSet<String>();
        for (Signal s : Signal.values()) {
            assertNotNull(s.color);
            assertNotNull(s.mode);
            if (s.mode == Mode.BLINK) {
                assertTrue(s + " blinks with a period", s.periodS > 0);
            } else {
                assertEquals(s + " is solid", 0, s.periodS, 0);
            }
            assertTrue(s + " looks like another signal", looks.add(s.color + "/" + s.mode + "/" + s.periodS));
        }
        for (Signal s : new Signal[]{Signal.INTAKING, Signal.AT_TARGET, Signal.ENDGAME, Signal.LOW_BATTERY,
                Signal.FAULT}) {
            assertEquals(s + " must blink (not color alone)", Mode.BLINK, s.mode);
        }
        assertTrue(Signal.FAULT.priority > Signal.LOW_BATTERY.priority);
        assertTrue(Signal.LOW_BATTERY.priority > Signal.READY.priority);
    }

    @Test
    public void blinkingIsLitForTheFirstHalfOfEachPeriod() {
        Signal s = Signal.LOW_BATTERY;
        assertEquals(1.0, s.periodS, 0);
        assertTrue(s.lit(0));
        assertTrue(s.lit(0.25));
        assertFalse(s.lit(0.5));
        assertFalse(s.lit(0.75));
        assertTrue(s.lit(1.0));
        assertTrue(s.lit(-0.75));
        assertFalse(s.lit(-0.25));
        assertSame(Color.ORANGE, s.colorAt(0.1));
        assertSame(Color.OFF, s.colorAt(0.6));
        assertTrue(Signal.READY.lit(0.6));
        assertFalse(Signal.OFF.lit(0));
        assertSame(Color.OFF, Signal.OFF.colorAt(0));
    }

    @Test
    public void topPicksTheHighestPriority() {
        Requests r = new Requests();
        assertSame(Signal.OFF, r.top());
        r.request(Signal.READY);
        r.request(Signal.FAULT);
        r.request(Signal.HAS_GAME_PIECE);
        r.request(null);
        assertSame(Signal.FAULT, r.top());
        assertTrue(r.isRequested(Signal.READY));
        assertFalse(r.isRequested(Signal.ENDGAME));
        assertFalse(r.isRequested(null));
        r.clear();
        assertSame(Signal.OFF, r.top());
        r.requestIf(false, Signal.ENDGAME);
        r.requestIf(true, Signal.INTAKING);
        assertSame(Signal.INTAKING, r.top());
    }

    @Test
    public void aTieGoesToTheEarlierRow() {
        assertEquals(Signal.ALLIANCE_RED.priority, Signal.ALLIANCE_BLUE.priority);
        Requests r = new Requests();
        r.request(Signal.ALLIANCE_BLUE);
        r.request(Signal.ALLIANCE_RED);
        assertSame(Signal.ALLIANCE_RED, r.top());
    }
}
