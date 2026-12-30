// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.util;

import com.kinetic.auto.KineticClock;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.RobotConstants.Button;
import org.junit.Test;

import java.lang.reflect.Method;
import java.util.Locale;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

/** GamepadEdges with a fake gamepad state and a fake clock: edges, held time, priming, reset, and allocation. */
public class GamepadEdgesTest {
    private static final double EPS = 1e-9;

    /** A clock the test moves by hand, in seconds. */
    private static final class FakeClock implements KineticClock {
        double t;

        @Override
        public double nowS() {
            return t;
        }
    }

    /** A gamepad whose buttons the test sets by hand; counts reads of NONE (there must be none). */
    private static final class FakePad implements GamepadEdges.Source {
        final boolean[] down = new boolean[Button.values().length];
        int noneReads;

        void set(Button b, boolean d) {
            down[b.ordinal()] = d;
        }

        @Override
        public boolean isDown(Button button) {
            if (button == Button.NONE) noneReads++;
            return down[button.ordinal()];
        }
    }

    @Test
    public void pressedAndReleasedLastOneUpdate() {
        FakePad pad = new FakePad();
        GamepadEdges e = new GamepadEdges(pad, new FakeClock());
        e.update();
        pad.set(Button.A, true);
        e.update();
        assertTrue(e.pressed(Button.A));
        assertTrue(e.held(Button.A));
        assertFalse(e.released(Button.A));
        assertTrue("queries in one loop agree", e.pressed(Button.A));
        e.update();
        assertFalse(e.pressed(Button.A));
        assertTrue(e.held(Button.A));
        pad.set(Button.A, false);
        e.update();
        assertTrue(e.released(Button.A));
        assertFalse(e.held(Button.A));
        e.update();
        assertFalse(e.released(Button.A));
        assertFalse(e.pressed(Button.B));
    }

    @Test
    public void aButtonDownAtTheFirstUpdateIsNotAPress() {
        FakePad pad = new FakePad();
        pad.set(Button.X, true);
        GamepadEdges e = new GamepadEdges(pad, new FakeClock());
        e.update();
        assertFalse(e.pressed(Button.X));
        assertTrue(e.held(Button.X));
        pad.set(Button.X, false);
        e.update();
        assertTrue(e.released(Button.X));
    }

    @Test
    public void aLongPressCountsOnceAndNotWhenHeldAtTheStart() {
        FakePad pad = new FakePad();
        FakeClock clock = new FakeClock();
        GamepadEdges e = new GamepadEdges(pad, clock);
        int count = 0;
        pad.set(Button.A, true); // down since before the OpMode started
        for (int i = 0; i < 100; i++) {
            clock.t += 0.02;
            e.update();
            if (e.longPressed(Button.A, 1)) count++;
        }
        assertEquals(0, count);
        pad.set(Button.A, false);
        e.update();
        pad.set(Button.A, true);
        for (int i = 0; i < 45; i++) {
            clock.t += 0.02;
            e.update();
            assertFalse(e.longPressed(Button.A, 1));
        }
        for (int i = 0; i < 100; i++) {
            clock.t += 0.02;
            e.update();
            if (e.longPressed(Button.A, 1)) count++;
        }
        assertEquals(1, count);
        assertFalse(e.longPressed(Button.NONE, 0));
    }

    @Test
    public void heldSecondsCountsFromThePress() {
        FakePad pad = new FakePad();
        FakeClock clock = new FakeClock();
        GamepadEdges e = new GamepadEdges(pad, clock);
        e.update();
        clock.t = 1.0;
        pad.set(Button.DPAD_UP, true);
        e.update();
        assertEquals(0, e.heldSeconds(Button.DPAD_UP), EPS);
        clock.t = 1.4;
        e.update();
        clock.t = 9;
        assertEquals("as of the last update", 0.4, e.heldSeconds(Button.DPAD_UP), EPS);
        assertFalse(e.heldFor(Button.DPAD_UP, 0.5));
        clock.t = 1.6;
        e.update();
        assertTrue(e.heldFor(Button.DPAD_UP, 0.5));
        pad.set(Button.DPAD_UP, false);
        e.update();
        assertEquals(0, e.heldSeconds(Button.DPAD_UP), EPS);
        assertFalse(e.heldFor(Button.DPAD_UP, 0));
    }

    @Test
    public void noneIsNeverDownOrRead() {
        FakePad pad = new FakePad();
        pad.set(Button.NONE, true);
        GamepadEdges e = new GamepadEdges(pad, new FakeClock());
        e.update();
        e.update();
        assertFalse(e.held(Button.NONE));
        assertFalse(e.pressed(Button.NONE));
        assertFalse(e.released(Button.NONE));
        assertFalse(e.held(null));
        assertEquals(0, e.heldSeconds(Button.NONE), EPS);
        assertEquals(0, pad.noneReads);
    }

    @Test
    public void resetPrimesAgain() {
        FakePad pad = new FakePad();
        GamepadEdges e = new GamepadEdges(pad, new FakeClock());
        e.update();
        pad.set(Button.START, true);
        e.reset();
        assertFalse(e.held(Button.START));
        e.update();
        assertFalse("the first update after reset only records", e.pressed(Button.START));
        assertTrue(e.held(Button.START));
    }

    @Test
    public void everyButtonHasItsOwnState() {
        FakePad pad = new FakePad();
        GamepadEdges e = new GamepadEdges(pad, new FakeClock());
        e.update();
        for (Button b : Button.values()) {
            if (b == Button.NONE) continue;
            pad.set(b, true);
            e.update();
            for (Button o : Button.values()) {
                assertEquals(b + " pressed, checking " + o, o == b, e.pressed(o));
            }
            pad.set(b, false);
            e.update();
            assertTrue(e.released(b));
        }
    }

    @Test
    public void readsTheSdkGamepadsFields() {
        Gamepad g = new Gamepad();
        g.a = true;
        g.dpad_left = true;
        g.left_stick_button = true;
        g.left_trigger = 0.6f;
        g.right_trigger = 0.4f;
        assertTrue(GamepadEdges.isDown(g, Button.A, 0.5));
        assertTrue(GamepadEdges.isDown(g, Button.DPAD_LEFT, 0.5));
        assertTrue(GamepadEdges.isDown(g, Button.LEFT_STICK_BUTTON, 0.5));
        assertTrue(GamepadEdges.isDown(g, Button.LEFT_TRIGGER, 0.5));
        assertFalse(GamepadEdges.isDown(g, Button.RIGHT_TRIGGER, 0.5));
        assertTrue(GamepadEdges.isDown(g, Button.RIGHT_TRIGGER, 0.3));
        assertFalse(GamepadEdges.isDown(g, Button.B, 0.5));
        assertFalse(GamepadEdges.isDown(g, Button.NONE, 0.5));
        assertFalse(GamepadEdges.isDown(g, null, 0.5));
        assertFalse(GamepadEdges.isDown(null, Button.A, 0.5));

        FakeClock clock = new FakeClock();
        GamepadEdges e = new GamepadEdges(GamepadEdges.gamepadSource(g), clock);
        ExampleConstants constants = new ExampleConstants().install();
        try {
            e.update();
            g.b = true;
            g.right_trigger = 0.9f;
            e.update();
        } finally {
            constants.restore();
        }
        assertTrue(e.pressed(Button.B));
        assertTrue("past RobotConstants.Controls.TRIGGER_THRESHOLD", e.pressed(Button.RIGHT_TRIGGER));
    }

    /** Each button reads its own SDK field (the field name is the button's name in lower case), and only that one. */
    @Test
    public void everyButtonReadsItsOwnField() throws Exception {
        for (Button b : Button.values()) {
            if (b == Button.NONE || b == Button.LEFT_TRIGGER || b == Button.RIGHT_TRIGGER) continue;
            Gamepad g = new Gamepad();
            Gamepad.class.getField(b.name().toLowerCase(Locale.US)).setBoolean(g, true);
            for (Button o : Button.values()) {
                assertEquals(b + " set, checking " + o, o == b, GamepadEdges.isDown(g, o, 0.5));
            }
        }
        Gamepad g = new Gamepad();
        g.left_trigger = 1f;
        for (Button o : Button.values()) {
            assertEquals("left trigger set, checking " + o, o == Button.LEFT_TRIGGER,
                    GamepadEdges.isDown(g, o, 0.5));
        }
    }

    /**
     * The JVM's per-thread allocation counter, read through reflection because Android's compile classpath has no
     * java.lang.management. The test is skipped where the counter is missing.
     */
    @Test
    public void updateAllocatesNothing() throws Exception {
        Object bean;
        Method allocated;
        try {
            bean = Class.forName("java.lang.management.ManagementFactory").getMethod("getThreadMXBean").invoke(null);
            Class<?> sun = Class.forName("com.sun.management.ThreadMXBean");
            assumeTrue(sun.isInstance(bean));
            assumeTrue((Boolean) sun.getMethod("isThreadAllocatedMemorySupported").invoke(bean));
            assumeTrue((Boolean) sun.getMethod("isThreadAllocatedMemoryEnabled").invoke(bean));
            allocated = sun.getMethod("getThreadAllocatedBytes", long.class);
        } catch (ClassNotFoundException missing) {
            assumeTrue(false);
            return;
        }
        long tid = Thread.currentThread().getId();
        FakePad pad = new FakePad();
        FakeClock clock = new FakeClock();
        GamepadEdges e = new GamepadEdges(pad, clock);
        boolean sink = false;
        for (int round = 0; round < 2; round++) {
            long before = (Long) allocated.invoke(bean, tid);
            for (int i = 0; i < 20000; i++) {
                pad.set(Button.Y, (i & 1) == 0);
                clock.t = i * 0.02;
                e.update();
                sink ^= e.pressed(Button.Y) | e.heldFor(Button.Y, 0.1);
            }
            long used = (Long) allocated.invoke(bean, tid) - before;
            // round 0 warms up; round 1 must allocate nothing beyond the counter reads themselves
            if (round == 1) assertTrue("20000 updates allocated " + used + " bytes (" + sink + ")", used < 4096);
        }
    }
}
