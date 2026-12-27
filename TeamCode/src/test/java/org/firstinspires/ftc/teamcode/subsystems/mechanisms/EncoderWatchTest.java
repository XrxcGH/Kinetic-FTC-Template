package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

/** The rules of {@link EncoderWatch}, one at a time, with an encoder that stands still. */
public class EncoderWatchTest {
    private static final double LOOP = 0.02;
    private static final double TICKS = 100;
    private static final double RANGE = 185;
    private static final double KV = 0.02;

    /** An arm whose highest point is at 120 degrees. */
    private static final EncoderWatch.Weight ARM = p -> 0.9 * Math.cos(Math.toRadians(p - 30));
    private static final EncoderWatch.Weight LIFT = p -> 0.6;

    private final EncoderWatch watch = new EncoderWatch(TICKS, 0, RANGE, 200);
    private double now = 100;
    private double ticks;
    /** The way all pushes together should have moved it (degrees). */
    private double pushed;
    private boolean off;

    /** One loop at {@code at}, with a push of this many volts toward the goal; returns the volts without the weight's. */
    private double loop(double at, double goal, double volts, EncoderWatch.Weight weight) {
        now += LOOP;
        double here = weight.volts(at);
        double sent = watch.step(now, at * TICKS + ticks, at, goal, 2, here + volts * Math.signum(goal - at), 0, KV, weight);
        off |= Double.isNaN(sent);
        if (off) return 0;
        pushed += Math.abs(sent - here) / KV * LOOP;
        return sent - here;
    }

    /** Without power it would fall over its highest point, so it keeps what holds it, also after three failed tries. */
    @Test
    public void anArmNearItsHighestPointIsNotSwitchedOff() {
        for (int i = 0; i < 3000; i++) {
            if (i % 100 == 0) watch.ask();
            loop(105, 165, 4, ARM);
        }
        assertFalse(off);
        assertNotNull(watch.notice());
        watch.restart(false, true);
        for (int i = 0; i < 3000; i++) loop(20, 165, 4, ARM);
        assertTrue("far below, it is", off);
    }

    /** Before or after the highest point? Then no volts are right: each way, they could push it over. */
    @Test
    public void anArmThatMayBeOverItsHighestPointGetsNoVolts() {
        for (int i = 0; i < 20; i++) loop(114, 165, 4, ARM);
        assertNotNull(watch.notice());
        assertEquals(-ARM.volts(114), loop(114, 165, 4, ARM), 1e-9);
    }

    /** Past its highest point the arm gets the volts of the place where the pushes may have moved it. */
    @Test
    public void anArmPastItsHighestPointIsHeldWhereItMayBe() {
        for (int i = 0; i < 20; i++) loop(135, 175, 4, ARM);
        assertNotNull(watch.notice());
        double push = loop(135, 175, 4, ARM);
        assertTrue("it holds " + push, push < ARM.volts(137) - ARM.volts(135) && push > ARM.volts(155) - ARM.volts(135));
    }

    /** Goals that are farther and farther away, up and down, give new tries again and again: only up to the total limit. */
    @Test
    public void allPushesTogetherHaveALimit() {
        double way = 5;
        for (int i = 0; i < 12000 && !off; i++) {
            if (i % 100 == 0) way = Math.min(85, way * 1.12);
            loop(90, i / 100 % 2 == 0 ? 90 + way : 90 - way, 2.5, LIFT);
        }
        assertTrue("pushes for " + pushed + " degrees", pushed < (EncoderWatch.TOTAL_SHARE + 0.1) * RANGE);
        assertTrue("and it used them: " + pushed, pushed > EncoderWatch.TOTAL_SHARE * RANGE / 2);
    }

    /** A loose cable jumps by a whole turn of the motor whenever the motor pushes. Each jump pays for one loop at most. */
    @Test
    public void aLargeJumpPaysForOneLoopOnly() {
        double last = 0;
        for (int i = 0; i < 12000 && !off; i++) {
            if (i % 50 == 0) watch.ask();
            double push = loop(90, 170, 2.5, LIFT);
            if (push > 0 && last <= 0) ticks += 500;
            last = push;
        }
        assertTrue("pushes for " + pushed + " degrees", pushed < (EncoderWatch.TOTAL_SHARE + 0.1) * RANGE);
    }

    /** A few false ticks now and then pay for no more than the push of their own loop: 3 ticks here, not 5. */
    @Test
    public void aFewFalseTicksDoNotHideADeadEncoder() {
        EncoderWatch turret = new EncoderWatch(3, 0, RANGE, 200);
        for (int i = 0; i < 1000; i++) {
            if (i % 8 == 0) ticks += 5;
            turret.step(now += LOOP, ticks, 90, 170, 1.5, 1, 0, KV, p -> 0);
            if (turret.notice() != null) return;
        }
        throw new AssertionError("20 s without a word");
    }

    /** Another robot can turn a mechanism back against a weak push, so only a hard one shows a backward encoder. */
    @Test
    public void aWeakPushDoesNotShowABackwardEncoder() {
        for (double volts : new double[]{1.5, 3}) {
            watch.restart(false, false);
            for (int i = 0; i < 20; i++) {
                loop(90, 170, volts, LIFT);
                ticks -= 60;
            }
            assertEquals(volts + " V", volts > 2, off);
        }
    }

    /** It sinks slowly while it is held: one count in every fifth loop. Returns the least volts in the last 2 seconds. */
    private double sink(double at, double goal, double volts, int loops, EncoderWatch.Weight weight) {
        for (int i = 0; i < 100 && watch.notice() == null; i++) loop(at, goal, volts, weight);
        assertNotNull(watch.notice());
        double least = 99;
        for (int i = 0; i < loops; i++) {
            if (i % 5 == 0) ticks--;
            double push = loop(at, goal, volts, weight);
            if (i >= loops - 100) least = Math.min(least, push);
        }
        assertFalse(off);
        return least;
    }

    /** A lift that sinks gets more volts than kG says, step by step, but only up to a limit. */
    @Test
    public void aSinkingLiftGetsMoreVoltsUpToALimit() {
        double more = sink(90, 170, 4, 1000, LIFT);
        assertEquals(EncoderWatch.MAX_LOAD_VOLTS, more, 0.01);
    }

    /** An arm that got less volts than its weight, to be safe, sinks because of that. It is not heavier than kG says. */
    @Test
    public void anArmHeldWithLessVoltsLearnsNoWeight() {
        double more = sink(60, 170, 0.3, 400, ARM);
        assertTrue("it holds with " + more + " V more than the weight", more < 0);
    }

    /** With loops of 0.4 seconds, a push that is right for short loops would go far before anybody looks again. */
    @Test
    public void slowLoopsDoNotPushFarther() {
        double pushed = 0;
        double atPause = 0;
        for (int i = 0; i < 60; i++) {
            double sent = watch.step(now += 0.4, 0, 90, 170, 2, 1, 0, KV, p -> 0);
            pushed += sent / KV * 0.4;
            if (atPause == 0 && watch.notice() != null) atPause = pushed;
        }
        assertTrue("until it paused: " + atPause, atPause > 0 && atPause < 25);
        assertTrue("with the tries: " + pushed, pushed < 55);
    }
}
