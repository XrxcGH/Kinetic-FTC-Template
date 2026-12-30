// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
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
        for (int i = 0; i < 1000; i++) loop(90, 176, 4, LIFT);
        assertTrue("three tries without room for a push count too, so it is switched off", off);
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

    /** Pushes until the watch only holds it. Returns the volts above the weight that it holds with. */
    private double pause(double at, double goal, double volts, EncoderWatch.Weight weight) {
        for (int i = 0; i < 100 && watch.notice() == null; i++) loop(at, goal, volts, weight);
        assertNotNull(watch.notice());
        return loop(at, goal, volts, weight);
    }

    /** It sinks this fast (degrees per second) while it is held. Returns the volts above the weight that hold it then. */
    private double sink(double at, double goal, double volts, double speed, double seconds, EncoderWatch.Weight weight) {
        pause(at, goal, volts, weight);
        double from = ticks;
        for (int i = 1; i <= seconds / LOOP; i++) {
            ticks = from - Math.round(speed * TICKS * LOOP * i);
            loop(at, goal, volts, weight);
        }
        double push = pause(at, goal, volts, weight);
        assertFalse(off);
        return push;
    }

    /** A lift that sinks gets more volts the faster it sinks, but only up to a limit, and not forever. */
    @Test
    public void aSinkingLiftGetsMoreVoltsUpToALimit() {
        watch.restart(false, true);
        double slow = sink(90, 170, 2.9, 5, 0.3, LIFT);
        assertTrue("slowly: " + slow, slow > 0.1 && slow < 0.8);
        watch.restart(false, true);
        pause(90, 170, 2.9, LIFT);
        watch.noReading();
        ticks -= 3000; // it moved while the hub was silent, and that is no speed
        slow = sink(90, 170, 2.9, 5, 0.3, LIFT);
        assertTrue("slowly after a silence: " + slow, slow > 0.1 && slow < 0.8);
        watch.restart(false, true);
        assertEquals(2.5, sink(90, 170, 2.9, 60, 1, LIFT), 0.01);
        for (int i = 0; i < 6 / LOOP; i++) loop(90, 170, 2.9, LIFT);
        assertEquals("6 s later", 2.5, pause(90, 170, 2.9, LIFT), 0.01);
        for (int i = 0; i < 4 / LOOP; i++) loop(90, 170, 2.9, LIFT);
        assertEquals("10 s later", 0, pause(90, 170, 2.9, LIFT), 0.01);
    }

    /** Near its highest point an arm weighs little, but one that sinks there still gets more volts. */
    @Test
    public void anArmThatSinksNearItsHighestPointGetsMoreVolts() {
        watch.restart(false, true);
        double before = pause(92, 118, 2, ARM);
        watch.restart(false, true);
        double after = sink(92, 118, 2, 10, 0.3, ARM);
        assertTrue("before " + before + ", after " + after, after > before + 0.1);
    }

    /** A dead encoder whose count shakes or drifts looks alive in every rule but one: it reaches no new ground. */
    @Test
    public void aCountThatOnlyShakesDoesNotKeepThePush() {
        for (int loops = 0; loops < 3000 && !off; loops++) {
            ticks = loops % 5 * 50; // four loops up, then back
            loop(90, 170, 2, LIFT);
        }
        assertTrue("it pushed for " + pushed + " degrees", pushed > 0.3 * RANGE && pushed < 2 * RANGE);
        off = false;
        watch.restart(false, true);
        assertEquals("a rehome starts again", 2, loop(90, 170, 2, LIFT), 1e-9);
    }

    /** A dead encoder that drifts slowly the right way: each count is new ground, but far too little of it. */
    @Test
    public void aSlowDriftDoesNotKeepThePush() {
        for (int i = 0; i < 3000 && !off; i++) {
            ticks += 10; // a push of 2 volts should give 200
            loop(90, 170, 2, LIFT);
        }
        assertTrue("it pushed for " + pushed + " degrees", pushed > 0.3 * RANGE && pushed < 3 * RANGE);
    }

    /** A long healthy move saves nothing up: when the encoder fails after it, the push ends as early as without it. */
    @Test
    public void aHealthyMoveBeforeTheFaultBuysNoLongerPush() {
        for (int i = 0; i < 500; i++) {
            ticks += 200; // as far as a push of 2 volts moves it
            assertEquals(2, loop(90, 170, 2, LIFT), 1e-9);
        }
        pushed = 0;
        aSlowDriftDoesNotKeepThePush();
    }

    /** A stick turns a turret with a dead encoder to and fro. All pushes together stay below the way from the middle to a stop. */
    @Test
    public void allPushesOfAStickHaveASmallerLimit() {
        for (int i = 0; i < 12000; i++) {
            double volts = i % 50 < 10 ? 0 : i / 50 % 4 == 0 ? -4 : 4;
            double sent = watch.step(now += LOOP, 0, 0, Double.NaN, 2, volts, 0, KV, p -> 0);
            if (Double.isNaN(sent)) break;
            pushed += Math.abs(sent) / KV * LOOP;
        }
        assertTrue("pushes for " + pushed + " degrees", pushed < (EncoderWatch.STICK_SHARE + 0.1) * RANGE);
        assertTrue("and it used them: " + pushed, pushed > EncoderWatch.STICK_SHARE * RANGE / 2);
    }

    /** A count that drifts down while the lift is held looks like a lift that sinks. The tries that this gives have an end. */
    @Test
    public void aDriftWhileItIsHeldDoesNotKeepThePush() {
        for (double drift : new double[]{3, 10, 30}) { // ticks per loop
            watch.restart(false, true);
            for (int i = 0; i < 40 / LOOP; i++) {
                if (i == 20 / LOOP) pushed = 0;
                ticks -= drift;
                loop(90, 170, 2, LIFT);
            }
            assertEquals("drift " + drift + ": after 20 s it only holds the weight", 0, pushed, 1e-6);
        }
    }

    /** Lost readings now and then: a try goes on after one and still counts, so a dead encoder is switched off. */
    @Test
    public void lostReadingsDoNotGiveMoreTries() {
        for (int i = 0; i < 60 / LOOP && !off; i++) {
            if (i % 3 == 0) watch.noReading();
            else loop(90, 170, 4, LIFT);
        }
        assertTrue(off);
    }

    /**
     * One small step back is no braking: a count that only goes up and down buys no longer push than a dead encoder.
     */
    @Test
    public void aCountThatGoesUpAndDownIsPausedAsSoonAsADeadOne() {
        int[] loops = new int[2];
        for (int shakes = 0; shakes < 2; shakes++) {
            watch.restart(false, true);
            while (watch.notice() == null) {
                if (shakes == 1) ticks += loops[1] % 2 == 0 ? 5 : -5;
                loop(20, 170, 0.25, LIFT);
                assertTrue("it never pauses", ++loops[shakes] < 1000);
            }
        }
        assertTrue(loops[1] + " loops, dead " + loops[0], loops[1] <= 1.3 * loops[0]);
    }
    /** What the count did while the hub was silent is no motion, or two false ticks after it would start the push again. */
    @Test
    public void aJumpDuringASilenceIsNoMotion() {
        pause(90, 170, 4, LIFT);
        watch.noReading();
        ticks += 500;
        for (int i = 0; i < 3; i++) {
            ticks++;
            loop(90, 170, 4, LIFT);
        }
        assertNotNull(watch.notice());
    }

    /** The pushes may have moved it up unseen. A goal below leads away from there, so nothing slows that move. */
    @Test
    public void theWayBackIsFree() {
        for (int i = 0; i < 100; i++) loop(90, 170, 4, LIFT);
        assertNotNull(watch.notice());
        assertEquals(-4, loop(90, 10, 4, LIFT), 1e-9);
    }

    /** kI makes the push harder and harder, so it tries again: every 4 seconds, not later and later. */
    @Test
    public void aPushThatGrowsGetsATryEveryFewSeconds() {
        int triesSeen = 0;
        boolean before = true;
        for (int i = 0; i < 40 / LOOP; i++) {
            boolean pushes = Math.abs(loop(90, 170, 1 + i * LOOP / 21, LIFT)) > 0.01;
            if (pushes && !before) triesSeen++;
            before = pushes;
        }
        assertTrue(triesSeen + " tries", triesSeen >= 9 && triesSeen <= 13);
    }

    /** Until the encoder counted once, 0.3 volts are enough to switch it off. Less may be friction. */
    @Test
    public void aTinyPushOnTheStopDoesNotSwitchItOff() {
        for (double volts : new double[]{0.2, 0.5}) {
            watch.restart(true, true);
            for (int i = 0; i < 40 / LOOP; i++) loop(0, 20, volts, LIFT);
            assertEquals(volts + " V", volts > 0.3, off);
        }
    }

    /** Ten ticks with a clear push prove the direction. Fewer, or a weak push, may be something that moves it. */
    @Test
    public void theRightWayNeedsAFewTicksWithAClearPush() {
        double[][] cases = {{2, 5, 0}, {2, 30, 1}, {0.5, 30, 0}}; // volts, ticks, proven
        for (double[] c : cases) {
            watch.restart(false, false);
            for (int i = 0; i < 6; i++) {
                loop(90, 170, c[0], LIFT);
                ticks += c[1] / 5;
            }
            assertEquals(c[0] + " V, " + c[1] + " ticks", c[2] > 0, watch.rightWay());
        }
    }

    /** A pause of the whole program says little about the encoder. */
    @Test
    public void oneVerySlowLoopDoesNotPauseIt() {
        loop(90, 170, 0.1, LIFT);
        now += 4;
        loop(90, 170, 0.1, LIFT);
        assertNull(watch.notice());
    }

    /** An arm that got less volts than its weight, to be safe, sinks because of that. It is not heavier than kG says. */
    @Test
    public void anArmHeldWithLessVoltsLearnsNoWeight() {
        double more = sink(60, 170, 0.3, 10, 0.4, ARM);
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
