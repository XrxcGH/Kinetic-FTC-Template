// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import org.junit.Test;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

/** SavedZero with a lift of 100 ticks per inch, 2 inches of slack, and a planned speed of 25 inches per second. */
public class SavedZeroTest {
    private static final double SLACK = 200;
    private static final double SPEED = 2500;
    /** Without its motor it sinks 2 inches per second. */
    private static final double SINKS = 200;
    /** So far from 0 is the count of a hub that started again in a lost reading of so many seconds. */
    private static double restarted(double seconds, double speed) {
        return SLACK / 4 + 1.5 * SINKS * seconds + 0.06 * speed;
    }

    private final SavedZero zero = new SavedZero();
    private double now;

    private SavedZero.Check read(double dt, double ticks) {
        return read(dt, ticks, 0);
    }

    /** {@code sent} is how fast the volts of the last loop move it (ticks per second). */
    private SavedZero.Check read(double dt, double ticks, double sent) {
        now += dt;
        return zero.check(now, ticks, SLACK, 3 * SPEED, sent);
    }

    /** Slow loops, and a motor faster than planned: the counts pass 0 in large steps, but it is the same mechanism. */
    @Test
    public void aFastMechanismThatPassesZeroKeepsItsZero() {
        for (double speed : new double[]{SPEED, 1.25 * SPEED, 1.6 * SPEED}) {
            for (double first = 1000; first < 1500; first += 20) {
                standAt(first + 1000);
                double at = first + 1000;
                double[] loops = {0.1, 0.06, 0.1, 0.02, 0.1, 0.1};
                for (double dt : loops) {
                    at -= speed * dt;
                    assertSame(speed + " from " + first + " at " + at, SavedZero.Check.GOOD, read(dt, at, speed));
                }
            }
        }
    }

    /** It starts from rest in one slow loop, so only its volts say how far it can be. */
    @Test
    public void theVoltsSayHowFarAStartCanGo() {
        standAt(450);
        assertSame(SavedZero.Check.GOOD, read(0.1, 0, 1.4 * SPEED));
        standAt(450);
        assertSame(SavedZero.Check.WAIT, read(0.1, 0, 0));
    }

    /** The lift stands at this count, known since a few loops. */
    private void standAt(double ticks) {
        zero.set(0);
        assertTrue(zero.carryOver(0, SLACK));
        for (double t = 0; t < ticks; t += 50) assertSame(SavedZero.Check.GOOD, read(0.02, t));
        for (int i = 0; i < 3; i++) assertSame(SavedZero.Check.GOOD, read(0.02, ticks));
    }

    private void assertLost(double dt) {
        assertSame(SavedZero.Check.WAIT, read(dt, 0));
        assertSame(SavedZero.Check.WAIT, read(dt, 0));
        assertSame(SavedZero.Check.LOST, read(dt, 0));
    }

    @Test
    public void aHubThatStartsAgainIsNoticed() {
        standAt(2200);
        assertLost(0.02);
        standAt(300); // 3 inches: closer than the slack and one loop of travel
        assertLost(0.02);
        standAt(150);
        assertLost(0.02);
    }

    /** After the hub started again, the mechanism still moves a little, so the next counts are not exactly 0. */
    @Test
    public void aFewCountsAfterTheRestartDoNotHideIt() {
        for (double dt : new double[]{0.02, 0.1}) {
            double near = SLACK / 4 + SPEED * dt; // the limit that the class comment names
            for (double height : new double[]{near + 45, near + 100, 1500}) {
                for (double drift : new double[]{-20, -5, 5, 20}) {
                    standAt(height);
                    assertSame(SavedZero.Check.WAIT, read(dt, 0));
                    assertSame(SavedZero.Check.WAIT, read(dt, drift));
                    assertSame(SavedZero.Check.LOST, read(dt, 2 * drift));
                }
            }
        }
    }

    @Test
    public void theProvenDirectionIsForgottenWithTheZero() {
        zero.set(0);
        assertFalse(zero.rightWay());
        zero.rightWay(true);
        assertTrue(zero.carryOver(0, SLACK));
        assertTrue(zero.rightWay());
        zero.forget();
        assertFalse(zero.rightWay());
    }

    /** With slow loops, three reads must not make the jump possible just because time goes by. */
    @Test
    public void waitingDoesNotMakeAWrongCountPossible() {
        standAt(2200);
        assertLost(0.1);
        standAt(1500);
        assertLost(0.1);
    }

    /** The count is usually near 0 at the bottom, so a healthy lift passes 0 and stops there all the time. */
    @Test
    public void aLiftThatPassesOrReachesCountZeroIsNotMisjudged() {
        for (double dt : new double[]{0.005, 0.02, 0.05, 0.1, 0.3}) {
            for (double start = 1000; start < 1000 + SPEED * dt; start += SPEED * dt / 7) {
                standAt(start);
                for (double at = start; at > -400; at -= SPEED * dt) {
                    assertSame(dt + " s, at " + at, SavedZero.Check.GOOD, read(dt, at));
                }
                standAt(start);
                double at = start;
                for (int i = 0; i < 300; i++) {
                    at = Math.max(0, at - SPEED * dt);
                    assertSame(dt + " s, resting at 0", SavedZero.Check.GOOD, read(dt, at));
                }
            }
        }
    }

    /** Faster than planned, it may cost one loop without power, but never the zero. */
    @Test
    public void aLiftThatPassesZeroTooFastKeepsItsZero() {
        for (double start = 1000; start < 1150; start += 7) {
            standAt(start);
            for (double at = start; at > -400; at -= 3 * SPEED * 0.02) {
                assertNotSame("at " + at, SavedZero.Check.LOST, read(0.02, at));
            }
            assertSame(SavedZero.Check.GOOD, read(0.02, -400));
        }
    }

    @Test
    public void failedReadsOnTheWayAreSurvived() {
        standAt(1000);
        assertSame(SavedZero.Check.WAIT, read(0.02, 0));
        assertSame(SavedZero.Check.WAIT, read(0.02, 0));
        assertSame("it moved on meanwhile", SavedZero.Check.GOOD, read(0.02, 1000 + 3 * SPEED * 0.02));
        assertSame(SavedZero.Check.WAIT, read(0.02, Double.NaN));
    }

    /** More than one lost reading. */
    private void silence() {
        zero.noReading(0, SINKS);
        zero.noReading(0, SINKS);
    }

    /** One lost reading is only one long loop. Close to 0 it must also have gone on about as before. */
    @Test
    public void aGlitchWhileItMovesLosesNothing() {
        for (double dt : new double[]{0.02, 0.1}) {
            for (double from = 60; from < 3000; from += 45) {
                standAt(from);
                double at = from;
                for (int i = 0; i < 4; i++) assertSame(SavedZero.Check.GOOD, read(dt, at += SPEED * dt));
                zero.noReading(0, SINKS);
                assertSame(dt + " s from " + from, SavedZero.Check.GOOD, read(2 * dt, at + 1.2 * SPEED * 2 * dt));
                zero.noReading(0, SINKS);
                at += 1.2 * SPEED * 2 * dt;
                if (at > 1.6 * SPEED * 2 * dt + SLACK) {
                    SavedZero.Check first = read(2 * dt, 10);
                    assertNotSame("counts from 0 again", SavedZero.Check.GOOD, first);
                    if (first == SavedZero.Check.WAIT) {
                        read(dt, 15);
                        assertSame(SavedZero.Check.LOST, read(dt, 20));
                    }
                }
            }
        }
    }

    /** After a silent hub, only the same count proves that nothing was lost, however long a loop took. */
    @Test
    public void afterAGapTheCountMustBeTheSame() {
        standAt(1900);
        silence();
        assertSame("it did not move", SavedZero.Check.GOOD, read(0.25, 1900));
        silence();
        assertSame("the hub counts from 0 again", SavedZero.Check.LOST, read(0.25, 0));
        standAt(1900);
        silence();
        assertSame("it moved while nobody looked", SavedZero.Check.LOST, read(0.25, 1700));
        standAt(0);
        silence();
        assertSame("at the bottom, 0 is right either way", SavedZero.Check.GOOD, read(0.25, 0));
        zero.set(-1900); // up at a count of about 0: a hub that lost power shows the same
        assertSame(SavedZero.Check.GOOD, read(0.02, -1900));
        for (double t = -1900; t <= 0; t += 50) assertSame(SavedZero.Check.GOOD, read(0.02, t));
        silence();
        assertSame(SavedZero.Check.LOST, read(0.25, 0));
    }

    /** A hub that started again at any moment of one lost reading shows 0, or a count to which the mechanism sank since. */
    @Test
    public void aHubThatStartsAgainInOneLostReadingLosesTheZero() {
        for (double gap : new double[]{0.12, 0.15, 0.2, 0.27}) {
            for (double from = 60; from <= 1900; from += 20) {
                for (double sank = 0; sank < restarted(gap, SPEED) - 1; sank += 10) {
                    standAt(from);
                    zero.noReading(0, SINKS);
                    assertSame(gap + " s from " + from + ", sank " + sank, SavedZero.Check.LOST, read(gap, -sank));
                }
                double at = from;
                standAt(at);
                for (int i = 1; i <= 4; i++) assertSame(SavedZero.Check.GOOD, read(0.02, at += SPEED * 0.02));
                zero.noReading(SPEED, SINKS);
                assertSame("it coasted up", SavedZero.Check.LOST, read(gap, restarted(gap, SPEED) - 1));
            }
        }
    }

    /** A turret that was held lags behind its plan, and then turns much faster than planned: it also coasts farther. */
    @Test
    public void aMechanismFasterThanPlannedCoastsFartherAfterARestart() {
        for (int seen = 0; seen < 2; seen++) { // its speed was seen, or only its volts are known
            standAt(1000);
            for (int i = 1; i <= 4 * seen; i++) assertSame(SavedZero.Check.GOOD, read(0.02, 1000 + 50 * 2.5 * i, 2.5 * SPEED));
            zero.noReading(seen == 1 ? 0 : 2.5 * SPEED, SINKS);
            assertSame(SavedZero.Check.LOST, read(0.27, restarted(0.27, 2.5 * SPEED) - 1));
        }
    }

    /** The hub lost power between INIT and START. The lift sinks a little until its motor holds it again. */
    @Test
    public void aRestartBetweenInitAndStartIsNoticed() {
        for (double at = 60; at <= SLACK; at += 20) {
            for (double sinks : new double[]{0, 4, 10}) {
                standAt(at);
                assertTrue(zero.carryOver(at, SLACK));
                assertSame(SavedZero.Check.WAIT, read(0.05, 0));
                assertSame("at " + at, SavedZero.Check.WAIT, read(0.05, -sinks));
                assertSame(SavedZero.Check.LOST, read(0.05, -2 * sinks));
            }
        }
    }

    /** In the first loop after START nobody knows how long the hub was silent, so only the same count far from 0 is right. */
    @Test
    public void aRestartInTheFirstLoopIsNoticed() {
        for (int at = -40; at <= 40; at += 10) { // up at a count of about 0
            zero.set(-1900);
            for (double t = -1900; t <= at; t += 10) read(0.02, t);
            assertTrue(zero.carryOver(at, SLACK));
            zero.noReading(0, SINKS);
            assertSame("0 instead of " + at, SavedZero.Check.LOST, read(0.27, 0));
        }
        zero.set(-1900);
        for (double t = -1900; t <= -400; t += 10) read(0.02, t);
        read(0.02, -400); // it stands still
        assertTrue(zero.carryOver(-400, SLACK));
        zero.noReading(0, SINKS);
        assertSame("it may have sunk that far since", SavedZero.Check.LOST, read(1, -380));
        standAt(0);
        assertTrue(zero.carryOver(0, SLACK));
        zero.noReading(0, SINKS);
        assertSame("at the bottom, 0 is right either way", SavedZero.Check.GOOD, read(0.27, 0));
        standAt(1900);
        assertTrue(zero.carryOver(1900, SLACK));
        zero.noReading(0, SINKS);
        assertSame("the hub kept its count", SavedZero.Check.GOOD, read(0.27, 1900));
    }

    /** A little farther from 0, no restarted hub can be, so a healthy move goes on. The heavier it is, the farther that is. */
    @Test
    public void onlyACountCloseToZeroIsDoubted() {
        for (double sinks : new double[]{0, SINKS, 5 * SINKS}) {
            double limit = SLACK / 4 + 1.5 * sinks * 0.27 + 0.06 * SPEED;
            for (int far = 0; far < 2; far++) {
                standAt(1000);
                zero.noReading(-SPEED, sinks);
                assertSame(far == 1 ? SavedZero.Check.GOOD : SavedZero.Check.LOST, read(0.27, limit + (far == 1 ? 1 : -1)));
            }
        }
    }

    /** It stood just below count 0. A restarted hub shows that count too while the mechanism sinks. */
    @Test
    public void aCountJustBelowZeroProvesNothing() {
        for (double count : new double[]{-120, -40, 40}) {
            zero.set(-1500);
            for (double t = -1500; t <= count; t += 20) read(0.02, t);
            for (int i = 0; i < 3; i++) assertSame(SavedZero.Check.GOOD, read(0.02, count));
            zero.noReading(0, SINKS);
            assertSame("at " + count, SavedZero.Check.LOST, read(0.27, count));
        }
        standAt(120); // above 0 it cannot sink to
        zero.noReading(0, SINKS);
        assertSame(SavedZero.Check.GOOD, read(0.27, 120));
        standAt(120);
        zero.noReading(SPEED, SINKS); // but it can go up to it
        assertSame(SavedZero.Check.LOST, read(0.27, 120));
        standAt(120);
        zero.noReading(SPEED, SINKS);
        zero.noReading(0, SINKS); // no volts are sent while the hub is silent, but it moved before
        assertSame(SavedZero.Check.LOST, read(0.27, 120));
    }

    /** One lost reading takes the SDK 250 ms. A longer silence is no glitch: the hub may have started again. */
    @Test
    public void aLongSilenceIsNotOneLostReading() {
        standAt(1900);
        zero.noReading(0, SINKS);
        assertSame("it went on", SavedZero.Check.GOOD, read(0.35, 1700));
        for (double silence : new double[]{0.55, 1}) {
            standAt(1900);
            zero.noReading(0, SINKS);
            assertSame(silence + " s", SavedZero.Check.LOST, read(silence, 1700));
        }
    }

    @Test
    public void betweenTwoOpModesItMustStayInPlace() {
        standAt(1000);
        assertTrue(zero.carryOver(1100, SLACK));
        assertFalse(zero.carryOver(1400, SLACK));
        standAt(150);
        assertFalse("0 is suspicious", zero.carryOver(0, SLACK));
        standAt(150);
        assertFalse("and so is a count beside it", zero.carryOver(2, SLACK));
        assertFalse("and forgotten", zero.known());
    }

    /** It falls or coasts past 0 faster than planned, and its motor gets no volts: only its speed says how far it can go. */
    @Test
    public void itsSpeedSaysHowFarACoastCanGo() {
        standAt(1060);
        for (double at = 710; at > -400; at -= 350) assertSame("at " + at, SavedZero.Check.GOOD, read(0.1, at, 0));
    }

    /** Its real speed says how far one loop can go, and not a multiple of it that would hide a restart. */
    @Test
    public void aSlowMechanismCannotJumpToZero() {
        standAt(100);
        for (double at = 110; at <= 150; at += 10) assertSame(SavedZero.Check.GOOD, read(0.02, at));
        assertSame(SavedZero.Check.WAIT, read(0.02, 0, 500));
        standAt(2200);
        assertSame("a pause of 2 s explains no jump either", SavedZero.Check.WAIT, read(2, 0));
    }

    /** The hub started again, and the mechanism then moves away from 0: the counts fit no better while it goes on. */
    @Test
    public void countsThatMoveAwayFromZeroDoNotHideARestart() {
        standAt(300);
        assertSame(SavedZero.Check.WAIT, read(0.02, 0));
        assertSame(SavedZero.Check.WAIT, read(0.02, 70));
        assertSame(SavedZero.Check.LOST, read(0.02, 140));
    }

    /** It stood still when the hub answered again, so the speed from before the silence allows no jump to 0. */
    @Test
    public void aGapEndsTheSpeedFromBefore() {
        standAt(1410);
        for (double at = 1060; at >= 360; at -= 350) assertSame(SavedZero.Check.GOOD, read(0.1, at, 0));
        silence();
        assertSame(SavedZero.Check.GOOD, read(0.25, 360));
        assertSame(SavedZero.Check.WAIT, read(0.1, 0));
    }
}
