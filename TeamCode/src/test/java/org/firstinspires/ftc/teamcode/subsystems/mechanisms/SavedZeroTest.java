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

    private final SavedZero zero = new SavedZero();
    private double now;

    private SavedZero.Check read(double dt, double ticks) {
        now += dt;
        return zero.check(now, ticks, SLACK, 3 * SPEED);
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

    /** After a silent hub, only the same count proves that nothing was lost, however long a loop took. */
    @Test
    public void afterAGapTheCountMustBeTheSame() {
        standAt(1900);
        zero.noReading();
        assertSame("it did not move", SavedZero.Check.GOOD, read(0.25, 1900));
        zero.noReading();
        assertSame("the hub counts from 0 again", SavedZero.Check.LOST, read(0.25, 0));
        standAt(1900);
        zero.noReading();
        assertSame("it moved while nobody looked", SavedZero.Check.LOST, read(0.02, 1700));
        standAt(0);
        zero.noReading();
        assertSame("at the bottom, 0 is right either way", SavedZero.Check.GOOD, read(0.25, 0));
        zero.set(-1900); // up at a count of about 0: a hub that lost power shows the same
        assertSame(SavedZero.Check.GOOD, read(0.02, -1900));
        for (double t = -1900; t <= 0; t += 50) assertSame(SavedZero.Check.GOOD, read(0.02, t));
        zero.noReading();
        assertSame(SavedZero.Check.LOST, read(0.25, 0));
    }

    @Test
    public void betweenTwoOpModesItMustStayInPlace() {
        standAt(1000);
        assertTrue(zero.carryOver(1100, SLACK));
        assertFalse(zero.carryOver(1400, SLACK));
        standAt(150);
        assertFalse("0 is suspicious", zero.carryOver(0, SLACK));
        assertFalse("and forgotten", zero.known());
    }
}
