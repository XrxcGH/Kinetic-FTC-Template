package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

/**
 * The encoder count at a mechanism's zero, kept from the Auto into TeleOp, and the check that it is still right. The hub
 * counts from 0 again when it loses power or the robot is restarted. The old zero is then wrong: a lift that is 22 inches
 * up would read 0 and drive 22 inches further, into its top stop.
 *
 * <p>So the last count is kept too. When an OpMode starts, the mechanism must still be about where it was
 * ({@link #stillFits}). While it runs, the count cannot jump farther than the mechanism can move ({@link #check}). When
 * the count does not fit, the zero is not used any more: the Lift and the Arm home again, and the Turret stays off.
 *
 * <p>What it cannot see: a count that starts again while it was near 0 anyway, or a move by hand smaller than the slack.
 * The zero is then wrong by no more than the slack. No hardware here, so unit tests check every case.
 */
final class SavedZero {
    /** What the newest count says. */
    enum Check {
        /** It fits: go on. */
        GOOD,
        /** It does not fit. It may be one failed read, so give no power and look again. */
        WAIT,
        /** It did not fit {@link #LOST_AFTER_READS} times in a row: the zero is wrong. */
        LOST
    }

    static final int LOST_AFTER_READS = 3;
    /** A count this close to 0 may come from a hub that started again. */
    static final double NEAR_ZERO_TICKS = 3;
    /** Then the mechanism must be this much closer to where it was (a part of the slack). */
    static final double NEAR_ZERO_SHARE = 0.25;
    /** One slow loop counts as at most this long. */
    private static final double MAX_LOOP_S = 0.5;

    private double zeroTicks;
    private double lastTicks;
    private boolean known;
    /** When the last good count was read in this OpMode; "not a number" before the first. */
    private double lastS = Double.NaN;
    private int misfits;

    boolean known() {
        return known;
    }

    double ticks() {
        return zeroTicks;
    }

    /** This count is zero now. */
    void set(double ticks) {
        zeroTicks = ticks;
        lastTicks = ticks;
        known = true;
        lastS = Double.NaN;
        misfits = 0;
    }

    void forget() {
        known = false;
        misfits = 0;
    }

    /** A new OpMode begins with this count; returns whether the zero of the last one can be used. */
    boolean carryOver(double ticks, double slackTicks) {
        lastS = Double.NaN;
        misfits = 0;
        if (known && !stillFits(ticks, slackTicks)) known = false;
        return known;
    }

    private boolean stillFits(double ticks, double slackTicks) {
        double slack = Math.abs(ticks) <= NEAR_ZERO_TICKS ? slackTicks * NEAR_ZERO_SHARE : slackTicks;
        return Math.abs(ticks - lastTicks) <= slack; // "not a number" does not fit
    }

    /** Every loop: the count, and how fast the mechanism can move at most (ticks per second). */
    Check check(double nowS, double ticks, double slackTicks, double maxTicksPerS) {
        boolean fits = Double.isNaN(lastS) ? stillFits(ticks, slackTicks) : Math.abs(ticks - lastTicks)
                <= slackTicks + maxTicksPerS * Math.max(0, Math.min(MAX_LOOP_S, nowS - lastS));
        if (fits) {
            lastTicks = ticks;
            lastS = nowS;
            misfits = 0;
            return Check.GOOD;
        }
        return ++misfits >= LOST_AFTER_READS ? Check.LOST : Check.WAIT;
    }
}
