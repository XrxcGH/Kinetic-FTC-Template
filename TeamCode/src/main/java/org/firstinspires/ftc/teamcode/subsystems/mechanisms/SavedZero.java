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
 * <p>A hub that did not answer for a while may have lost power, and nobody saw the mechanism meanwhile. After such a gap
 * ({@link #noReading}) the zero is kept only when the count is the same as before: a quarter of the slack at most.
 *
 * <p>What it cannot see: a count that starts again while it was near 0 anyway, or a move by hand smaller than the slack
 * between two OpModes. While an OpMode runs, "near 0" is a quarter of the slack plus the way it can move in one loop: for
 * the example lift 1 inch with loops of 20 ms, and 3 inches with slow loops of 100 ms. The zero is then wrong by that
 * much, until the bottom switch corrects it. No hardware here, so unit tests check every case.
 */
final class SavedZero {
    /** What the newest count says. */
    enum Check {
        /** It fits: go on. */
        GOOD,
        /** It does not fit. Give no power and look again. */
        WAIT,
        /** It did not fit {@link #LOST_AFTER_READS} times in a row, or after a gap: the zero is wrong. */
        LOST
    }

    static final int LOST_AFTER_READS = 3;
    /** A count this close to 0 may come from a hub that started again. */
    static final double NEAR_ZERO_TICKS = 3;
    /** Then the mechanism must be this much closer to where it was (a part of the slack). */
    static final double NEAR_ZERO_SHARE = 0.25;
    /** And it may have moved this part of the allowed way: about the speed it is told to move at. */
    static final double NEAR_ZERO_SPEED_SHARE = 1 / 3.0;
    /** One slow loop counts as at most this long. */
    private static final double MAX_LOOP_S = 0.5;

    private double zeroTicks;
    private double lastTicks;
    private boolean known;
    /** When the last good count was read in this OpMode; "not a number" before the first. */
    private double lastS = Double.NaN;
    private int misfits;
    /** How long the loop was in which the count stopped fitting. */
    private double loopS;
    /** The hub gave no count in the last loop. */
    private boolean gap;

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
        gap = false;
    }

    void forget() {
        known = false;
        misfits = 0;
        gap = false;
    }

    /** The hub did not answer in this loop, so there is no count. */
    void noReading() {
        gap = true;
    }

    /** A new OpMode begins with this count; returns whether the zero of the last one can be used. */
    boolean carryOver(double ticks, double slackTicks) {
        lastS = Double.NaN;
        misfits = 0;
        gap = false;
        if (known && !stillFits(ticks, slackTicks)) known = false;
        return known;
    }

    private boolean stillFits(double ticks, double slackTicks) {
        double slack = Math.abs(ticks) <= NEAR_ZERO_TICKS ? slackTicks * NEAR_ZERO_SHARE : slackTicks;
        return Math.abs(ticks - lastTicks) <= slack; // "not a number" does not fit
    }

    /**
     * Whether the mechanism stands where it stood before the hub went silent. A count of about 0 before proves nothing
     * unless the mechanism was at its zero: a hub that lost power shows 0 again wherever the mechanism is.
     */
    private boolean sameAsBefore(double ticks, double slackTicks) {
        double near = slackTicks * NEAR_ZERO_SHARE;
        if (Math.abs(lastTicks) <= near && Math.abs(lastTicks - zeroTicks) > near) return false;
        return Math.abs(ticks - lastTicks) <= near;
    }

    /**
     * Every loop: the count, and how fast the mechanism can move at most (ticks per second; three times the speed it is
     * told to move at). A count that does not fit gets no more room while time goes by, or a wrong count would become
     * possible by waiting.
     */
    Check check(double nowS, double ticks, double slackTicks, double maxTicksPerS) {
        if (gap) {
            gap = false;
            misfits = 0;
            if (!sameAsBefore(ticks, slackTicks)) return Check.LOST;
            lastTicks = ticks;
            lastS = nowS;
            return Check.GOOD;
        }
        if (misfits == 0) loopS = Math.max(0, Math.min(MAX_LOOP_S, nowS - lastS));
        boolean fits;
        if (Double.isNaN(lastS)) {
            fits = stillFits(ticks, slackTicks);
        } else if (Math.abs(ticks) <= NEAR_ZERO_TICKS) {
            fits = Math.abs(ticks - lastTicks) <= slackTicks * NEAR_ZERO_SHARE
                    + maxTicksPerS * NEAR_ZERO_SPEED_SHARE * loopS;
        } else {
            fits = Math.abs(ticks - lastTicks) <= slackTicks + maxTicksPerS * loopS;
        }
        if (fits) {
            lastTicks = ticks;
            lastS = nowS;
            misfits = 0;
            return Check.GOOD;
        }
        return ++misfits >= LOST_AFTER_READS ? Check.LOST : Check.WAIT;
    }
}
