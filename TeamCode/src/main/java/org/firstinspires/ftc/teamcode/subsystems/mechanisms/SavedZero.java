// SPDX-License-Identifier: Apache-2.0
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
 * ({@link #noReading}) the zero is kept only when the mechanism stood still and the count is the same as before. After one
 * lost reading it may also have moved on, but not when the count is close to 0: a hub that started again at any moment of
 * the gap shows that too, wherever the mechanism is. Nobody can tell, so the zero is given up. A few lost readings within
 * {@link #GLITCH_S} only count as one long loop. In the first loop after START, any lost reading counts.
 *
 * <p>What it cannot see: a move by hand smaller than the slack between two OpModes, and a count that starts again while
 * it was near 0 anyway, in less time than {@link #GLITCH_S} or between two OpModes. "Near 0" is a quarter of the slack plus
 * the way it can move in one loop. The zero is then wrong by that much: LIMITS.md has the numbers of our simulation. The
 * soft limit may keep the lift above its switch, so only the rehome button is sure to repair it. No hardware here, so unit
 * tests check every case.
 */
final class SavedZero {
    /** What the newest count says. */
    enum Check {
        /** It fits: go on. */
        GOOD,
        /** It does not fit. Give no power and look again. */
        WAIT,
        /** It did not fit {@link #LOST_AFTER_READS} times in a row, or nobody can tell after a gap: do not use the zero. */
        LOST
    }

    static final int LOST_AFTER_READS = 3;
    /** A count this close to 0, or as close as one loop of travel, may come from a hub that started again. */
    static final double NEAR_ZERO_TICKS = 3;
    /** Then the mechanism must be this much closer to where it was (a part of the slack). */
    static final double NEAR_ZERO_SHARE = 0.25;
    /** And it may have moved this part of the allowed way: about the speed it is told to move at. */
    static final double NEAR_ZERO_SPEED_SHARE = 1 / 3.0;
    /** Or this many times as far as at the speed it had, or as its volts can move it. */
    static final double NEAR_ZERO_FASTER = 1.5;
    /** A silence this short (seconds) is a glitch: a hub that lost power needs longer to answer again. */
    static final double GLITCH_S = 0.11;
    /**
     * After a single lost reading, up to this long, the mechanism may have moved on: the SDK waits 250 ms for an answer that
     * does not come, and there are the loops before and after it.
     */
    static final double ONE_READ_S = 0.5;
    /**
     * Without its motor a mechanism sinks this many times as fast as kG and kV say, because it may be heavier. Larger: more
     * healthy moves near 0 home again. Smaller: a hub that started again may go unnoticed.
     */
    static final double SINK_FASTER = 1.5;
    /** And it first coasts for about this long (seconds) at its planned speed, or as fast as it really was. */
    static final double COAST_S = 0.06;
    /** One slow loop counts as at most this long. */
    private static final double MAX_LOOP_S = 0.5;

    private double zeroTicks;
    private double lastTicks;
    private boolean known;
    /** When the last good count was read in this OpMode; "not a number" before the first. */
    private double lastS = Double.NaN;
    private int misfits;
    /** How long the loop was in which the count stopped fitting, and how fast it can have moved in it. */
    private double loopS;
    private double fastest;
    /** For how many loops the hub gave no count. */
    private int gap;
    /** How fast the volts before the gap moved it (ticks per second). */
    private double sentBefore;
    /** How fast it sinks without its motor (ticks per second). */
    private double sinkSpeed;
    /** The last count came after a glitch, or did not fit since then. */
    private boolean glitch;
    /** The speed between the last two good counts (ticks per second). */
    private double speed;
    /** The encoder was seen to count the way the motor pushes; kept into the next OpMode with the zero. */
    private boolean rightWay;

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
        gap = 0;
    }

    boolean rightWay() {
        return rightWay;
    }

    void rightWay(boolean seen) {
        rightWay = seen;
    }

    void forget() {
        known = false;
        rightWay = false;
        misfits = 0;
        gap = 0;
    }

    /**
     * The hub did not answer in this loop, so there is no count. And how fast the volts of the last loop move it, and how fast
     * its weight does without them (ticks per second).
     */
    void noReading(double sentTicksPerS, double sinkTicksPerS) {
        if (gap == 0) sentBefore = sentTicksPerS;
        sinkSpeed = SINK_FASTER * sinkTicksPerS;
        gap++;
    }

    /** A new OpMode begins with this count; returns whether the zero of the last one can be used. */
    boolean carryOver(double ticks, double slackTicks) {
        lastS = Double.NaN;
        misfits = 0;
        gap = 0;
        if (known && !stillFits(ticks, slackTicks)) known = false;
        return known;
    }

    private boolean stillFits(double ticks, double slackTicks) {
        double slack = Math.abs(ticks) <= NEAR_ZERO_TICKS ? slackTicks * NEAR_ZERO_SHARE : slackTicks;
        return Math.abs(ticks - lastTicks) <= slack; // "not a number" does not fit
    }

    /**
     * Whether this count, the first one after a gap of so many seconds, proves that the hub kept its counts. In the first
     * loops of an OpMode nobody knows how long the gap was: "not a number".
     */
    private boolean fitsAfterGap(double ticks, double seconds, double slackTicks, double maxTicksPerS) {
        boolean first = Double.isNaN(seconds);
        if (first) seconds = 1; // longer than one lost reading, so only the same count is right
        double near = slackTicks * NEAR_ZERO_SHARE;
        double jump = Math.abs(ticks - lastTicks);
        double sinks = sinkSpeed * seconds;
        double real = Math.max(maxTicksPerS / 3, Math.max(Math.abs(speed), Math.abs(sentBefore)));
        // a hub that started again at any moment of the gap shows a count this close to 0
        if (!(Math.abs(ticks) <= near + sinks + COAST_S * real)) {
            return jump <= near || gap == 1 && seconds <= ONE_READ_S && jump <= slackTicks + maxTicksPerS * seconds;
        }
        boolean moved = Math.max(Math.abs(speed), Math.abs(sentBefore)) * seconds > near;
        if (moved || jump > near) return false;
        // it stood still at this count, but sinking from 0 after a restart can end here too
        boolean sankHere = lastTicks <= near && lastTicks >= -near - sinks;
        return !first && !sankHere || Math.abs(lastTicks - zeroTicks) <= near;
    }

    /**
     * Every loop: the count, and how fast the mechanism can move at most (ticks per second; three times the speed it is
     * told to move at), and how fast the volts of the last loop move it. A count that does not fit gets no more room while
     * time goes by, or a wrong count would become possible by waiting.
     */
    Check check(double nowS, double ticks, double slackTicks, double maxTicksPerS, double sentTicksPerS) {
        if (gap > 0) glitch = nowS - lastS <= GLITCH_S;
        else if (misfits == 0) glitch = false;
        if (gap > 0 && !glitch) {
            boolean good = fitsAfterGap(ticks, nowS - lastS, slackTicks, maxTicksPerS);
            gap = 0;
            misfits = 0;
            speed = 0;
            lastTicks = ticks;
            lastS = nowS;
            return good ? Check.GOOD : Check.LOST;
        }
        gap = 0;
        double jump = Math.abs(ticks - lastTicks);
        if (misfits == 0) {
            loopS = Math.max(0, Math.min(MAX_LOOP_S, nowS - lastS));
            fastest = Math.max(maxTicksPerS * NEAR_ZERO_SPEED_SHARE,
                    NEAR_ZERO_FASTER * Math.max(Math.abs(speed), Math.abs(sentTicksPerS)));
        }
        double near = fastest * loopS;
        boolean fits;
        if (Double.isNaN(lastS)) {
            fits = stillFits(ticks, misfits > 0 ? slackTicks * NEAR_ZERO_SHARE : slackTicks); // a restarted hub counts on slowly
        } else if (Math.abs(ticks) <= Math.max(NEAR_ZERO_TICKS, near) * (misfits + 1)) {
            // after a glitch it must also have gone on about as before: half as fast to one and a half times as fast
            fits = glitch ? Math.abs(ticks - lastTicks - speed * loopS)
                    <= slackTicks * NEAR_ZERO_SHARE + Math.abs(speed) * loopS / 2 : jump <= slackTicks * NEAR_ZERO_SHARE + near;
        } else {
            fits = jump <= slackTicks + maxTicksPerS * loopS;
        }
        if (fits) {
            speed = misfits == 0 && nowS > lastS ? (ticks - lastTicks) / (nowS - lastS) : 0;
            lastTicks = ticks;
            lastS = nowS;
            misfits = 0;
            return Check.GOOD;
        }
        return ++misfits >= LOST_AFTER_READS ? Check.LOST : Check.WAIT;
    }
}
