package org.firstinspires.ftc.teamcode.subsystems.localization;

/**
 * Decides whether the localizer's pose can be trusted. A sensor that drops out (a loose cable, a power blip) often keeps
 * giving a number, only a wrong one, and an auto that follows a wrong pose drives the robot into something. So every
 * read is judged here, and there are three states:
 * <ul>
 *   <li>WAITING: no good read yet since the start, or since the pose was set again after a loss. Not trusted.</li>
 *   <li>TRUSTED: the reads are good. A short glitch keeps the last pose and stays trusted.</li>
 *   <li>LOST: the reads were bad for too long, or {@link PodWatch} found a pod that does not count. It stays LOST, even
 *       when the sensor answers again, because the robot moved while nobody measured it. Only setting the pose again
 *       ({@link #poseSet()}) leaves this state.</li>
 * </ul>
 *
 * <p>No hardware here, so unit tests check every case.
 */
final class PoseWatch {
    /** Bad reads for this long, and at least this many of them, mean the pose is lost; anything shorter is a glitch. */
    static final double LOST_AFTER_MS = 100;
    static final int LOST_AFTER_READS = 3;
    /**
     * No FTC robot drives or turns faster than this, so a pose that jumps farther between two reads is a wrong number
     * (a sensor that restarted reads zero). The slack covers small steps in a very short loop.
     */
    static final double MAX_SPEED_IN_PER_S = 150;
    static final double MAX_TURN_RAD_PER_S = 15;
    static final double JUMP_SLACK_IN = 2;
    static final double JUMP_SLACK_RAD = 0.3;
    /** After a bad read, the robot may have moved as far as it can in this time, and no farther. */
    static final double AFTER_BAD_READ_MS = 50;

    private enum State { WAITING, TRUSTED, LOST }

    private State state = State.WAITING;
    /** True once {@link #poseSet()} gave the pose the next good read must be near. */
    private boolean expected;
    private double lastGoodMs;
    private double firstBadMs;
    private int badReads;
    private String reason;

    /**
     * Why the pose {@code now} cannot follow the pose {@code before} ({x, y, heading}), or null when it can.
     * {@code checkJump} is for sensors that keep the pose themselves.
     */
    String implausible(double[] before, double[] now, double nowMs, boolean checkJump) {
        for (int i = 0; i < 3; i++) {
            if (Double.isNaN(now[i]) || Double.isInfinite(now[i])) return "the sensor gave no number for the pose";
        }
        if (!checkJump || (state == State.WAITING && !expected)) return null;
        double dt = state == State.TRUSTED ? sinceGoodS(nowMs) : LOST_AFTER_MS / 1000;
        double moved = Math.hypot(now[0] - before[0], now[1] - before[1]);
        double turned = Math.abs(DeadWheelMath.wrap(now[2] - before[2]));
        if (moved > MAX_SPEED_IN_PER_S * dt + JUMP_SLACK_IN || turned > MAX_TURN_RAD_PER_S * dt + JUMP_SLACK_RAD) {
            return "the pose jumped farther than the robot can drive (did the sensor lose power?)";
        }
        return null;
    }

    /**
     * Whether a wheel that touches the floor can have rolled this far (inches) since the last good read. Counts that
     * start again at zero look like a huge step.
     */
    boolean canRoll(double inches, double nowMs) {
        double dt = sinceGoodS(nowMs);
        return Math.abs(inches) <= MAX_SPEED_IN_PER_S * dt + JUMP_SLACK_IN;
    }

    /** Whether the robot can have turned this far (radians) since the last good read. */
    boolean canTurn(double rad, double nowMs) {
        double dt = sinceGoodS(nowMs);
        return Math.abs(rad) <= MAX_TURN_RAD_PER_S * dt + JUMP_SLACK_RAD;
    }

    /**
     * The time since the last good read in seconds. After a bad read it counts as a short time: else a wrong number would
     * only have to stay long enough to become possible.
     */
    private double sinceGoodS(double nowMs) {
        double ms = Math.max(0, nowMs - lastGoodMs);
        return (badReads == 0 ? ms : Math.min(ms, AFTER_BAD_READ_MS)) / 1000;
    }

    /** A good read. */
    void good(double nowMs) {
        if (state == State.LOST) return;
        lastGoodMs = nowMs;
        badReads = 0;
        reason = null;
        state = State.TRUSTED;
    }

    /** A bad read, with the reason in plain words. */
    void bad(double nowMs, String why) {
        if (state == State.LOST) return;
        reason = why;
        if (state == State.WAITING) return;
        if (badReads == 0) firstBadMs = nowMs;
        badReads++;
        if (badReads >= LOST_AFTER_READS && nowMs - firstBadMs >= LOST_AFTER_MS) lose(why);
    }

    /** The pose is wrong from now on, with the reason in plain words. */
    void lose(String why) {
        state = State.LOST;
        reason = why;
    }

    /**
     * The pose was set: after a loss, the next good read near that pose is trusted again. The count of bad reads starts
     * again, because the sensor may give the old pose for a read or two, which looks like a jump.
     */
    void poseSet() {
        expected = true;
        badReads = 0;
        if (state == State.LOST) state = State.WAITING;
    }

    boolean trusted() {
        return state == State.TRUSTED;
    }

    boolean lost() {
        return state == State.LOST;
    }

    /** Why the last read was bad or the pose was lost; null while all is well. */
    String reason() {
        return reason;
    }
}
