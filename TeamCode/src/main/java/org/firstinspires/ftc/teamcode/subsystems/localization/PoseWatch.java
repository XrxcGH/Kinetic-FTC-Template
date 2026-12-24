package org.firstinspires.ftc.teamcode.subsystems.localization;

/**
 * Decides whether the localizer's pose can be trusted. A sensor that drops out (a loose cable, a power blip) often keeps
 * giving a number, only a wrong one, and an auto that follows a wrong pose drives the robot into something. So every
 * read is judged here, and there are three states:
 * <ul>
 *   <li>WAITING: no good read yet since the start, or since the pose was set again after a loss. Not trusted.</li>
 *   <li>TRUSTED: the reads are good. A short glitch keeps the last pose and stays trusted.</li>
 *   <li>LOST: the reads were bad for too long, or the pose stood still while the wheels rolled. It stays LOST, even when
 *       the sensor answers again, because the robot moved while nobody measured it. Only setting the pose again
 *       ({@link #poseSet()}) leaves this state.</li>
 * </ul>
 *
 * <p>A robot that stands still never causes a loss: a pose that does not change is normal then, and it only counts
 * against the sensor while the drive wheels roll. No hardware here, so unit tests check every case.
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
    /** The wheels rolled this far (inches) while the pose did not change at all: the sensor is frozen. */
    static final double FROZEN_ROLL_IN = 6;
    /** One slow loop counts as at most this long when the wheels' travel is added up. */
    private static final double MAX_LOOP_MS = 100;

    private enum State { WAITING, TRUSTED, LOST }

    private State state = State.WAITING;
    /** True once {@link #poseSet()} gave the pose the next good read must be near. */
    private boolean expected;
    private double lastGoodMs;
    private double lastReadMs = Double.NaN;
    private double firstBadMs;
    private int badReads;
    private double rolledIn;
    private double wheelSpeedIn;
    private String reason;

    /** How fast the drive wheels roll now, in inches per second (0: they stand still, or nobody knows). */
    void wheelSpeed(double inPerS) {
        wheelSpeedIn = inPerS > 0 && !Double.isInfinite(inPerS) ? inPerS : 0;
    }

    /**
     * Why the pose {@code now} cannot follow the pose {@code before} ({x, y, heading}), or null when it can.
     * {@code checkJump} is for sensors that keep the pose themselves.
     */
    String implausible(double[] before, double[] now, double nowMs, boolean checkJump) {
        for (int i = 0; i < 3; i++) {
            if (Double.isNaN(now[i]) || Double.isInfinite(now[i])) return "the sensor gave no number for the pose";
        }
        if (!checkJump || (state == State.WAITING && !expected)) return null;
        double dt = state == State.TRUSTED ? Math.max(0, nowMs - lastGoodMs) / 1000 : LOST_AFTER_MS / 1000;
        double moved = Math.hypot(now[0] - before[0], now[1] - before[1]);
        double turned = Math.abs(DeadWheelMath.wrap(now[2] - before[2]));
        if (moved > MAX_SPEED_IN_PER_S * dt + JUMP_SLACK_IN || turned > MAX_TURN_RAD_PER_S * dt + JUMP_SLACK_RAD) {
            return "the pose jumped farther than the robot can drive (did the sensor lose power?)";
        }
        return null;
    }

    /** A good read; {@code changed} is whether the pose is different from the read before. */
    void good(double nowMs, boolean changed) {
        if (state == State.LOST) return;
        double dtMs = Double.isNaN(lastReadMs) ? 0 : Math.max(0, Math.min(MAX_LOOP_MS, nowMs - lastReadMs));
        lastReadMs = nowMs;
        lastGoodMs = nowMs;
        badReads = 0;
        reason = null;
        state = State.TRUSTED;
        rolledIn = changed ? 0 : rolledIn + wheelSpeedIn * dtMs / 1000;
        if (rolledIn >= FROZEN_ROLL_IN) lose("the pose stands still while the wheels roll");
    }

    /** A bad read, with the reason in plain words. */
    void bad(double nowMs, String why) {
        lastReadMs = nowMs;
        if (state == State.LOST) return;
        reason = why;
        if (state == State.WAITING) return;
        if (badReads == 0) firstBadMs = nowMs;
        badReads++;
        if (badReads >= LOST_AFTER_READS && nowMs - firstBadMs >= LOST_AFTER_MS) lose(why);
    }

    private void lose(String why) {
        state = State.LOST;
        reason = why;
    }

    /**
     * The pose was set: after a loss, the next good read near that pose is trusted again. The count of bad reads starts
     * again, because the sensor may give the old pose for a read or two, which looks like a jump.
     */
    void poseSet() {
        expected = true;
        rolledIn = 0;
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
