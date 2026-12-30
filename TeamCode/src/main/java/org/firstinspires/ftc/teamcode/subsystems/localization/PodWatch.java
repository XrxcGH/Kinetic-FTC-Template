// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.localization;

/**
 * Notices an odometry wheel (a "pod") or a gyro that does not count, or counts the wrong way, while an auto drives. The
 * other wheels still count then, so the pose looks alive, but it is wrong, and the auto would chase it at full power.
 *
 * <p>How it decides: the drive was asked to move, so each pod should roll. For every pod it adds up how far the pod was
 * asked to roll. Each time the pod really rolls {@link #MOVED_IN} in the right direction, the sum starts again. When the
 * sum reaches {@link #LIMIT_IN} first, the pod is broken. So a pod only has to roll a tenth of what was asked: a
 * slow, heavy, or slipping robot does.
 *
 * <p>When it says nothing:
 * <ul>
 *   <li>The robot stands still, or turns in place, or drives along the other pod: nothing was asked of this pod.</li>
 *   <li>Only a small part of the motion is along this pod ({@link #MIN_SHARE}), or the motion is slow
 *       ({@link #MIN_SPEED}). Friction can hide that much.</li>
 *   <li>The robot pushes a wall and its wheels stand still, when the drive encoders are plugged in. They then say that
 *       nothing was to be expected.</li>
 * </ul>
 *
 * <p>What it cannot tell apart: without drive encoders, a robot that pushes a wall looks like a robot whose only pod in
 * that direction is dead. No sensor sees a difference. It then waits longer ({@link #ALL_STILL_LIMIT_IN}) and stops the
 * auto, which is safe in both cases. No hardware here, so unit tests check every case.
 */
final class PodWatch {
    /** A pod asked to roll this far (inches), that did not, is broken. */
    static final double LIMIT_IN = 12;
    /** The same while no pod moves and no drive encoder says that the wheels roll: the robot may push a wall. */
    static final double ALL_STILL_LIMIT_IN = 18;
    /** At the end of an auto, a pod asked to roll this far, also slowly, that rolled less than a tenth of it is named. */
    static final double WARN_IN = 5;
    /** Rolling this far the right way shows that a pod works. Vibration rolls it back and forth, which adds up to less. */
    static final double MOVED_IN = 1.2;
    /** The other pods rolled this far: the robot moves. */
    static final double OTHERS_MOVED_IN = 2;
    /** Slower than this (inches per second), or a smaller part of the whole motion than this, is not judged. */
    static final double MIN_SPEED = 8;
    static final double MIN_SHARE = 0.3;
    /** A robot follows its powers about this much later (seconds). */
    static final double LAG_S = 0.25;
    /** A gyro is watched like a pod this far from the robot's center (inches). */
    static final double GYRO_RADIUS_IN = 7;

    private final String[] names;
    private final String[] directions;
    private final boolean[] givesHeading;
    private final double[] target = new double[3];
    private final double[] motion = new double[3];
    private final double[] expected;
    private final double[] rolled;
    private final double[] asked;
    private final double[] moved;
    private final double[] othersMoved;
    private final boolean[] worked;
    /** The same sums with the slow motion too, for {@link #warning}. */
    private final double[] slowAsked;
    private final double[] slowMoved;
    private boolean watching;
    private boolean wheelsCount;
    private boolean headingBroken;
    private double dtS;

    /** The pods by name, what to check when one counts backward, and whether the heading comes from it. */
    PodWatch(String[] names, String[] directions, boolean[] givesHeading) {
        this.names = names;
        this.directions = directions;
        this.givesHeading = givesHeading;
        expected = new double[names.length];
        rolled = new double[names.length];
        asked = new double[names.length];
        moved = new double[names.length];
        othersMoved = new double[names.length];
        worked = new boolean[names.length];
        slowAsked = new double[names.length];
        slowMoved = new double[names.length];
    }

    /**
     * What the drive does now, as {forward, left, turn} in inches and radians per second: {@code powers} is what its
     * motor powers ask for, and {@code wheels} the part of it that its wheels really turn, or null when they are not all plugged in. Both
     * null: do not watch (a driver may push whatever they like).
     */
    void driveMotion(double[] powers, double[] wheels) {
        double[] m = wheels != null ? wheels : powers;
        wheelsCount = wheels != null;
        if (m == null) {
            if (watching) restart();
            watching = false;
            return;
        }
        watching = true;
        for (int i = 0; i < 3; i++) target[i] = Double.isNaN(m[i]) || Double.isInfinite(m[i]) ? 0 : m[i];
    }

    /** Forgets what was added up, for example because the pose was set. */
    void restart() {
        for (int i = 0; i < asked.length; i++) {
            restart(i);
            slowAsked[i] = slowMoved[i] = 0;
        }
        for (int i = 0; i < 3; i++) motion[i] = 0;
    }

    private void restart(int i) {
        asked[i] = 0;
        moved[i] = 0;
        othersMoved[i] = 0;
    }

    /** Starts one loop that took {@code dtS} seconds. */
    void step(double dtS) {
        this.dtS = dtS;
        double share = Math.min(1, dtS / LAG_S);
        for (int i = 0; i < 3; i++) motion[i] += share * (target[i] - motion[i]);
    }

    double forward() {
        return motion[0];
    }

    double left() {
        return motion[1];
    }

    double turn() {
        return motion[2];
    }

    /** One pod in this loop: the speed it should roll at (inches per second), and how far it rolled (inches). */
    void pod(int i, double expectedInPerS, double rolledIn) {
        expected[i] = expectedInPerS;
        rolled[i] = rolledIn;
    }

    /**
     * The expected speed of a pod that also rolls when the robot turns. A pod close to the center rolls so little then
     * that a small error in its typed position would count against it, so the turn alone never does.
     */
    static double whileTurning(double straight, double byTurn) {
        double sum = straight + byTurn;
        return sum * straight > 0 && Math.abs(sum) >= Math.abs(straight) / 2 ? straight : 0;
    }

    /** Judges every pod after {@link #pod} was called for each; returns what is wrong, or null. */
    String check() {
        if (!watching) return null;
        double all = Math.abs(motion[0]) + Math.abs(motion[1]) + Math.abs(motion[2]) * GYRO_RADIUS_IN;
        for (int i = 0; i < names.length; i++) {
            double e = expected[i];
            if (e == 0 || Math.abs(e) < MIN_SHARE * all) continue;
            slowAsked[i] += Math.abs(e) * dtS;
            slowMoved[i] += rolled[i] * Math.signum(e);
            if (slowMoved[i] >= MOVED_IN) slowAsked[i] = slowMoved[i] = 0;
            if (Math.abs(e) < MIN_SPEED) continue;
            asked[i] += Math.abs(e) * dtS;
            moved[i] += rolled[i] * Math.signum(e);
            double others = 0;
            for (int j = 0; j < names.length; j++) if (j != i) others = Math.max(others, Math.abs(rolled[j]));
            othersMoved[i] += others;
            // a pod that worked before and now rolls backward was pushed by another robot
            if (moved[i] >= MOVED_IN || (worked[i] && moved[i] <= -MOVED_IN)) {
                worked[i] = true;
                restart(i);
                continue;
            }
            boolean backward = moved[i] <= -MOVED_IN;
            boolean robotMoves = backward || othersMoved[i] >= OTHERS_MOVED_IN;
            if (asked[i] < (robotMoves || wheelsCount ? LIMIT_IN : ALL_STILL_LIMIT_IN)) continue;
            headingBroken = givesHeading[i] || !robotMoves;
            if (backward) {
                return names[i] + " counts the wrong way; check " + directions[i] + " and the drive motor directions";
            }
            return names[i] + " does not count although the robot drives; check its cable"
                    + (robotMoves ? "" : ", and whether the robot pushed against something");
        }
        return null;
    }

    /**
     * A pod that may be broken, although the motion was too slow or too short for {@link #check}, or null. Friction can
     * hold a slow robot too, so this is only a warning for the log at the end of an auto.
     */
    String warning() {
        for (int i = 0; i < names.length; i++) {
            if (slowAsked[i] >= WARN_IN && slowMoved[i] < slowAsked[i] / 10) {
                return names[i] + " did not count at the end of the auto, although the robot should have moved. Check its "
                        + "cable and " + directions[i] + ", and whether the robot really moved";
            }
        }
        return null;
    }

    /** Whether the last problem {@link #check()} found makes the heading wrong too. */
    boolean headingBroken() {
        return headingBroken;
    }
}
