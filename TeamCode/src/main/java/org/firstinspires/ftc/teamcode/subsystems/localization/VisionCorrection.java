// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.localization;

import com.kinetic.auto.KineticCommands;

import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * An optional pose correction from vision: nudges the localizer's pose toward an AprilTag (or other) field pose,
 * weighted by how much each source is trusted. Off by default: it does nothing until
 * {@code RobotConstants.Vision.FUSION_ENABLED} is true and something calls {@link #addMeasurement},
 * {@link #writeBack}, or {@link #addCorrection}.
 *
 * <p>The input is a plain field pose, so any camera code can feed it: x and y in inches, heading in radians (NaN when
 * the camera gives no heading: only the position is corrected), the time the image was taken (milliseconds on the
 * {@link #nowMs()} clock), and a trust from 0 to 1 (1 uses the configured vision standard deviations as they are; 0.5
 * treats the result as half as trustworthy, doubling its variance; 0 ignores it).
 *
 * <p>How a result is applied, in {@link Localizer#update()}:
 * <ol>
 *   <li>A result older than {@code RobotConstants.Vision.MAX_FRAME_AGE_MS}, or older than the pose history, is
 *       ignored (stale).</li>
 *   <li>The localizer's pose at the moment the image was taken is looked up in a short history, so the robot's motion
 *       since then (camera latency) does not count as error.</li>
 *   <li>The error between the vision pose and that past pose is scaled by a gain, {@code k = q / (q + r / trust)},
 *       where q is the odometry variance and r the vision variance (each a standard deviation squared), and added to
 *       the current pose. Position and heading have their own gain.</li>
 * </ol>
 * Only the newest result is kept between updates. No allocation per loop.
 *
 * <p>A pose already fused elsewhere, such as the template's {@code Vision}, whose {@code KineticPoseEstimator} gates
 * and weights each camera pose, comes in through {@link #writeBack}: the pose moves to it at the next update (when
 * fusion is on). A single weighted correction comes in through {@link #addCorrection}. So every vision correction
 * reaches the localizer through this one class.
 *
 * <p>The no-argument constructor reads {@code RobotConstants.Vision} on every update: FUSION_ENABLED, the vision trust
 * (FUSION_XY_STD_DEV_IN and FUSION_HEADING_STD_DEV_DEG), the odometry trust (FUSION_ODOMETRY_XY_STD_DEV_IN and
 * FUSION_ODOMETRY_HEADING_STD_DEV_DEG), and MAX_FRAME_AGE_MS.
 */
public final class VisionCorrection {
    /** Pose history length, in updates (more than a second at a typical loop rate). */
    public static final int HISTORY = 128;

    /** Why the last result was or was not applied. */
    public enum Result {
        /** Pose fusion is off. */
        OFF,
        /** No result arrived since the last update. */
        NONE,
        /** The result (or a handed-over correction) was applied. */
        APPLIED,
        /** The result was older than the maximum frame age or the pose history. */
        STALE,
        /** The result had a trust of 0 or less, or a position that is not a number. */
        UNTRUSTED
    }

    private final boolean fromConstants;
    private final boolean enabled;
    private final double visionXyStdDevIn;
    private final double visionHeadingStdDevDeg;
    private final double maxFrameAgeMs;
    private final double odometryXyStdDevIn;
    private final double odometryHeadingStdDevDeg;

    // pose history, a ring buffer, oldest at (head - count)
    private final double[] ht = new double[HISTORY];
    private final double[] hx = new double[HISTORY];
    private final double[] hy = new double[HISTORY];
    private final double[] hh = new double[HISTORY];
    private int head;
    private int count;

    // the newest result not yet applied
    private boolean pending;
    private double mx, my, mh, mt, mTrust;

    // a weighted correction not yet applied (added up when more than one arrives before an update)
    private boolean pendingCorrection;
    private double cx, cy, ch;

    private Result last = Result.NONE;
    private int applied;
    private double turnedRad;

    /** A correction that reads {@code RobotConstants.Vision} on every update, so tuning takes effect at once. */
    public VisionCorrection() {
        fromConstants = true;
        enabled = false;
        visionXyStdDevIn = visionHeadingStdDevDeg = maxFrameAgeMs = 0;
        odometryXyStdDevIn = odometryHeadingStdDevDeg = 0;
    }

    /** A correction with fixed settings (tests, or a team's own constants). Standard deviations must be positive. */
    public VisionCorrection(boolean enabled, double visionXyStdDevIn, double visionHeadingStdDevDeg,
            double maxFrameAgeMs, double odometryXyStdDevIn, double odometryHeadingStdDevDeg) {
        fromConstants = false;
        this.enabled = enabled;
        this.visionXyStdDevIn = visionXyStdDevIn;
        this.visionHeadingStdDevDeg = visionHeadingStdDevDeg;
        this.maxFrameAgeMs = maxFrameAgeMs;
        this.odometryXyStdDevIn = odometryXyStdDevIn;
        this.odometryHeadingStdDevDeg = odometryHeadingStdDevDeg;
    }

    /** The clock the timestamps use, in milliseconds: Kinetic's own, which is {@code System.nanoTime()} on a robot. */
    public static double nowMs() {
        return KineticCommands.nowS() * 1000;
    }

    /** Whether results are applied (pose fusion on). */
    public boolean enabled() {
        return fromConstants ? RobotConstants.Vision.FUSION_ENABLED : enabled;
    }

    /**
     * Hands over a vision result; the next update applies it (when fusion is on and the result is fresh). A newer
     * result replaces one not yet applied. Call it from the OpMode thread, the same one that calls update.
     *
     * @param x           field x, inches
     * @param y           field y, inches
     * @param headingRad  field heading, radians, counterclockwise; NaN corrects the position only
     * @param timestampMs when the image was taken, on the {@link #nowMs()} clock
     * @param trust       0 to 1; values above 1 count as 1
     */
    public void addMeasurement(double x, double y, double headingRad, double timestampMs, double trust) {
        mx = x;
        my = y;
        mh = headingRad;
        mt = timestampMs;
        mTrust = trust;
        pending = true;
    }

    /**
     * Hands over a correction that is already weighted, in the localizer's frame: the next update adds it to the pose
     * in full (when fusion is on), with no trust weighting and no age check of its own. Corrections that arrive before
     * that update add up. Do not use it for the corrections of a {@code KineticPoseEstimator}: see {@link #writeBack}.
     * Call it from the OpMode thread.
     *
     * @param dx         inches to add to x
     * @param dy         inches to add to y
     * @param dHeadingRad radians to add to the heading (counterclockwise)
     */
    public void addCorrection(double dx, double dy, double dHeadingRad) {
        if (!finite(dx) || !finite(dy) || !finite(dHeadingRad)) return;
        if (!pendingCorrection) {
            cx = 0;
            cy = 0;
            ch = 0;
        }
        cx += dx;
        cy += dy;
        ch += dHeadingRad;
        pendingCorrection = true;
    }

    /**
     * Hands over the whole pose that the localizer should have instead of {@code pose}, its pose now: the next update
     * moves it by the difference (when fusion is on), so the robot's motion until then stays. It replaces a correction
     * not yet applied. {@code Vision} writes the fused pose back this way. Adding the estimator's correctionX(),
     * correctionY(), and correctionHeading() instead lets the pose drift: a correction that the estimator misses in
     * the odometry's noise would never be repaired. Call it from the OpMode thread.
     *
     * @param pose       the localizer's pose now, {x, y, heading}; it is only read
     * @param x          the x it should have, inches
     * @param y          the y it should have, inches
     * @param headingRad the heading it should have, radians, counterclockwise
     */
    public void writeBack(double[] pose, double x, double y, double headingRad) {
        if (!finite(x) || !finite(y) || !finite(headingRad)) return;
        cx = x - pose[0];
        cy = y - pose[1];
        ch = DeadWheelMath.wrap(headingRad - pose[2]);
        pendingCorrection = true;
    }

    /** Adds the pose at {@code nowMs} to the history. The localizer calls it every update, before {@link #apply}. */
    public void record(double[] pose, double nowMs) {
        if (count > 0 && nowMs < ht[index(count - 1)]) clearHistory(); // the clock went backward: start over
        ht[head] = nowMs;
        hx[head] = pose[0];
        hy[head] = pose[1];
        hh[head] = pose[2];
        head = (head + 1) % HISTORY;
        if (count < HISTORY) count++;
    }

    /**
     * Forgets the pose history (the pose jumped, for example after setPose), so no result measures against it, and
     * drops a handed-over correction not yet applied, which was worked out for the old pose.
     */
    public void clearHistory() {
        count = 0;
        head = 0;
        pendingCorrection = false;
    }

    /**
     * Applies the pending correction ({@link #writeBack} or {@link #addCorrection}) and the pending result ({@link #addMeasurement}) to
     * {@code pose} {x, y, heading} in place, in that order. Returns true when the pose changed. The history moves with
     * the pose, so a later result is measured against the corrected path. {@link #lastResult()} tells what happened to
     * the result, or to the correction when only a correction was pending.
     */
    public boolean apply(double[] pose, double nowMs) {
        boolean moved = false;
        if (pendingCorrection) {
            pendingCorrection = false;
            if (!enabled()) {
                last = Result.OFF;
            } else {
                shift(pose, cx, cy, ch);
                last = Result.APPLIED;
                applied++;
                moved = true;
            }
            if (!pending) return moved;
        }
        return applyMeasurement(pose, nowMs) || moved;
    }

    private boolean applyMeasurement(double[] pose, double nowMs) {
        if (!pending) {
            last = enabled() ? Result.NONE : Result.OFF;
            return false;
        }
        pending = false;
        if (!enabled()) {
            last = Result.OFF;
            return false;
        }
        if (!(mTrust > 0) || !finite(mx) || !finite(my)) {
            last = Result.UNTRUSTED;
            return false;
        }
        double t = Math.min(mt, nowMs);
        if (!finite(t) || nowMs - t > maxFrameAgeMs() || count == 0 || t < ht[index(0)]) {
            last = Result.STALE;
            return false;
        }
        // the localizer's pose when the image was taken
        double ox, oy, oh;
        int i = count - 1;
        while (i > 0 && ht[index(i - 1)] > t) i--;
        int b = index(i);
        if (i == 0 || ht[b] <= t) {
            ox = hx[b];
            oy = hy[b];
            oh = hh[b];
        } else {
            int a = index(i - 1);
            double span = ht[b] - ht[a];
            double f = span > 0 ? (t - ht[a]) / span : 1;
            ox = hx[a] + (hx[b] - hx[a]) * f;
            oy = hy[a] + (hy[b] - hy[a]) * f;
            oh = hh[a] + DeadWheelMath.wrap(hh[b] - hh[a]) * f;
        }
        double trust = Math.min(1.0, mTrust);
        double kxy = gain(odometryXyStdDevIn(), visionXyStdDevIn(), trust);
        double kh = gain(odometryHeadingStdDevDeg(), visionHeadingStdDevDeg(), trust);
        double dx = kxy * (mx - ox);
        double dy = kxy * (my - oy);
        double dh = finite(mh) ? kh * DeadWheelMath.wrap(mh - oh) : 0;
        shift(pose, dx, dy, dh);
        last = Result.APPLIED;
        applied++;
        return true;
    }

    /** Moves the pose and its history by (dx, dy, dh). */
    private void shift(double[] pose, double dx, double dy, double dh) {
        turnedRad += dh;
        pose[0] += dx;
        pose[1] += dy;
        pose[2] = DeadWheelMath.wrap(pose[2] + dh);
        for (int j = 0; j < count; j++) {
            int k = index(j);
            hx[k] += dx;
            hy[k] += dy;
            hh[k] = DeadWheelMath.wrap(hh[k] + dh);
        }
    }

    /**
     * The gain for one result: {@code q / (q + r / trust)}, with q the odometry variance and r the vision variance.
     * 0 when either standard deviation is not a positive number.
     */
    public static double gain(double odometryStdDev, double visionStdDev, double trust) {
        if (!(odometryStdDev > 0) || !(visionStdDev > 0) || !(trust > 0)) return 0;
        double q = odometryStdDev * odometryStdDev;
        double r = visionStdDev * visionStdDev;
        return q / (q + r / Math.min(1.0, trust));
    }

    /** What happened to the last result, for telemetry. */
    public Result lastResult() {
        return last;
    }

    /** How many results and corrections were applied since this correction was made. */
    public int appliedCount() {
        return applied;
    }

    /** How far all corrections together turned the pose, in radians (counterclockwise). The robot itself did not turn. */
    public double turnedRad() {
        return turnedRad;
    }

    private double visionXyStdDevIn() {
        return fromConstants ? RobotConstants.Vision.FUSION_XY_STD_DEV_IN : visionXyStdDevIn;
    }

    private double visionHeadingStdDevDeg() {
        return fromConstants ? RobotConstants.Vision.FUSION_HEADING_STD_DEV_DEG : visionHeadingStdDevDeg;
    }

    private double odometryXyStdDevIn() {
        return fromConstants ? RobotConstants.Vision.FUSION_ODOMETRY_XY_STD_DEV_IN : odometryXyStdDevIn;
    }

    private double odometryHeadingStdDevDeg() {
        return fromConstants ? RobotConstants.Vision.FUSION_ODOMETRY_HEADING_STD_DEV_DEG : odometryHeadingStdDevDeg;
    }

    private double maxFrameAgeMs() {
        return fromConstants ? RobotConstants.Vision.MAX_FRAME_AGE_MS : maxFrameAgeMs;
    }

    /** The ring index of the i-th oldest entry. */
    private int index(int i) {
        return ((head - count + i) % HISTORY + HISTORY) % HISTORY;
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
