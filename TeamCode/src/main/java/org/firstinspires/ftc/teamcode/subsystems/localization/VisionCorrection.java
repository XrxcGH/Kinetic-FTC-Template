package org.firstinspires.ftc.teamcode.subsystems.localization;

import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * An optional pose correction from vision: nudges the localizer's pose toward an AprilTag (or other) field pose,
 * weighted by how much each source is trusted. Off by default: it does nothing until
 * {@code RobotConstants.Vision.FUSION_ENABLED} is true and something calls {@link #addMeasurement}.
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
 */
public final class VisionCorrection {
    /**
     * Odometry position standard deviation (inches) used until RobotConstants has one: how far the localizer may have
     * drifted between vision results. Larger trusts vision more.
     */
    public static final double DEFAULT_ODOMETRY_XY_STD_DEV_IN = 1.0;
    /** Odometry heading standard deviation (degrees) used until RobotConstants has one. */
    public static final double DEFAULT_ODOMETRY_HEADING_STD_DEV_DEG = 2.0;
    /** Pose history length, in updates (more than a second at a typical loop rate). */
    public static final int HISTORY = 128;

    /** Why the last result was or was not applied. */
    public enum Result {
        /** Pose fusion is off. */
        OFF,
        /** No result arrived since the last update. */
        NONE,
        /** The result was applied. */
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

    private Result last = Result.NONE;
    private int applied;

    /** A correction that reads {@code RobotConstants.Vision} on every update, so tuning takes effect at once. */
    public VisionCorrection() {
        fromConstants = true;
        enabled = false;
        visionXyStdDevIn = visionHeadingStdDevDeg = maxFrameAgeMs = 0;
        odometryXyStdDevIn = DEFAULT_ODOMETRY_XY_STD_DEV_IN;
        odometryHeadingStdDevDeg = DEFAULT_ODOMETRY_HEADING_STD_DEV_DEG;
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

    /** The clock the timestamps use: milliseconds from {@code System.nanoTime()}. */
    public static double nowMs() {
        return System.nanoTime() / 1e6;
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

    /** Forgets the pose history (the pose jumped, for example after setPose), so no result measures against it. */
    public void clearHistory() {
        count = 0;
        head = 0;
    }

    /**
     * Applies the pending result to {@code pose} {x, y, heading} in place. Returns true when the pose changed. The
     * history moves with the pose, so a later result is measured against the corrected path.
     */
    public boolean apply(double[] pose, double nowMs) {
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
        double kxy = gain(odometryXyStdDevIn, visionXyStdDevIn(), trust);
        double kh = gain(odometryHeadingStdDevDeg, visionHeadingStdDevDeg(), trust);
        double dx = kxy * (mx - ox);
        double dy = kxy * (my - oy);
        double dh = finite(mh) ? kh * DeadWheelMath.wrap(mh - oh) : 0;
        pose[0] += dx;
        pose[1] += dy;
        pose[2] = DeadWheelMath.wrap(pose[2] + dh);
        for (int j = 0; j < count; j++) {
            int k = index(j);
            hx[k] += dx;
            hy[k] += dy;
            hh[k] = DeadWheelMath.wrap(hh[k] + dh);
        }
        last = Result.APPLIED;
        applied++;
        return true;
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

    /** How many results were applied since this correction was made. */
    public int appliedCount() {
        return applied;
    }

    private double visionXyStdDevIn() {
        return fromConstants ? RobotConstants.Vision.FUSION_XY_STD_DEV_IN : visionXyStdDevIn;
    }

    private double visionHeadingStdDevDeg() {
        return fromConstants ? RobotConstants.Vision.FUSION_HEADING_STD_DEV_DEG : visionHeadingStdDevDeg;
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
