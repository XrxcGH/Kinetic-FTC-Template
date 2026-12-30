// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

/**
 * Carries the robot's pose from the end of the Auto to the start of TeleOp, so field-centric "forward" and the pose
 * are right from TeleOp's first loop. The Auto saves the localizer's pose when it stops ({@code AutoMain.onStop()});
 * TeleOp reads it at INIT and, when it is fresh, sets it as soon as the sensor is ready ({@code TeleOpMain}). Without a
 * fresh pose (TeleOp alone, or a long wait after the Auto), TeleOp makes the robot's heading at START "forward" instead, as the
 * driver's reset heading button does.
 *
 * <p>A static field, not a file: it lasts as long as the Robot Controller app, which runs both OpModes of a match, and
 * it needs no storage on the robot (the simulator runs it too). Restarting the app forgets it. The pose is in the
 * localizer's frame (inches, radians), the Auto Builder project's frame the autos set it in.
 */
public final class PoseHandoff {
    /**
     * The oldest pose TeleOp takes, in seconds after the Auto stopped. In a match TeleOp starts INIT within the
     * transition period (8 s), so this leaves room for a slow start without trusting a pose from an earlier run.
     */
    public static final double MAX_AGE_S = 30.0;

    private static final Object LOCK = new Object();
    private static boolean saved;
    private static double savedX;
    private static double savedY;
    private static double savedHeadingRad;
    private static double savedAtS;

    private PoseHandoff() {
    }

    /** Saves the pose (inches, radians) at {@code nowS} seconds; a pose that is not a number forgets the last one. */
    public static void save(double x, double y, double headingRad, double nowS) {
        synchronized (LOCK) {
            saved = finite(x) && finite(y) && finite(headingRad) && finite(nowS);
            savedX = x;
            savedY = y;
            savedHeadingRad = headingRad;
            savedAtS = nowS;
        }
    }

    /**
     * The robot was moved during an INIT that ended without START: keeps its pose now for the next INIT, as old as before.
     * Does nothing when no pose is saved.
     */
    public static void moved(double x, double y, double headingRad) {
        synchronized (LOCK) {
            if (saved) save(x, y, headingRad, savedAtS);
        }
    }

    /**
     * Writes the saved pose {x, y, headingRad} into {@code out[0..2]} and returns true when one was saved at most
     * {@link #MAX_AGE_S} seconds before {@code nowS}; else forgets it, returns false, and leaves {@code out} alone. A
     * fresh pose stays saved until {@link #clear()}, so a driver can press INIT twice. TeleOp clears it at START, so a
     * later TeleOp never reuses it.
     */
    public static boolean take(double nowS, double[] out) {
        synchronized (LOCK) {
            boolean fresh = saved && out != null && out.length > 2 && finite(nowS) && nowS >= savedAtS
                    && nowS - savedAtS <= MAX_AGE_S;
            if (fresh) {
                out[0] = savedX;
                out[1] = savedY;
                out[2] = savedHeadingRad;
            }
            saved &= fresh;
            return fresh;
        }
    }

    /** Forgets the saved pose: a TeleOp that starts, or an Auto that never started one. */
    public static void clear() {
        synchronized (LOCK) {
            saved = false;
        }
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
