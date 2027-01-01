// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.vision;

/**
 * A camera that finds AprilTags and works out the robot's field pose from them. {@link Vision} reads one through this
 * interface, so the same code runs with a Limelight 3A ({@link LimelightVisionIO}), a USB webcam and the SDK's AprilTag
 * code ({@link WebcamAprilTagVisionIO}), or a fake in unit tests.
 *
 * <p>Each loop {@link Vision} calls {@link #setRobotHeading} and then {@link #updateInputs} once, and everything else
 * reads the {@link Inputs}. The camera's own work (finding tags, the pose math) runs on the camera's threads; an IO
 * only copies the newest result into the inputs.
 */
public interface VisionIO {
    /** The most tag ids one loop keeps; extra tags still count in {@link Inputs#tagCount}. */
    int MAX_TAGS = 16;

    /**
     * Everything one camera reports in one loop. Public fields, filled in place by {@link #updateInputs}: no allocation
     * per loop (the arrays are made once). Lengths are inches and angles radians unless a name says otherwise.
     */
    final class Inputs {
        /** True while the camera answers (a Limelight that sends results, a webcam that is streaming). */
        public boolean connected;
        /**
         * One word for the app's vision card: STARTING, OK, NO_TAGS, STALE, DISCONNECTED, STOPPED, or ERROR. A Limelight
         * also says NO_HEADING: it sees tags, but it does not take the robot's heading, so there is no pose. And
         * OTHER_PIPELINE: it did not switch to {@code RobotConstants.Vision.PIPELINE} yet, so its pictures are not used.
         */
        public String status = "STARTING";
        /** True when the camera sees at least one tag in its newest result. */
        public boolean valid;
        /** True when the newest result has a new picture, which counts once: not the one already read. */
        public boolean fresh;

        /** The ids of the tags in view; only the first {@link #tagIdCount} entries are set. */
        public final int[] tagIds = new int[MAX_TAGS];
        /** How many entries of {@link #tagIds} are set (at most {@link #MAX_TAGS}). */
        public int tagIdCount;
        /** How many tags are in view, which can be more than {@link #tagIdCount}. */
        public int tagCount;

        /** The target's horizontal offset in degrees, positive to the right; NaN when the camera does not give it. */
        public double txDeg = Double.NaN;
        /** The target's vertical offset in degrees, positive up; NaN when the camera does not give it. */
        public double tyDeg = Double.NaN;
        /** The target's area in percent of the image; NaN when the camera does not give it. */
        public double taPct = Double.NaN;

        /** True when {@link #x}, {@link #y}, and {@link #headingRad} hold a robot pose from this result. */
        public boolean hasPose;
        /** The robot's field x in inches, in {@link #frame}. */
        public double x;
        /** The robot's field y in inches, in {@link #frame}. */
        public double y;
        /** The robot's field heading in radians, counterclockwise, in {@link #frame}. */
        public double headingRad;
        /** False when {@link #headingRad} is only the heading that the robot gave the camera, so it says nothing new. */
        public boolean headingMeasured = true;
        /** The field frame of the pose: "ftc" (field center origin), the frame both cameras report in. */
        public String frame = "ftc";
        /** How many tags the pose is based on. */
        public int poseTagCount;
        /** The average distance from the robot to the tags behind the pose, in inches; NaN when unknown. */
        public double avgRangeIn = Double.NaN;
        /**
         * The camera's own trust in the pose: standard deviations of x and y (inches) and heading (radians); NaN when
         * the camera does not give them.
         */
        public final double[] stdDevs = {Double.NaN, Double.NaN, Double.NaN};

        /** When the image was taken, on the {@code System.nanoTime()} clock; 0 before the first result. */
        public long captureNanos;
        /** How old the result is now, in milliseconds (capture, processing, and waiting); NaN before a result. */
        public double captureAgeMs = Double.NaN;
        /** The camera's processing time in milliseconds (capture to result); NaN when unknown. */
        public double latencyMs = Double.NaN;
        /** The camera's active pipeline index; -1 when the camera has no pipelines (a webcam). */
        public int pipeline = -1;

        /** Clears everything the newest result gives (tags, offsets, and pose); keeps the camera health readings. */
        public void clearTarget() {
            valid = false;
            tagIdCount = 0;
            tagCount = 0;
            txDeg = Double.NaN;
            tyDeg = Double.NaN;
            taPct = Double.NaN;
            hasPose = false;
            poseTagCount = 0;
            avgRangeIn = Double.NaN;
            stdDevs[0] = Double.NaN;
            stdDevs[1] = Double.NaN;
            stdDevs[2] = Double.NaN;
        }

        /** Adds one tag id; ids past {@link #MAX_TAGS} only count. */
        public void addTag(int id) {
            if (tagIdCount < MAX_TAGS) tagIds[tagIdCount++] = id;
            tagCount++;
        }
    }

    /**
     * Gives the camera the robot's heading before {@link #updateInputs}: the field heading in degrees,
     * counterclockwise, in the FTC field frame. A Limelight needs it for its MegaTag2 pose; a webcam ignores it. "Not a
     * number" means that nobody knows the heading: the camera then measures it from the tags too.
     */
    void setRobotHeading(double ftcHeadingDeg);

    /** Copies the camera's newest result into {@code inputs} (called once per loop). */
    void updateInputs(Inputs inputs);

    /** Stops the camera (at the end of the OpMode). */
    void stop();
}
