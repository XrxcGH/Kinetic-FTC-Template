// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.vision;

/**
 * A camera for unit tests: stage what it sees with {@link #see} or {@link #seeNothing}, and the next
 * {@link #updateInputs} reports it as a fresh result; later loops report the same result as not fresh, as a real
 * camera does between frames. Records the heading it was given and how often it was read.
 */
final class FakeVisionIO implements VisionIO {
    int reads;
    boolean stopped;
    double lastHeadingDeg = Double.NaN;
    RuntimeException failure;
    /** A status word the camera reports instead of its own, or null. */
    String status;
    /** False: the pose's heading is the one that the robot gave the camera, as a Limelight does. */
    boolean headingMeasured = true;

    private boolean staged;
    private boolean sees;
    private boolean pose;
    private double x, y, heading, rangeIn;
    private int[] ids = new int[0];
    private long captureNanos;

    /** The next frame sees {@code ids} and gives the robot pose (FTC frame, inches and radians), taken at a time. */
    FakeVisionIO see(double x, double y, double headingRad, long captureNanos, double rangeIn, int... ids) {
        staged = true;
        sees = true;
        pose = true;
        this.x = x;
        this.y = y;
        this.heading = headingRad;
        this.captureNanos = captureNanos;
        this.rangeIn = rangeIn;
        this.ids = ids;
        return this;
    }

    /** The next frame sees tags but no pose (tags the library does not place on the field). */
    FakeVisionIO seeTagsOnly(long captureNanos, int... ids) {
        see(Double.NaN, Double.NaN, Double.NaN, captureNanos, Double.NaN, ids);
        pose = false;
        return this;
    }

    /** The next frame sees no tag. */
    FakeVisionIO seeNothing(long captureNanos) {
        staged = true;
        sees = false;
        pose = false;
        this.captureNanos = captureNanos;
        ids = new int[0];
        return this;
    }

    @Override
    public void setRobotHeading(double ftcHeadingDeg) {
        lastHeadingDeg = ftcHeadingDeg;
    }

    @Override
    public void updateInputs(Inputs inputs) {
        reads++;
        if (failure != null) throw failure;
        inputs.connected = true;
        inputs.pipeline = 0;
        if (status != null) inputs.status = status;
        if (!staged) {
            inputs.fresh = false;
            return;
        }
        staged = false;
        inputs.fresh = true;
        inputs.clearTarget();
        for (int id : ids) inputs.addTag(id);
        inputs.valid = sees && ids.length > 0;
        inputs.captureNanos = captureNanos;
        inputs.captureAgeMs = 0;
        inputs.latencyMs = 20;
        if (inputs.valid) {
            inputs.txDeg = 1.5;
            inputs.tyDeg = -2.5;
            inputs.taPct = 0.8;
        }
        if (pose && inputs.valid) {
            inputs.hasPose = true;
            inputs.x = x;
            inputs.y = y;
            inputs.headingRad = heading;
            inputs.headingMeasured = headingMeasured;
            inputs.frame = "ftc";
            inputs.poseTagCount = ids.length;
            inputs.avgRangeIn = rangeIn;
        }
        inputs.status = inputs.valid ? "OK" : "NO_TAGS";
    }

    @Override
    public void stop() {
        stopped = true;
    }
}
