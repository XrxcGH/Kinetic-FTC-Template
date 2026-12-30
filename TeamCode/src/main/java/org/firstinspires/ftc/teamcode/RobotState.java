// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

/**
 * What the robot knows about itself this loop, in one place for the OpModes, the lights, and telemetry: the pose and
 * where it came from, the alliance, the held game pieces when known, and the mode. Robot fills it once per loop at the
 * end of {@link Robot#update()}; read it, and do not set it.
 *
 * <p>Plain public fields, filled in place: no allocation per loop.
 */
public final class RobotState {
    /** Where the pose came from this loop. */
    public enum PoseSource {
        /** The localizer's odometry alone. */
        ODOMETRY,
        /** The localizer's odometry with an AprilTag fix applied this loop (pose fusion on). */
        TAG_FIX
    }

    /** What the robot is doing. */
    public enum Mode {
        /** Built, waiting for START; no mechanism moves. */
        INIT,
        /** Running an autonomous. */
        AUTO,
        /** Running a TeleOp. */
        TELEOP,
        /** The OpMode ended. */
        STOPPED
    }

    /** The localizer's x, in inches, in the localizer's frame. */
    public double x;
    /** The localizer's y, in inches, in the localizer's frame. */
    public double y;
    /** The localizer's heading, in radians, counterclockwise positive. */
    public double headingRad;
    /** Where {@link #x}, {@link #y}, and {@link #headingRad} came from this loop. */
    public PoseSource poseSource = PoseSource.ODOMETRY;
    /**
     * The pose estimator's decision on the newest camera pose: {@code KineticPoseEstimator.ACCEPTED} or the reason it
     * was refused ({@code KineticPoseEstimator.reasonName} names it); -1 before the first pose or with vision off.
     */
    public int visionDecision = -1;
    /**
     * The alliance: the match-wide alliance ({@code Kinetic.alliance()}: a pick in INIT, the app's alliance chip, or
     * the alliance an auto ran for, which TeleOp keeps), or {@code RobotConstants.Field.ALLIANCE} while none is known.
     */
    public RobotConstants.Alliance alliance = RobotConstants.Field.ALLIANCE;
    /** True when the robot can tell how many game pieces it holds (an enabled intake with a sensor). */
    public boolean heldKnown;
    /** Game pieces held; 0 when not known (check {@link #heldKnown}). */
    public int heldCount;
    /** What the robot is doing. */
    public Mode mode = Mode.INIT;
    /** The superstructure's state. */
    public Superstructure.State superstructure = Superstructure.State.IDLE;

    /** True on the red alliance. */
    public boolean isRed() {
        return alliance == RobotConstants.Alliance.RED;
    }

    /** True when the robot holds at least one game piece and knows it. */
    public boolean holdsPiece() {
        return heldKnown && heldCount > 0;
    }

    /** Sets the alliance from "red" or "blue" (any case), as the Kinetic library names it; else no change. */
    public void alliance(String redOrBlue) {
        if ("red".equalsIgnoreCase(redOrBlue)) alliance = RobotConstants.Alliance.RED;
        else if ("blue".equalsIgnoreCase(redOrBlue)) alliance = RobotConstants.Alliance.BLUE;
    }

    /**
     * Reads the alliance from the match-wide alliance, {@code Kinetic.alliance()} ("red", "blue", or null while none is
     * known); {@code RobotConstants.Field.ALLIANCE} when it is null. Robot calls it once per loop.
     */
    void readAlliance(String matchWide) {
        if (matchWide == null) alliance = RobotConstants.Field.ALLIANCE;
        else alliance(matchWide);
    }
}
