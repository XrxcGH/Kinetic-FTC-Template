// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.localization;

/**
 * The robot's heading on the field from the hub IMU: the IMU's own angle plus an offset, because the IMU's zero is where
 * the robot happened to face. It needs no wheels, so a driver keeps field-centric driving when an encoder fails. No
 * hardware here.
 */
final class ImuHeading {
    private boolean known;
    /** The IMU's own angle in the last read (radians). */
    private double seen;
    private double offset;

    /** How far the robot turned since the last read (radians); 0 before the first one. "Not a number" stays that. */
    double turnedTo(double imuRad) {
        return DeadWheelMath.wrap(imuRad - (known ? seen : imuRad));
    }

    /** Takes a new IMU angle and returns the field heading; the first read counts as {@code poseHeading}. */
    double read(double imuRad, double poseHeading) {
        if (!known) offset = DeadWheelMath.wrap(poseHeading - imuRad);
        known = true;
        seen = imuRad;
        return DeadWheelMath.wrap(imuRad + offset);
    }

    /** The robot faces this way now (the pose was set, or a camera corrected it). */
    void set(double headingRad) {
        if (known) offset = DeadWheelMath.wrap(headingRad - seen);
    }

    /** The next read counts as the pose's heading. */
    void forget() {
        known = false;
    }
}
