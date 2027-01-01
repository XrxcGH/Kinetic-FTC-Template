// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.drive;

/** A {@link DriveIO} for unit tests: records the powers it is given and reports the velocities and voltage set here. */
public final class FakeDriveIO implements DriveIO {
    /** The last powers set, in wheel order. */
    public final double[] powers = new double[4];
    /** The velocities {@link #readVelocities} reports (ticks/s), in wheel order. */
    public final double[] velocities = new double[4];
    /** The voltage {@link #batteryVolts} reports. */
    public double volts = 12.5;
    /** How many times {@link #setPowers} was called. */
    public int writes;
    /** How many times {@link #batteryVolts} was called. */
    public int batteryReads;

    @Override
    public void setPowers(double frontLeft, double frontRight, double backLeft, double backRight) {
        powers[FRONT_LEFT] = frontLeft;
        powers[FRONT_RIGHT] = frontRight;
        powers[BACK_LEFT] = backLeft;
        powers[BACK_RIGHT] = backRight;
        writes++;
    }

    @Override
    public void readVelocities(double[] out) {
        System.arraycopy(velocities, 0, out, 0, 4);
    }

    @Override
    public double batteryVolts() {
        batteryReads++;
        return volts;
    }
}
