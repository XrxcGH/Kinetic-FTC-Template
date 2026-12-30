// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.drive;

/**
 * The drive's hardware, behind an interface so {@link MecanumDrive} and {@link TankDrive} run the same on the robot
 * ({@link DriveIOHardware}) and in unit tests (a fake). Wheel order everywhere: front left, front right, back left,
 * back right (the order Kinetic's {@code KineticMecanum} uses). A tank drive uses front left and front right as each
 * side's motor, and back left and back right as an optional second pair.
 *
 * <p>Positive power must drive each wheel forward: set the motor directions in {@code RobotConstants.Drive} so that
 * power 1 on all four wheels drives the robot straight forward.
 */
public interface DriveIO {
    /** Index of the front left wheel in power and velocity arrays. */
    int FRONT_LEFT = 0;
    /** Index of the front right wheel. */
    int FRONT_RIGHT = 1;
    /** Index of the back left wheel. */
    int BACK_LEFT = 2;
    /** Index of the back right wheel. */
    int BACK_RIGHT = 3;

    /** Sets the four motor powers, each from -1 to 1. */
    void setPowers(double frontLeft, double frontRight, double backLeft, double backRight);

    /**
     * Reads the four wheel velocities in encoder ticks per second into {@code out} (length 4 or more), in wheel order.
     * A wheel with no encoder reads 0, and a wheel whose hub does not answer "not a number".
     */
    void readVelocities(double[] out);

    /** The battery voltage in volts, or NaN when no reading is available. */
    double batteryVolts();
}
