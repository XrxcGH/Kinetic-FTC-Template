// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.util;

/**
 * Unit conversions: inches, meters, and millimeters; degrees and radians; and RPM, radians per second, degrees per
 * second, and encoder ticks per second. Kinetic and RobotConstants use inches and degrees; the SDK reports some
 * sensors in meters, millimeters, or radians, and motor velocities in ticks per second.
 *
 * <p>Each method's name says what it takes and what it returns, so {@code Units.mmToInches(d)} reads as it converts.
 */
public final class Units {
    private Units() {
    }

    /** Millimeters in one inch (exact). */
    public static final double MM_PER_INCH = 25.4;
    /** Meters in one inch (exact). */
    public static final double METERS_PER_INCH = 0.0254;
    /** Millimeters in one meter. */
    public static final double MM_PER_METER = 1000.0;
    /** Seconds in one minute. */
    public static final double SECONDS_PER_MINUTE = 60.0;

    // ------------------------------------------------------------------------------------------------ length

    public static double inchesToMeters(double inches) {
        return inches * METERS_PER_INCH;
    }

    public static double metersToInches(double meters) {
        return meters / METERS_PER_INCH;
    }

    public static double inchesToMm(double inches) {
        return inches * MM_PER_INCH;
    }

    public static double mmToInches(double mm) {
        return mm / MM_PER_INCH;
    }

    public static double metersToMm(double meters) {
        return meters * MM_PER_METER;
    }

    public static double mmToMeters(double mm) {
        return mm / MM_PER_METER;
    }

    // ------------------------------------------------------------------------------------------------ angle

    public static double degreesToRadians(double degrees) {
        return Math.toRadians(degrees);
    }

    public static double radiansToDegrees(double radians) {
        return Math.toDegrees(radians);
    }

    /** {@code degrees} wrapped into (−180, 180]. */
    public static double wrapDegrees(double degrees) {
        double a = degrees % 360.0;
        if (a > 180.0) a -= 360.0;
        else if (a <= -180.0) a += 360.0;
        return a;
    }

    /** {@code radians} wrapped into (−π, π]. */
    public static double wrapRadians(double radians) {
        double twoPi = 2 * Math.PI;
        double a = radians % twoPi;
        if (a > Math.PI) a -= twoPi;
        else if (a <= -Math.PI) a += twoPi;
        return a;
    }

    // ------------------------------------------------------------------------------------------------ rotation speed

    public static double rpmToRadiansPerSecond(double rpm) {
        return rpm * 2 * Math.PI / SECONDS_PER_MINUTE;
    }

    public static double radiansPerSecondToRpm(double radiansPerSecond) {
        return radiansPerSecond * SECONDS_PER_MINUTE / (2 * Math.PI);
    }

    public static double rpmToDegreesPerSecond(double rpm) {
        return rpm * 360.0 / SECONDS_PER_MINUTE;
    }

    public static double degreesPerSecondToRpm(double degreesPerSecond) {
        return degreesPerSecond * SECONDS_PER_MINUTE / 360.0;
    }

    /** RPM of a shaft to its encoder's ticks per second ({@code DcMotorEx.setVelocity} takes ticks per second). */
    public static double rpmToTicksPerSecond(double rpm, double ticksPerRev) {
        return rpm * ticksPerRev / SECONDS_PER_MINUTE;
    }

    /** Encoder ticks per second ({@code DcMotorEx.getVelocity}) to RPM of the shaft the encoder counts. */
    public static double ticksPerSecondToRpm(double ticksPerSecond, double ticksPerRev) {
        return ticksPerSecond * SECONDS_PER_MINUTE / ticksPerRev;
    }

    // ------------------------------------------------------------------------------------------------ wheels

    /**
     * Inches a wheel rolls per encoder tick: π · wheel diameter (in) / (ticks per revolution · gear ratio), with the
     * gear ratio as motor output turns per wheel turn (RobotConstants.Drive.GEAR_RATIO's meaning, and the Kinetic
     * project's robot.motor.gearRatio): 1 for direct drive, above 1 when geared down.
     */
    public static double inchesPerTick(double wheelDiameterIn, double ticksPerRev, double gearRatio) {
        return Math.PI * wheelDiameterIn / (ticksPerRev * gearRatio);
    }

    /** Ticks per second of a motor whose wheel rolls at {@code inchesPerSecond} (same gear ratio meaning). */
    public static double inchesPerSecondToTicksPerSecond(double inchesPerSecond, double wheelDiameterIn,
            double ticksPerRev, double gearRatio) {
        return inchesPerSecond / inchesPerTick(wheelDiameterIn, ticksPerRev, gearRatio);
    }
}
