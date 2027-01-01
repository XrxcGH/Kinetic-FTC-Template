// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.kinetic.auto.KineticDrivetrain;

/**
 * The robot's drive, whatever the drivetrain: {@link MecanumDrive} for {@code mecanum} and {@code xdrive}, and
 * {@link TankDrive} for {@code tank}. The Auto Builder project's {@code robot.drivetrain} (kinetic.project.json) picks
 * one ({@code hardware.Backends}); {@code Robot}, TeleOp, and the autos use only this interface, so changing the
 * drivetrain is that one project setting.
 *
 * <p>It is also the {@link KineticDrivetrain} the Auto Builder's autos drive through. Conventions: forward is positive,
 * left is positive, and turning counter-clockwise is positive (the Kinetic convention).
 *
 * <p>Which mode TeleOp drives in, and which heading counts as field "forward", come from the Kinetic library
 * ({@code Kinetic.driveMode}, {@code Kinetic.toggleDriveMode}, {@code Kinetic.resetHeading}, and
 * {@code Kinetic.driveHeading}); TeleOpMain asks for them and calls {@link #drive} or {@link #driveFieldCentric}.
 */
public interface Drive extends KineticDrivetrain {
    /** The Kinetic topic group every drive publishes under. */
    String TOPIC_NAME = "Drive";

    /**
     * Drives robot-centric from stick values, each from -1 to 1: {@code forward} (positive forward), {@code left}
     * (positive left; a tank drive ignores it), and {@code turn} (positive counter-clockwise), with slow mode while
     * {@code slow} is true.
     */
    void drive(double forward, double left, double turn, boolean slow);

    /**
     * Drives field-centric: as {@link #drive}, but {@code forward} and {@code left} are relative to the field.
     * {@code fieldHeadingRad} is the robot's heading relative to field "forward" ({@code Kinetic.driveHeading}'s
     * value). A drive that cannot move sideways (tank) drives robot-centric instead.
     */
    void driveFieldCentric(double forward, double left, double turn, boolean slow, double fieldHeadingRad);

    /** Stops every wheel. */
    void stop();

    /**
     * The motion the last motor powers ask for, into {@code out}: {forward, left, turn} in inches and radians per second,
     * from the project's top wheel speed. A power too small to move the robot counts as none.
     */
    void askedMotion(double[] out);

    /**
     * The same, made smaller by how much slower the wheels really turned in the last {@link #update()}: 0 when they stand
     * still against a wall. The direction always comes from the powers, because an encoder on the wrong port gives a wrong
     * one. False when it is not known, because not every driven wheel has counted yet (its encoder may not be plugged in)
     * or the wheel facts are not usable.
     */
    boolean measuredMotion(double[] out);

    /** Call once per loop, after driving: reads the wheels and publishes the drive's Kinetic topics. */
    void update();
}
