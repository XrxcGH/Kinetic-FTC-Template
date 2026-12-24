package org.firstinspires.ftc.teamcode.subsystems.localization;

import com.kinetic.auto.KineticDrivetrains;

/**
 * Tracks where the robot is on the field. Build one with {@link Localizers#create}, which picks the implementation
 * {@code RobotConstants.Localizer.TYPE} names.
 *
 * <p>Units and frame, the same for every implementation: x and y in inches, heading in radians, counterclockwise
 * positive, of the tracking center (the point the pod offsets are measured from). The robot frame is x forward and y
 * left. The field frame is whichever one the last {@link #setPose} used; Robot starts it at the auto's starting pose.
 *
 * <p>Each loop: call {@link #update()} once (it reads the hardware once), then read {@link #pose()} and
 * {@link #velocity()} as often as needed, and call {@link #publish()} to send them to the Kinetic app.
 */
public interface Localizer {
    /** Reads the sensors once and updates the pose and velocity. Call it once per loop, before anything reads them. */
    void update();

    /**
     * The pose at the last {@link #update()}: {x, y, heading}. The array is updated in place and must not be changed;
     * copy it to keep a value.
     */
    double[] pose();

    /**
     * The field-relative velocity at the last {@link #update()}: {vx, vy, omega} in inches per second and radians per
     * second. The array is updated in place and must not be changed.
     */
    double[] velocity();

    /** Moves the pose to (x, y, heading) without moving the robot, for example to the auto's starting pose. */
    void setPose(double x, double y, double headingRad);

    /** Same as {@code setPose(0, 0, 0)}. */
    void reset();

    /** The {@code RobotConstants.Localizer.TYPE} id this localizer implements, for example {@code pinpoint}. */
    String type();

    /** One short line for telemetry: the device's state, for example "READY", or why the pose is lost. */
    String status();

    /**
     * True while the pose cannot be trusted: the sensor stopped answering, gives impossible numbers, or stands still
     * while the wheels roll. {@link #pose()} then keeps the last good pose, and the {@link #asPoseSource()} view gives
     * "not a number", on which the auto runner stops the drive. It stays true, even when the sensor answers again,
     * until {@link #setPose} says where the robot is.
     */
    boolean poseLost();

    /** True while the heading cannot be trusted, so TeleOp must not drive field-centric. */
    boolean headingLost();

    /**
     * How fast the drive wheels roll (inches per second), so a pose that stands still meanwhile is noticed. Robot calls
     * it every loop of an auto. In TeleOp it does not: a driver may push against a wall with spinning wheels.
     */
    void wheelSpeed(double inPerS);

    /** The vision pose correction this localizer applies in {@link #update()}; off unless pose fusion is on. */
    VisionCorrection visionCorrection();

    /**
     * A {@link KineticDrivetrains.PoseSource} view for {@code KineticDrivetrains.mecanum} and the auto runner. Its
     * {@code pose()} returns a copy, and reads the sensors itself when nothing called {@link #update()} since its last
     * read, so an auto never follows a frozen pose.
     */
    KineticDrivetrains.PoseSource asPoseSource();

    /**
     * Sends the pose and velocity to the app through {@code Kinetic.odometry("Robot")}: "Field/Robot",
     * "Robot/Velocity", and "Robot/HeadingDeg". Call it once per loop, after {@link #update()}.
     */
    void publish();
}
