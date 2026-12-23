package org.firstinspires.ftc.teamcode.subsystems.localization;

import com.kinetic.Kinetic;
import com.kinetic.KineticOdometry;
import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticDrivetrains;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.Resolved;

/**
 * Builds the localizer {@code RobotConstants.Localizer.TYPE} names, and holds what every localizer shares: the
 * {@link Base} class (pose, velocity, vision correction, the pose source view, and publishing) and the two small
 * hardware views the encoder localizers read through ({@link Encoder} and {@link HeadingSensor}), which the unit
 * tests replace with fakes.
 *
 * <p>The type ids are the ones Kinetic's Drive Tuning uses for a localizer, so it reads this setting with no table.
 */
public final class Localizers {
    /** goBILDA Pinpoint: two pods and its own IMU ({@link PinpointLocalizer}). The default. */
    public static final String PINPOINT = "pinpoint";
    /** SparkFun Optical Tracking Odometry Sensor ({@link OtosLocalizer}). */
    public static final String OTOS = "otos";
    /** Two parallel dead wheels and one perpendicular dead wheel ({@link ThreeDeadWheelLocalizer}). */
    public static final String DEAD_WHEELS_3 = "deadWheels3";
    /** One parallel dead wheel, one perpendicular dead wheel, and the hub IMU ({@link TwoDeadWheelLocalizer}). */
    public static final String DEAD_WHEELS_2 = "deadWheels2";
    /** The drive motors' own encoders and the hub IMU ({@link DriveEncoderLocalizer}): no odometry sensor needed. */
    public static final String DRIVE_ENCODERS = "driveEncoders";
    /** Every type id {@link #create(HardwareMap, String)} accepts. */
    public static final String[] TYPES = {PINPOINT, OTOS, DEAD_WHEELS_3, DEAD_WHEELS_2, DRIVE_ENCODERS};

    /** The name the pose is published under: "Field/Robot", "Robot/Velocity", and "Robot/HeadingDeg". */
    public static final String ODOMETRY_NAME = "Robot";

    private Localizers() {
    }

    /** The localizer {@code RobotConstants.Localizer.TYPE} names, built from {@code RobotConstants}. Call it at INIT. */
    public static Localizer create(HardwareMap hardwareMap) {
        return create(hardwareMap, RobotConstants.Localizer.TYPE);
    }

    /**
     * The localizer for a type id, built from {@code RobotConstants}, with the ticks {@code RobotConstants}
     * resolves to ({@link Resolved#fromConstants()}). Call it at INIT, with the robot still: the Pinpoint, OTOS, and
     * hub IMU calibrate their gyros when built.
     *
     * @throws IllegalArgumentException for an id not in {@link #TYPES} (ids are case-sensitive)
     */
    public static Localizer create(HardwareMap hardwareMap, String type) {
        return create(hardwareMap, type, null);
    }

    /**
     * As above, with these resolved ticks (the robot passes its setup's; null uses
     * {@link Resolved#fromConstants()}). The drive encoders' wheel math comes from the Auto Builder project, as the
     * drive's does.
     *
     * @throws IllegalArgumentException for an id not in {@link #TYPES} (ids are case-sensitive)
     */
    public static Localizer create(HardwareMap hardwareMap, String type, Resolved resolved) {
        if (PINPOINT.equals(type)) return new PinpointLocalizer(hardwareMap, resolved);
        if (OTOS.equals(type)) return new OtosLocalizer(hardwareMap);
        if (DEAD_WHEELS_3.equals(type)) return new ThreeDeadWheelLocalizer(hardwareMap, resolved);
        if (DEAD_WHEELS_2.equals(type)) return new TwoDeadWheelLocalizer(hardwareMap, resolved);
        if (DRIVE_ENCODERS.equals(type)) {
            return new DriveEncoderLocalizer(hardwareMap, KineticAuto.project(), resolved);
        }
        throw new IllegalArgumentException("RobotConstants.Localizer.TYPE is \"" + type
                + "\"; use pinpoint, otos, deadWheels3, deadWheels2, or driveEncoders.");
    }

    // ------------------------------------------------------------------------------------------------ hardware views

    /** A wheel's encoder, counted positive when it rolls forward (a perpendicular dead wheel: left). */
    public interface Encoder {
        /** Position, in ticks. */
        double position();

        /** Velocity, in ticks per second. */
        double velocity();
    }

    /** The robot's heading from a gyro. */
    public interface HeadingSensor {
        /** Heading in radians, counterclockwise positive. */
        double headingRad();
    }

    /**
     * An encoder read through a motor port. The SDK flips a motor's encoder with the motor's direction, so that is
     * undone first: the drive's motor directions never change a dead wheel, and {@code direction} alone decides it
     * (REVERSE when the encoder counts down while rolling forward or left).
     */
    public static Encoder motorEncoder(final DcMotorEx motor, final DcMotorSimple.Direction direction) {
        return new Encoder() {
            private double sign() {
                double raw = motor.getDirection() == DcMotorSimple.Direction.REVERSE ? -1 : 1;
                return direction == DcMotorSimple.Direction.REVERSE ? -raw : raw;
            }

            @Override
            public double position() {
                return sign() * motor.getCurrentPosition();
            }

            @Override
            public double velocity() {
                return sign() * motor.getVelocity();
            }
        };
    }

    /**
     * The hub IMU named {@code RobotConstants.Hardware.IMU}, mounted as {@code RobotConstants.Localizer.IMU_LOGO_FACING}
     * and {@code IMU_USB_FACING} say, with its yaw reset to zero.
     *
     * @throws IllegalArgumentException when the logo and USB facings are the same or opposite
     */
    public static HeadingSensor hubImu(HardwareMap hardwareMap) {
        final IMU imu = hardwareMap.get(IMU.class, RobotConstants.Hardware.IMU);
        RevHubOrientationOnRobot orientation;
        try {
            orientation = new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.valueOf(RobotConstants.Localizer.IMU_LOGO_FACING.name()),
                    RevHubOrientationOnRobot.UsbFacingDirection.valueOf(RobotConstants.Localizer.IMU_USB_FACING.name()));
        } catch (IllegalArgumentException e) {
            throw new IllegalArgumentException("RobotConstants.Localizer.IMU_LOGO_FACING ("
                    + RobotConstants.Localizer.IMU_LOGO_FACING + ") and IMU_USB_FACING ("
                    + RobotConstants.Localizer.IMU_USB_FACING + ") must be at right angles to each other.", e);
        }
        imu.initialize(new IMU.Parameters(orientation));
        imu.resetYaw();
        return new HeadingSensor() {
            @Override
            public double headingRad() {
                return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            }
        };
    }

    // ------------------------------------------------------------------------------------------------ Base

    /**
     * What every localizer shares. A subclass reads its sensors in {@link #read(double)}, filling {@link #pose} and
     * {@link #velocity}, and moves its device's pose in {@link #writePose(double, double, double)}.
     */
    public abstract static class Base implements Localizer {
        /** {x, y, heading}: inches and radians, heading wrapped to [-pi, pi]. */
        protected final double[] pose = new double[3];
        /** Field-relative {vx, vy, omega}: inches per second and radians per second. */
        protected final double[] velocity = new double[3];

        private final VisionCorrection correction;
        private final View view = new View();
        private KineticOdometry odometry;
        private boolean fresh;
        private boolean corrected;
        private String error;

        protected Base(VisionCorrection correction) {
            this.correction = correction == null ? new VisionCorrection() : correction;
        }

        /** Reads the sensors once and fills {@link #pose} and {@link #velocity}. */
        protected abstract void read(double nowMs);

        /** Moves the device's own pose (a device that tracks it); {@link #pose} already holds the new pose. */
        protected abstract void writePose(double x, double y, double headingRad);

        /** The device's state for {@link #status()} when no error happened. */
        protected abstract String deviceStatus();

        /**
         * Whether the pose is known to be wrong. The pose source view then gives x and y as "not a number", on which
         * the auto runner stops the robot; {@link #pose()} keeps the last pose.
         */
        protected boolean poseLost() {
            return false;
        }

        @Override
        public final void update() {
            update(VisionCorrection.nowMs());
        }

        /**
         * {@link #update()} at a given time on the {@link VisionCorrection#nowMs()} clock (tests pass their own). A
         * sensor error keeps the last pose and shows in {@link #status()}.
         */
        public void update(double nowMs) {
            corrected = false;
            fresh = true;
            try {
                read(nowMs);
                error = null;
                correction.record(pose, nowMs);
                if (correction.apply(pose, nowMs)) {
                    writePose(pose[0], pose[1], pose[2]);
                    corrected = true;
                }
            } catch (RuntimeException e) {
                error = e.toString();
            }
        }

        @Override
        public double[] pose() {
            return pose;
        }

        @Override
        public double[] velocity() {
            return velocity;
        }

        @Override
        public void setPose(double x, double y, double headingRad) {
            pose[0] = x;
            pose[1] = y;
            pose[2] = DeadWheelMath.wrap(headingRad);
            correction.clearHistory();
            try {
                writePose(pose[0], pose[1], pose[2]);
            } catch (RuntimeException e) {
                error = e.toString();
            }
        }

        @Override
        public void reset() {
            setPose(0, 0, 0);
        }

        @Override
        public String status() {
            return error != null ? "error: " + error : deviceStatus();
        }

        @Override
        public VisionCorrection visionCorrection() {
            return correction;
        }

        /** Whether the last update applied a vision result. */
        public boolean correctedThisLoop() {
            return corrected;
        }

        @Override
        public KineticDrivetrains.PoseSource asPoseSource() {
            return view;
        }

        @Override
        public void publish() {
            if (odometry == null) odometry = Kinetic.odometry(ODOMETRY_NAME);
            odometry.pose(pose[0], pose[1], pose[2]).velocity(velocity[0], velocity[1], velocity[2]);
            if (correction.enabled()) odometry.visionFix(corrected);
            odometry.send();
        }

        @Override
        public String toString() {
            return type() + " localizer";
        }

        /** The pose source view: a copy of the pose, read fresh when nothing updated since the last read. */
        private final class View implements KineticDrivetrains.PoseSource {
            @Override
            public double[] pose() {
                if (!fresh) update();
                fresh = false;
                boolean lost = poseLost();
                return new double[]{lost ? Double.NaN : pose[0], lost ? Double.NaN : pose[1], pose[2]};
            }

            @Override
            public void setPose(double x, double y, double headingRad) {
                Base.this.setPose(x, y, headingRad);
            }
        }
    }
}
