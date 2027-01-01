// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.localization;

import com.kinetic.Kinetic;
import com.kinetic.KineticOdometry;
import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticCommands;
import com.kinetic.auto.KineticDrivetrains;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.HubReads;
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
    /** A hub's speed reading is off by a multiple of this when the encoder counts too fast for it. */
    private static final double VELOCITY_WRAP = 65536;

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
        /** Heading in radians, counterclockwise positive; "not a number" when it could not be read. */
        double headingRad();
    }

    /**
     * An encoder read through a motor port. The SDK flips a motor's encoder with the motor's direction, so that is
     * undone first: the drive's motor directions never change a dead wheel, and {@code direction} alone decides it
     * (REVERSE when the encoder counts down while rolling forward or left). A read throws while the hub does not answer,
     * so the localizer keeps the last pose.
     */
    public static Encoder motorEncoder(final DcMotorEx motor, final DcMotorSimple.Direction direction) {
        final HubReads hub = HubReads.of(motor);
        return new Encoder() {
            private double lastTicks, lastS = Double.NaN, ticksPerS = Double.NaN;

            private double sign() {
                if (!hub.answers()) throw new IllegalStateException(hub.name() + " does not answer");
                double raw = motor.getDirection() == DcMotorSimple.Direction.REVERSE ? -1 : 1;
                return direction == DcMotorSimple.Direction.REVERSE ? -raw : raw;
            }

            @Override
            public double position() {
                double sign = sign(), ticks = sign * motor.getCurrentPosition(), s = KineticCommands.nowS();
                ticksPerS = s > lastS ? (ticks - lastTicks) / (s - lastS) : Double.NaN;
                lastTicks = ticks;
                lastS = s;
                return ticks;
            }

            @Override
            public double velocity() {
                double v = sign() * motor.getVelocity();
                // the hub sends 16 bits: above 32,767 ticks per second it starts again at the other end
                return Double.isNaN(ticksPerS) ? v : v + Math.rint((ticksPerS - v) / VELOCITY_WRAP) * VELOCITY_WRAP;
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
                YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
                // when the read fails, the SDK gives angles of zero with an acquisition time of zero
                return angles.getAcquisitionTime() == 0 ? Double.NaN : angles.getYaw(AngleUnit.RADIANS);
            }
        };
    }

    // ------------------------------------------------------------------------------------------------ Base

    /**
     * What every localizer shares. A subclass reads its sensors in {@link #read(double)}, filling {@link #pose} and
     * {@link #velocity}, and moves its device's pose in {@link #writePose(double, double, double)}.
     */
    public abstract static class Base implements Localizer {
        /** One slow loop counts as at most this long when a pod's travel is added up. */
        private static final double MAX_LOOP_S = 0.1;
        /** A heading that steps farther than a fast robot turns, plus this much, comes from a gyro that started again. */
        private static final double HEADING_SLACK_RAD = 0.1;
        private static final double HEADING_STEP_RAD = 0.6;

        /** {x, y, heading}: inches and radians, heading wrapped to [-pi, pi]. */
        protected final double[] pose = new double[3];
        /** Field-relative {vx, vy, omega}: inches per second and radians per second. */
        protected final double[] velocity = new double[3];

        private final VisionCorrection correction;
        private final View view = new View();
        private final PoseWatch watch = new PoseWatch();
        private final PodWatch pods = pods();
        private double lastMs = Double.NaN;
        /** Whether {@code pose[2]} can be trusted; it can stay good when only x and y are lost. */
        private boolean headingGood;
        /** True until the first heading after the start or after {@link #setPose}. */
        private boolean headingSet = true;
        /**
         * Set by {@link #read} as soon as it has measured the heading, so the heading stays good when the rest of the read
         * fails; else "not a number".
         */
        protected double headingAnyway = Double.NaN;
        /** Whether the last read failed, but gave a heading that can be trusted. */
        private boolean headingAlone;
        /** When the heading was last measured, and how many reads in a row did not measure it. */
        private double headingMs = Double.NaN;
        private int headingMisses;
        private final double[] before = new double[3];
        private KineticOdometry odometry;
        private boolean fresh;
        private boolean corrected;
        /**
         * True after a sensor that keeps the pose itself did not answer while its pose was not trusted yet: it did not
         * get its settings, so they go out again at its first good read.
         */
        protected boolean unanswered;

        protected Base(VisionCorrection correction) {
            this.correction = correction == null ? new VisionCorrection() : correction;
        }

        /**
         * Reads the sensors once and fills {@link #pose} and {@link #velocity}. A read that failed throws an exception
         * with the reason in plain words; the last pose is then kept.
         */
        protected abstract void read(double nowMs);

        /** Moves the device's own pose (a device that tracks it); {@link #pose} already holds the new pose. */
        protected abstract void writePose(double x, double y, double headingRad);

        /** The device's state for {@link #status()} when no error happened. */
        protected abstract String deviceStatus();

        /** Whether the sensor keeps the pose itself, so a pose that jumps means the sensor restarted. */
        protected boolean sensorKeepsPose() {
            return false;
        }

        /**
         * Starts the sensor again, before a lost pose is set: a sensor that lost power forgot its settings, and encoders
         * count on from where they are now.
         */
        protected abstract void startAgain();

        /** Whether the sensor answers, but has no pose yet because it still calibrates. */
        protected boolean calibrating() {
            return false;
        }

        /** What {@link PodWatch} watches here; null when this localizer has checks of its own. */
        protected PodWatch pods() {
            return null;
        }

        /** Tells {@code w} how far each pod should have rolled and did roll in the last {@link #read}. */
        protected void reportPods(PodWatch w, double[] poseBefore) {
            // a sensor that keeps the pose itself: its motion in the robot's own directions, and its gyro
            double turned = DeadWheelMath.wrap(pose[2] - poseBefore[2]);
            double heading = poseBefore[2] + turned / 2;
            double dx = pose[0] - poseBefore[0];
            double dy = pose[1] - poseBefore[1];
            w.pod(0, w.forward(), dx * Math.cos(heading) + dy * Math.sin(heading));
            w.pod(1, w.left(), -dx * Math.sin(heading) + dy * Math.cos(heading));
            w.pod(2, w.turn() * PodWatch.GYRO_RADIUS_IN, turned * PodWatch.GYRO_RADIUS_IN);
        }

        /** Throws when a wheel's encoder says that it rolled farther since the last good read than a robot can. */
        protected final void requireRoll(double inches, double nowMs) {
            if (watch.canRoll(inches, nowMs)) return;
            throw new IllegalStateException("the encoder counts jumped (did the hub lose power?)");
        }

        /** Throws when the gyro gives no heading, or one the robot cannot have turned to since the last good read. */
        protected final void requireTurn(double rad, double nowMs) {
            if (Double.isNaN(rad)) throw new IllegalStateException("the hub IMU gives no heading");
            if (!watch.canTurn(rad, nowMs)) throw new IllegalStateException("the hub IMU's heading jumped");
        }

        @Override
        public boolean poseLost() {
            return !watch.trusted();
        }

        @Override
        public boolean headingLost() {
            return !headingGood;
        }

        @Override
        public void driveMotion(double[] powers, double[] wheels) {
            if (pods != null) pods.driveMotion(powers, wheels);
        }

        @Override
        public String podWarning() {
            return pods == null || watch.lost() ? null : pods.warning();
        }

        @Override
        public final void update() {
            update(VisionCorrection.nowMs());
        }

        /**
         * {@link #update()} at a given time on the {@link VisionCorrection#nowMs()} clock (tests pass their own). A
         * bad read keeps the last pose and shows in {@link #status()}; {@link PoseWatch} decides when the pose is lost.
         */
        public void update(double nowMs) {
            corrected = false;
            fresh = true;
            System.arraycopy(pose, 0, before, 0, 3);
            headingAnyway = Double.NaN;
            boolean answered = false;
            try {
                read(nowMs);
                answered = true;
                String wrong = watch.implausible(before, pose, nowMs, sensorKeepsPose());
                if (wrong != null) {
                    // a sensor that starts again forgets its heading too; only a pod that comes back leaves it right
                    if (sensorKeepsPose() && !watch.lost() && !headingAlone) headingAnyway = Double.NaN;
                    throw new IllegalStateException(wrong);
                }
                headingAlone = false;
                if (unanswered) {
                    startAgain();
                    writePose(pose[0], pose[1], pose[2]); // a new offset must not move the pose
                    unanswered = false;
                }
                watch.good(nowMs);
                watchPods(nowMs);
                if (watch.lost()) {
                    // when read() counts a turn that headingAnyway already has, pose[2] has it twice
                    judgeHeading(Double.isNaN(headingAnyway) ? pose[2] : headingAnyway, nowMs);
                    stopVelocity();
                    return;
                }
                headingGood = true;
                headingSet = false;
                headingMs = nowMs;
                headingMisses = 0;
                correction.record(pose, nowMs);
                if (correction.apply(pose, nowMs)) {
                    writePose(pose[0], pose[1], pose[2]);
                    corrected = true;
                }
            } catch (RuntimeException e) {
                if (!answered && sensorKeepsPose() && !watch.trusted() && !watch.lost() && !calibrating()) {
                    unanswered = true;
                }
                headingAlone = !Double.isNaN(headingAnyway);
                System.arraycopy(before, 0, pose, 0, 3);
                watch.bad(nowMs, e.getMessage() == null ? e.toString() : e.getMessage());
                if (!watch.trusted()) stopVelocity();
                if (!watch.trusted()) judgeHeading(headingAnyway, nowMs);
                else if (Double.isNaN(headingAnyway)) headingMisses++;
            }
        }

        private void watchPods(double nowMs) {
            double dtS = Double.isNaN(lastMs) ? 0 : Math.max(0, Math.min(MAX_LOOP_S, (nowMs - lastMs) / 1000));
            lastMs = nowMs;
            if (pods == null || watch.lost()) return;
            pods.step(dtS);
            reportPods(pods, before);
            String wrong = pods.check();
            if (wrong == null) return;
            watch.lose(wrong);
            if (pods.headingBroken()) headingGood = false;
        }

        /** Keeps a heading that is still measured while x and y are lost; NaN when it is not measured. */
        private void judgeHeading(double heading, double nowMs) {
            double ms = Double.isNaN(headingMs) ? 0 : nowMs - headingMs;
            if (Double.isNaN(heading)) {
                // one or two failed reads are a glitch, as for the pose
                headingMisses++;
                if (headingMisses >= PoseWatch.LOST_AFTER_READS && ms >= PoseWatch.LOST_AFTER_MS) headingGood = false;
                return;
            }
            double step = Math.min(HEADING_STEP_RAD, HEADING_SLACK_RAD + PoseWatch.FAST_RAD_PER_S * ms / 1000);
            boolean near = headingSet || Math.abs(DeadWheelMath.wrap(heading - before[2])) <= step;
            headingMs = nowMs;
            headingMisses = 0;
            headingGood = near && (headingGood || headingSet);
            headingSet = false;
            if (headingGood) pose[2] = heading;
        }

        private void stopVelocity() {
            velocity[0] = 0;
            velocity[1] = 0;
            velocity[2] = 0;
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
            boolean again = !watch.trusted();
            watch.poseSet();
            headingSet = true;
            if (pods != null) pods.restart();
            try {
                if (again) {
                    startAgain();
                    fresh = false; // the next pose() reads the sensor, to see whether it answers now
                }
                writePose(pose[0], pose[1], pose[2]);
            } catch (RuntimeException e) {
                watch.bad(VisionCorrection.nowMs(), e.getMessage() == null ? e.toString() : e.getMessage());
            }
        }

        @Override
        public void reset() {
            setPose(0, 0, 0);
        }

        @Override
        public String status() {
            if (watch.lost()) {
                String why = watch.reason();
                return "POSE LOST: " + why + (why.contains("check") ? "" : ". Check the sensor's cable")
                        + (RobotConstants.Controls.DRIVER_RESET_HEADING == RobotConstants.Button.NONE
                        ? ". Press STOP and INIT to try again." : ". In TeleOp, press the reset heading button to try again.");
            }
            return watch.reason() != null ? "error: " + watch.reason() : deviceStatus();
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
