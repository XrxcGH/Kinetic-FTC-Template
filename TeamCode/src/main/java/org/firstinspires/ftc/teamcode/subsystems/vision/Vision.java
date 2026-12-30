// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.kinetic.Kinetic;
import com.kinetic.KineticPoseEstimator;
import com.kinetic.KineticVision;
import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticFrames;
import com.kinetic.auto.KineticProject;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.localization.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.localization.VisionCorrection;

/**
 * The AprilTag camera: reads the camera {@code RobotConstants.Vision.BACKEND} names through a {@link VisionIO},
 * publishes what it sees to the Kinetic app, and fuses its robot poses with the localizer's odometry in a
 * {@link KineticPoseEstimator}.
 *
 * <pre>
 *   Localizer localizer = Localizers.create(hardwareMap);
 *   Vision vision = Vision.create(hardwareMap, RobotConstants.Vision.BACKEND, localizer);  // once, at INIT
 *   // every loop, in this order:
 *   localizer.update();   // applies a correction vision handed over last loop (pose fusion on)
 *   vision.update();      // reads the camera, feeds the estimator, hands over a correction
 *   localizer.publish();
 *   vision.publish();
 *   // when the pose is set (for example the auto's starting pose):
 *   localizer.setPose(x, y, heading);
 *   vision.resetPose(x, y, heading);
 * </pre>
 *
 * <p>Backends: "limelight" ({@link LimelightVisionIO}) or "webcam" ({@link WebcamAprilTagVisionIO}).
 * {@code RobotConstants.Vision.ENABLED} false leaves vision out, and a camera that cannot be found turns vision off
 * with one plain log line: {@link #create} then returns a Vision whose {@link #enabled()} is false and whose methods do
 * nothing, so the robot runs without it.
 *
 * <p>Pose fusion: every loop the localizer's pose goes into the estimator ({@code addOdometry}), and every fresh camera
 * pose goes in with {@code addVision}, which accepts it or names the reason it was refused (stale, a jump, too far,
 * and so on). The estimator runs in SHADOW by default: the fused pose is published as "Field/Fused" for the app to
 * compare with odometry, and the localizer is never moved. With {@code RobotConstants.Vision.FUSION_ENABLED} true it
 * runs in APPLY, and after each accepted camera pose the whole fused pose is handed to the localizer's
 * {@link VisionCorrection} ({@link VisionCorrection#writeBack}), which applies it at the localizer's next update: one
 * correction path. The
 * trust settings are read every loop, so they can be tuned while running: odometry trust from
 * {@code FUSION_ODOMETRY_XY_STD_DEV_IN} and {@code FUSION_ODOMETRY_HEADING_STD_DEV_DEG}, vision trust from
 * {@code FUSION_XY_STD_DEV_IN} and {@code FUSION_HEADING_STD_DEV_DEG} (only for a heading that the camera measured), and
 * the frame age limit from {@code MAX_FRAME_AGE_MS}.
 *
 * <p>Publishes through {@code Kinetic.vision("Vision")}: valid, tx, ty, ta, tags, tagCount, the robot pose
 * ("Field/Vision", FTC frame), stdDevs, captureAgeMs, latencyMs, pipeline, and status; and through the estimator
 * "Field/Fused" with "Fused/decision", "Fused/correction", "Fused/counts", "Fused/mode", and "Fused/stdDevs". Units:
 * inches and radians. No allocation per loop in this class.
 */
public final class Vision {
    /** The camera's name in the Kinetic app: "Vision/..." and "Field/Vision". */
    public static final String NAME = "Vision";
    /** The estimator's name: "Field/Fused" and "Fused/...". It must differ from every camera name. */
    public static final String FUSED_NAME = "Fused";
    /** The Limelight 3A backend id. */
    public static final String LIMELIGHT = "limelight";
    /** The USB webcam backend id. */
    public static final String WEBCAM = "webcam";
    /** The camera counts as failed after this long without an answer (nanoseconds). */
    private static final long FAILED_AFTER_NANOS = 1000000000L;
    /** A camera pose this far outside the field (inches) is wrong. Near a wall, a good one can be a few inches outside. */
    private static final double FIELD_MARGIN_IN = 6;
    /**
     * For a heading that the camera did not measure: so little trust that it changes nothing. It is the robot's own
     * heading, a little late, and would turn the pose in each turn of the robot.
     */
    private static final double NO_TRUST_DEG = 1e9;
    /**
     * A Limelight works out the position from the heading it was given. While the robot turns, that heading is late, and the
     * position is wrong too: so its poses are not used in a faster turn than this (degrees per second).
     */
    private static final double LIMELIGHT_SPIN_DEG_PER_S = 30;
    /** Every backend id {@code RobotConstants.Vision.BACKEND} accepts. */
    public static final String[] BACKENDS = {LIMELIGHT, WEBCAM};

    /** Builds a camera IO for each backend; {@link #create(HardwareMap, Localizer)} builds the real ones. */
    public interface Backends {
        /** A Limelight 3A; throws when it cannot be found. */
        VisionIO limelight();

        /** A USB webcam with the SDK's AprilTag code; throws when it cannot be found. */
        VisionIO webcam();
    }

    private final VisionIO io;
    private final String backend;
    private final Localizer localizer;
    private final VisionIO.Inputs inputs = new VisionIO.Inputs();
    private final KineticPoseEstimator estimator;
    private final KineticVision out;
    private final String offStatus;
    private String frame;
    private int decision = -1;
    private boolean fed;
    private boolean handedOver;
    private boolean errorLogged;
    private boolean measuresHeading;
    /** True while the localizer's pose counts from the hub's own zero, not from a place on the field. */
    private boolean poseUnknown;
    private final double fieldSizeIn = projectFieldSizeIn();
    /** True while the camera does not answer, and since when. */
    private boolean silent;
    private long silentSinceNanos;
    private boolean failed;

    // ------------------------------------------------------------------------------------------------ building

    /**
     * The camera {@code backend} names, found in {@code hardwareMap}, fusing with {@code localizer} (null: the camera is
     * only shown in the app). Call it once, at INIT. Robot passes the backend its setup picked, so
     * {@code RobotConstants.Vision.BACKEND} can be "auto" too.
     */
    public static Vision create(final HardwareMap hardwareMap, String backend, Localizer localizer) {
        return create(new Backends() {
            @Override
            public VisionIO limelight() {
                return new LimelightVisionIO(hardwareMap);
            }

            @Override
            public VisionIO webcam() {
                return new WebcamAprilTagVisionIO(hardwareMap);
            }
        }, backend, localizer);
    }

    /**
     * The camera {@code RobotConstants.Vision.BACKEND} names, built by {@code backends}. Vision is off (see
     * {@link #enabled()}) when {@code RobotConstants.Vision.ENABLED} is false, when BACKEND is not a known id, or when
     * building the camera throws (a device missing from the active configuration); the last two log one line.
     */
    public static Vision create(Backends backends, Localizer localizer) {
        return create(backends, RobotConstants.Vision.BACKEND, localizer);
    }

    private static Vision create(Backends backends, String b, Localizer localizer) {
        if (!RobotConstants.Vision.ENABLED) return new Vision("OFF");
        boolean limelight = LIMELIGHT.equals(b);
        if (!limelight && !WEBCAM.equals(b)) {
            return off("Vision is off: RobotConstants.Vision.BACKEND is \"" + b + "\"; use limelight or webcam.");
        }
        VisionIO io;
        String why = "";
        try {
            io = limelight ? backends.limelight() : backends.webcam();
        } catch (RuntimeException e) {
            io = null;
            why = " (" + (e.getMessage() != null ? e.getMessage() : e.toString()) + ")";
        }
        if (io == null) {
            return off(limelight
                    ? "Vision is off: the Limelight \"" + RobotConstants.Hardware.LIMELIGHT + "\" did not start" + why
                            + ". Check its cable, and its name in the active configuration "
                            + "(RobotConstants.Hardware.LIMELIGHT)."
                    : "Vision is off: the webcam \"" + RobotConstants.Hardware.WEBCAM + "\" did not start" + why
                            + ". Check its cable, and its name in the active configuration "
                            + "(RobotConstants.Hardware.WEBCAM).");
        }
        return new Vision(io, b, localizer);
    }

    /**
     * Vision on any {@link VisionIO} (a fake in unit tests, a simulated camera), fusing with {@code localizer} (null:
     * the camera is only shown in the app).
     *
     * @param io       the camera
     * @param backend  the backend id, for telemetry
     * @param localizer the localizer whose pose is fused and, with pose fusion on, corrected; or null
     */
    public Vision(VisionIO io, String backend, Localizer localizer) {
        if (io == null) throw new IllegalArgumentException("Vision needs a VisionIO");
        this.io = io;
        this.backend = backend;
        this.localizer = localizer;
        this.offStatus = null;
        // camera poses arrive in the frame VisionIO.Inputs.frame names (the FTC frame for both cameras)
        estimator = new KineticPoseEstimator(FUSED_NAME).visionFrame(inputs.frame);
        // the same field size as the autos: with another one, a perfect camera pose would move the robot
        estimator.fieldBounds(fieldSizeIn / 2, fieldSizeIn / 2, FIELD_MARGIN_IN);
        if (LIMELIGHT.equals(backend)) estimator.maxSpinDegPerSec(LIMELIGHT_SPIN_DEG_PER_S);
        out = Kinetic.vision(NAME).inInches().poseDegrees(false).frame(inputs.frame);
    }

    /** Vision that is off: every method does nothing. */
    private Vision(String offStatus) {
        io = null;
        backend = null;
        localizer = null;
        this.offStatus = offStatus;
        estimator = null;
        out = null;
    }

    private static Vision off(String line) {
        try {
            Kinetic.log("warn", NAME, line);
        } catch (RuntimeException ignored) {
            // the log line is a courtesy; vision stays off either way
        }
        return new Vision(line);
    }

    /** The field size of the Auto Builder project, which the autos' poses use. */
    private static double projectFieldSizeIn() {
        try {
            return KineticAuto.project().fieldSizeIn;
        } catch (RuntimeException e) {
            return KineticProject.DEFAULT_FIELD_SIZE_IN;
        }
    }

    // ------------------------------------------------------------------------------------------------ setup

    /**
     * The field frame of the localizer's poses: "pedro" or "ftc"; null (the default) follows
     * {@code Kinetic.setFieldFrame} (Pedro when it was never called). Camera poses are always in the FTC frame; the
     * estimator converts them.
     */
    public Vision frame(String pedroOrFtc) {
        frame = pedroOrFtc == null ? null : (KineticFrames.FTC.equalsIgnoreCase(pedroOrFtc) ? KineticFrames.FTC
                : KineticFrames.PEDRO);
        if (estimator != null) estimator.frame(frame);
        return this;
    }

    /**
     * Makes the camera measure the robot's heading too, instead of taking it from the localizer (Vision check does this: its
     * odometry starts at 0 wherever the robot faces). Only a Limelight makes a difference: a webcam always measures it.
     */
    public void measureHeading() {
        measuresHeading = true;
    }

    /**
     * Says that the localizer's heading is not a heading on the field, because no pose was set: it counts from where
     * the robot stood. The camera then measures the heading itself, until {@link #resetPose}.
     */
    public void poseUnknown() {
        poseUnknown = true;
    }

    /** False from {@link #poseUnknown()} until the next {@link #resetPose}. */
    public boolean poseKnown() {
        return !poseUnknown;
    }

    /**
     * Starts the fused pose at (x, y, heading), in the localizer's frame. Call it whenever the localizer's pose is set
     * ({@code Localizer.setPose}), so the estimator does not count that jump as drift.
     */
    public void resetPose(double x, double y, double headingRad) {
        poseUnknown = false;
        if (estimator != null) estimator.reset(x, y, headingRad);
    }

    // ------------------------------------------------------------------------------------------------ per loop

    /** Reads the camera and fuses its pose. Call it once per loop, after the localizer's update. */
    public void update() {
        update(System.nanoTime());
    }

    /** {@link #update()} at a given time on the {@code System.nanoTime()} clock (tests pass their own). */
    public void update(long nowNanos) {
        if (io == null) return;
        handedOver = false;
        double[] pose = localizer == null ? null : localizer.pose();
        try {
            if (pose != null) io.setRobotHeading(measuresHeading || poseUnknown ? Double.NaN : ftcHeadingDeg(pose[2]));
            io.updateInputs(inputs);
        } catch (RuntimeException e) {
            inputs.clearTarget();
            inputs.fresh = false;
            inputs.connected = false;
            inputs.status = "ERROR";
            if (!errorLogged) {
                errorLogged = true;
                Kinetic.log("warn", NAME, "Vision: the camera stopped answering (" + e + ").");
            }
        }
        boolean answers = answers();
        if (!answers && !silent) silentSinceNanos = nowNanos;
        silent = !answers;
        failed = silent && ("ERROR".equals(inputs.status) || nowNanos - silentSinceNanos >= FAILED_AFTER_NANOS);
        if (pose == null) return;

        // trust and mode, read every loop so they can be tuned while running
        estimator.mode(RobotConstants.Vision.FUSION_ENABLED ? KineticPoseEstimator.APPLY
                : KineticPoseEstimator.SHADOW);
        estimator.odometryStdDevs(RobotConstants.Vision.FUSION_ODOMETRY_XY_STD_DEV_IN,
                RobotConstants.Vision.FUSION_ODOMETRY_XY_STD_DEV_IN,
                Math.toRadians(RobotConstants.Vision.FUSION_ODOMETRY_HEADING_STD_DEV_DEG));
        estimator.visionStdDevs(RobotConstants.Vision.FUSION_XY_STD_DEV_IN, RobotConstants.Vision.FUSION_XY_STD_DEV_IN,
                Math.toRadians(inputs.headingMeasured ? RobotConstants.Vision.FUSION_HEADING_STD_DEV_DEG : NO_TRUST_DEG));
        estimator.maxAgeMs(RobotConstants.Vision.MAX_FRAME_AGE_MS);

        estimator.addOdometry(pose[0], pose[1], pose[2], nowNanos);
        fed = true;
        if (!inputs.fresh || !inputs.hasPose) return;

        estimator.visionFrame(inputs.frame);
        estimator.visionTags(inputs.tagIds, inputs.tagIdCount);
        double range = finite(inputs.avgRangeIn) ? inputs.avgRangeIn : 0;
        decision = estimator.addVision(inputs.x, inputs.y, inputs.headingRad, inputs.captureNanos,
                inputs.poseTagCount, range, inputs.taPct);
        if (RobotConstants.Vision.FUSION_ENABLED && estimator.correctedThisLoop()) {
            VisionCorrection correction = localizer.visionCorrection();
            if (correction != null) {
                // the whole fused pose, not the estimator's corrections: a pose that they are added to drifts
                correction.writeBack(pose, estimator.x(), estimator.y(), estimator.heading());
                handedOver = true;
            }
        }
    }

    /** Sends this loop's readings and the fused pose to the Kinetic app. Call it once per loop, after update. */
    public void publish() {
        if (io == null) return;
        if (hasTarget()) {
            out.valid(true).tags(inputs.tagIds, inputs.tagIdCount).tagCount(inputs.tagCount);
            if (finite(inputs.txDeg) && finite(inputs.tyDeg)) out.target(inputs.txDeg, inputs.tyDeg, inputs.taPct);
            if (inputs.hasPose) {
                out.frame(inputs.frame).robotPose(inputs.x, inputs.y, inputs.headingRad, inputs.poseTagCount);
                if (finite(inputs.stdDevs[0]) && finite(inputs.stdDevs[1]) && finite(inputs.stdDevs[2])) {
                    out.stdDevs(inputs.stdDevs[0], inputs.stdDevs[1], inputs.stdDevs[2]);
                } else {
                    out.stdDevs(RobotConstants.Vision.FUSION_XY_STD_DEV_IN, RobotConstants.Vision.FUSION_XY_STD_DEV_IN,
                            Math.toRadians(RobotConstants.Vision.FUSION_HEADING_STD_DEV_DEG));
                }
            }
        } else {
            out.noTarget();
        }
        out.status(inputs.status);
        if (finite(inputs.captureAgeMs)) out.captureAgeMs(inputs.captureAgeMs);
        if (finite(inputs.latencyMs)) out.latencyMs(inputs.latencyMs);
        if (inputs.pipeline >= 0) out.pipeline(inputs.pipeline);
        out.send();
        if (fed) estimator.send();
    }

    /** Stops the camera (at the end of the OpMode). */
    public void stop() {
        if (io == null) return;
        try {
            io.stop();
        } catch (RuntimeException ignored) {
            // stopping a camera that already failed
        }
    }

    // ------------------------------------------------------------------------------------------------ readings

    /** False when vision is left out or could not start; every other method then does nothing. */
    public boolean enabled() {
        return io != null;
    }

    /** The backend id in use ("limelight" or "webcam"), or null when vision is off. */
    public String backend() {
        return backend;
    }

    /** One line for telemetry: the camera's status word, or why vision is off. */
    public String status() {
        return io == null ? offStatus : inputs.status;
    }

    /** This loop's camera readings (updated in place; do not change them). */
    public VisionIO.Inputs inputs() {
        return inputs;
    }

    /** False while the camera is unplugged, stopped, on another pipeline, or has sent no new frame for a second. */
    private boolean answers() {
        String s = inputs.status;
        return !("STALE".equals(s) || "DISCONNECTED".equals(s) || "STOPPED".equals(s) || "ERROR".equals(s)
                || "OTHER_PIPELINE".equals(s));
    }

    /** True when the camera reported an error, or did not answer for a second. */
    public boolean failed() {
        return failed;
    }

    /** True when the camera answers and sees a tag. */
    public boolean hasTarget() {
        return io != null && inputs.valid && answers();
    }

    /** True when this loop's camera result has a robot pose. */
    public boolean hasPose() {
        return hasTarget() && inputs.hasPose;
    }

    /**
     * The robot pose the camera measured, in the localizer's frame, so it can be compared with the odometry pose: writes
     * {x, y, heading} (inches, radians) into {@code out}. False, with no change, when there is none.
     */
    public boolean poseLikeOdometry(double[] out) {
        if (!hasPose()) return false;
        double[] p = KineticFrames.convertPoint(inputs.frame, odometryFrame(), fieldSizeIn, inputs.x, inputs.y);
        out[0] = p[0];
        out[1] = p[1];
        double deg = KineticFrames.convertRotation(inputs.frame, odometryFrame(), Math.toDegrees(inputs.headingRad));
        out[2] = Math.toRadians(((deg + 180) % 360 + 360) % 360 - 180);
        return true;
    }

    /**
     * What the estimator decided for the newest camera pose: {@code KineticPoseEstimator.ACCEPTED} or a reason it was
     * refused (name it with {@code KineticPoseEstimator.reasonName}); -1 before the first pose.
     */
    public int lastDecision() {
        return decision;
    }

    /** True when this loop's update handed a correction to the localizer (pose fusion on and a pose accepted). */
    public boolean correctionHandedOver() {
        return handedOver;
    }

    /** The pose estimator (its fused pose, counts, and settings), or null when vision is off. */
    public KineticPoseEstimator estimator() {
        return estimator;
    }

    // ------------------------------------------------------------------------------------------------ geometry

    /**
     * The camera's position and angles on the robot as the FTC SDK's {@code AprilTagProcessor.Builder.setCameraPose}
     * takes them, from {@code RobotConstants.Vision}: {x right, y forward, z up} in inches, then {yaw, pitch, roll} in
     * degrees (yaw 0 forward and +90 left; pitch -90 is a level camera).
     *
     * @param out six values, filled in place
     */
    public static void cameraPose(double[] out) {
        out[0] = RobotConstants.Vision.CAMERA_RIGHT_IN;
        out[1] = RobotConstants.Vision.CAMERA_FORWARD_IN;
        out[2] = RobotConstants.Vision.CAMERA_UP_IN;
        out[3] = RobotConstants.Vision.CAMERA_YAW_DEG;
        out[4] = RobotConstants.Vision.CAMERA_PITCH_DEG;
        out[5] = RobotConstants.Vision.CAMERA_ROLL_DEG;
    }

    /**
     * Where a tag the camera sees is relative to the robot's center, along the floor: from the tag's position in the
     * camera's view ({@code ftcPose}: right and forward of the lens, inches) and the camera's position and yaw on the
     * robot ({@code RobotConstants.Vision} CAMERA_FORWARD_IN, CAMERA_RIGHT_IN, and CAMERA_YAW_DEG). The camera's tilt
     * is left out, so it is exact for a level camera.
     *
     * @param tagRightIn   the tag's distance right of the lens axis
     * @param tagForwardIn the tag's distance in front of the lens
     * @param out          {forward, left} of the robot's center in inches, filled in place
     */
    public static void tagInRobot(double tagRightIn, double tagForwardIn, double[] out) {
        double yaw = Math.toRadians(RobotConstants.Vision.CAMERA_YAW_DEG);
        double c = Math.cos(yaw), s = Math.sin(yaw);
        // the lens axis points (cos, sin) in the robot frame (x forward, y left); the camera's right is (sin, -cos)
        out[0] = RobotConstants.Vision.CAMERA_FORWARD_IN + tagForwardIn * c + tagRightIn * s;
        out[1] = -RobotConstants.Vision.CAMERA_RIGHT_IN + tagForwardIn * s - tagRightIn * c;
    }

    /** The robot's heading in degrees in the FTC field frame, from a heading in the localizer's frame. */
    double ftcHeadingDeg(double headingRad) {
        double deg = Math.toDegrees(headingRad);
        if (!KineticFrames.FTC.equals(odometryFrame())) deg = KineticFrames.rotationFromPedro(KineticFrames.FTC, deg);
        deg = ((deg + 180) % 360 + 360) % 360 - 180;
        return deg;
    }

    /** The localizer's frame: the one set with {@link #frame(String)}, else Kinetic's field frame (default Pedro). */
    private String odometryFrame() {
        if (frame != null) return frame;
        return KineticFrames.FTC.equals(Kinetic.fieldFrame()) ? KineticFrames.FTC : KineticFrames.PEDRO;
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
