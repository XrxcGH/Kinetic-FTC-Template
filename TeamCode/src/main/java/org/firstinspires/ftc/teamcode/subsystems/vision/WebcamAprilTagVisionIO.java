// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.vision;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.Quaternion;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

/**
 * A USB webcam with the FTC SDK's AprilTag code: a {@code VisionPortal} streaming the webcam named
 * {@code RobotConstants.Hardware.WEBCAM} at {@code RobotConstants.Vision.WEBCAM_WIDTH_PX} by {@code WEBCAM_HEIGHT_PX},
 * with an {@code AprilTagProcessor} that knows the current game's tags and the camera's position on the robot
 * ({@code setCameraPose} from the {@code RobotConstants.Vision} CAMERA_* values, see {@link Vision#cameraPose}). The
 * SDK then gives each tag with a field position a robot pose ({@code robotPose}) in the FTC field frame.
 *
 * <p>The robot pose is the one from the closest tag that has a field position; tags the library does not place on the
 * field (a zero position) still count as seen but give no pose. The heading is the SDK pose's yaw, read the same way as
 * Kinetic's own AprilTag readout, so the app's camera ghost and this pose agree. The range to each tag is measured from
 * the robot's center with {@link Vision#tagInRobot}.
 *
 * <p>The SDK finds tags on its own thread; {@link #updateInputs} reads only the detections of a new frame
 * ({@code getFreshDetections}). Lengths are inches and angles degrees in the SDK's output, radians in the inputs.
 */
public final class WebcamAprilTagVisionIO implements VisionIO {
    /** A frame older than this (milliseconds) shows as STALE. */
    private static final double STALE_MS = 1000;

    private final VisionPortal portal;
    private final AprilTagProcessor processor;
    private final double[] inRobot = new double[2];

    /**
     * Finds the webcam named {@code RobotConstants.Hardware.WEBCAM} and starts streaming it with the AprilTag
     * processor. Throws, as the SDK does, when no device has that name in the active configuration.
     */
    public WebcamAprilTagVisionIO(HardwareMap hardwareMap) {
        WebcamName camera = hardwareMap.get(WebcamName.class, RobotConstants.Hardware.WEBCAM);
        double[] c = new double[6];
        Vision.cameraPose(c);
        processor = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setCameraPose(new Position(DistanceUnit.INCH, c[0], c[1], c[2], 0),
                        new YawPitchRollAngles(AngleUnit.DEGREES, c[3], c[4], c[5], 0))
                .build();
        portal = new VisionPortal.Builder()
                .setCamera(camera)
                .setCameraResolution(new Size(RobotConstants.Vision.WEBCAM_WIDTH_PX,
                        RobotConstants.Vision.WEBCAM_HEIGHT_PX))
                .addProcessor(processor)
                .build();
    }

    /** A webcam ignores the robot's heading: the SDK solves the full pose from each tag. */
    @Override
    public void setRobotHeading(double ftcHeadingDeg) {
    }

    @Override
    public void updateInputs(Inputs inputs) {
        VisionPortal.CameraState state = portal.getCameraState();
        inputs.connected = state == VisionPortal.CameraState.STREAMING;
        long now = System.nanoTime();
        List<AprilTagDetection> detections = processor.getFreshDetections();
        if (detections == null) {
            inputs.fresh = false; // no new frame: keep the last frame's readings, which grow older
        } else {
            readFrame(detections, now, inputs);
        }
        inputs.captureAgeMs = inputs.captureNanos != 0 ? (now - inputs.captureNanos) / 1e6 : Double.NaN;
        if (!inputs.connected) {
            inputs.status = state == VisionPortal.CameraState.ERROR ? "ERROR"
                    : state == VisionPortal.CameraState.CAMERA_DEVICE_CLOSED ? "STOPPED" : "STARTING";
        } else if (!(inputs.captureAgeMs <= STALE_MS)) {
            inputs.status = "STALE";
        } else {
            inputs.status = inputs.valid ? "OK" : "NO_TAGS";
        }
    }

    private void readFrame(List<AprilTagDetection> detections, long now, Inputs inputs) {
        inputs.fresh = true;
        inputs.clearTarget();
        long capture = 0;
        double nearestRange = Double.POSITIVE_INFINITY;
        double bestPoseRange = Double.POSITIVE_INFINITY;
        double rangeSum = 0;
        int rangeCount = 0;
        int n = detections.size();
        for (int i = 0; i < n; i++) {
            AprilTagDetection d = detections.get(i);
            if (d == null) continue;
            if (d.frameAcquisitionNanoTime > capture) capture = d.frameAcquisitionNanoTime;
            boolean placed;
            if (d instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection s = (AprilTagSingleDetection) d;
                inputs.addTag(s.id);
                placed = s.metadata != null && onField(s.metadata.fieldPosition, s.metadata.fieldOrientation);
            } else if (d instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection c = (AprilTagClusterDetection) d;
                inputs.tagCount++;
                placed = c.metadata != null && onField(c.metadata.fieldPosition, c.metadata.fieldOrientation);
            } else {
                inputs.tagCount++;
                placed = false;
            }
            AprilTagPoseFtc ftc = d.ftcPose;
            double range = Double.NaN;
            if (ftc != null) {
                Vision.tagInRobot(ftc.x, ftc.y, inRobot);
                range = Math.hypot(inRobot[0], inRobot[1]);
                if (ftc.range < nearestRange) {
                    nearestRange = ftc.range;
                    inputs.txDeg = -ftc.bearing;
                    inputs.tyDeg = ftc.elevation;
                }
            }
            Pose3D robot = d.robotPose;
            if (!placed || robot == null || robot.getPosition() == null || robot.getOrientation() == null) continue;
            Position p = robot.getPosition();
            double x = DistanceUnit.INCH.fromUnit(p.unit, p.x);
            double y = DistanceUnit.INCH.fromUnit(p.unit, p.y);
            double heading = robot.getOrientation().getYaw(AngleUnit.RADIANS);
            if (!finite(x) || !finite(y) || !finite(heading)) continue;
            inputs.poseTagCount++;
            if (finite(range)) {
                rangeSum += range;
                rangeCount++;
            }
            double rank = finite(range) ? range : Double.MAX_VALUE;
            if (!inputs.hasPose || rank < bestPoseRange) {
                bestPoseRange = rank;
                inputs.hasPose = true;
                inputs.x = x;
                inputs.y = y;
                inputs.headingRad = heading;
                inputs.frame = "ftc";
            }
        }
        inputs.valid = inputs.tagCount > 0;
        if (rangeCount > 0) inputs.avgRangeIn = rangeSum / rangeCount;
        inputs.captureNanos = capture > 0 ? capture : now;
        inputs.latencyMs = (now - inputs.captureNanos) / 1e6;
    }

    @Override
    public void stop() {
        portal.close();
    }

    /** False for a tag the library does not place (zero position, no rotation): its pose is tag-relative. */
    private static boolean onField(VectorF position, Quaternion orientation) {
        boolean zero = true;
        if (position != null) {
            for (int i = 0; i < position.length(); i++) {
                if (Math.abs(position.get(i)) > 1e-6) zero = false;
            }
        }
        boolean identity = orientation == null || (Math.abs(Math.abs(orientation.w) - 1) < 1e-6
                && Math.abs(orientation.x) < 1e-6 && Math.abs(orientation.y) < 1e-6 && Math.abs(orientation.z) < 1e-6);
        return !(zero && identity);
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
