// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.RobotConstants;

import java.util.List;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.BlockingQueue;
import java.util.concurrent.TimeUnit;

/**
 * A Limelight 3A running an AprilTag pipeline, read through the FTC SDK's {@code Limelight3A} driver. While the robot
 * gives its heading every loop ({@code updateRobotOrientation}, from {@link #setRobotHeading}), the robot pose is the
 * Limelight's MegaTag2 pose ({@code getBotpose_MT2()}). Without one, as in the Vision check OpMode, it is the MegaTag1
 * pose ({@code getBotpose()}), which measures the heading from the tags; with one tag, that heading can be far off.
 * Kinetic's Limelight readout is not used, so the values the app shows are the ones the robot code fuses.
 *
 * <p>Set up the Limelight in its own web interface: an AprilTag pipeline at index
 * {@code RobotConstants.Vision.PIPELINE}, the field map of the current game, and the camera's position on the robot,
 * because the Limelight works out the robot's pose itself. It wants meters, and it counts angles in its own way: do not
 * copy the CAMERA_* angles of {@code RobotConstants.Vision}, where a level camera has pitch -90. The Limelight reports
 * meters and degrees; this class gives inches and radians in the FTC field frame (origin at the field center).
 *
 * <p>The SDK driver polls the Limelight on its own thread; {@link #updateInputs} only reads the newest result.
 * {@code pipelineSwitch} and {@code updateRobotOrientation} are requests too, and each waits up to 15 seconds for an
 * answer. In the OpMode the motors would keep their last power for that long, so they go out on a thread of their own.
 * While the camera does not take the headings, there is no MegaTag2 pose: it would use an old heading.
 */
public final class LimelightVisionIO implements VisionIO {
    /** Inches per meter. */
    private static final double IN_PER_M = 1 / 0.0254;
    /** A result older than this (milliseconds) shows as STALE. */
    private static final double STALE_MS = 1000;
    /** The camera took its last heading longer ago than this (milliseconds): the heading it uses is old. */
    private static final double HEADING_OLD_MS = 250;
    /** While the pictures come from another pipeline, the camera is asked to switch this often. */
    private static final long ASK_AGAIN_NANOS = 1000000000L;

    private final Limelight3A limelight;
    private final int pipeline = RobotConstants.Vision.PIPELINE;
    /** The camera's own time of the newest picture, and when the picture came here. */
    private double lastPicture;
    private long receivedNanos = System.nanoTime();
    /** MegaTag2 takes the heading it is given; without one, MegaTag1 measures it from the tags. */
    private boolean headingGiven;
    /** When the camera last took a heading. */
    private volatile long headingTakenNanos = System.nanoTime() - (long) (HEADING_OLD_MS * 1e6);
    /** Holds only the newest heading (degrees) until the thread sends it. */
    private final BlockingQueue<Double> newestHeading = new ArrayBlockingQueue<Double>(1);
    private volatile boolean stopped;
    /** The camera is not known to be on {@link #pipeline}: at the start, and after it restarted. */
    private volatile boolean otherPipeline = true;
    private final Thread sender = new Thread("Limelight requests") {
        @Override
        public void run() {
            long askedNanos = System.nanoTime() - ASK_AGAIN_NANOS;
            while (!stopped) {
                try {
                    if (otherPipeline && System.nanoTime() - askedNanos >= ASK_AGAIN_NANOS) {
                        askedNanos = System.nanoTime();
                        limelight.pipelineSwitch(pipeline);
                    }
                    Double deg = newestHeading.poll(ASK_AGAIN_NANOS, TimeUnit.NANOSECONDS); // waits for the next one
                    if (deg == null || stopped) continue;
                    if (limelight.updateRobotOrientation(deg)) headingTakenNanos = System.nanoTime();
                } catch (InterruptedException e) {
                    return; // the OpMode ended
                } catch (RuntimeException e) {
                    // the next heading, or the next second, is the next try
                }
            }
        }
    };

    /**
     * Finds the Limelight named {@code RobotConstants.Hardware.LIMELIGHT}, switches it to
     * {@code RobotConstants.Vision.PIPELINE}, and starts polling it. Throws, as the SDK does, when no device has that
     * name in the active configuration.
     */
    public LimelightVisionIO(HardwareMap hardwareMap) {
        this(hardwareMap.get(Limelight3A.class, RobotConstants.Hardware.LIMELIGHT));
    }

    /** A Limelight already found; switches it to {@code RobotConstants.Vision.PIPELINE} and starts it. */
    public LimelightVisionIO(Limelight3A limelight) {
        if (limelight == null) throw new IllegalArgumentException("LimelightVisionIO needs a Limelight3A");
        this.limelight = limelight;
        limelight.start();
        sender.setDaemon(true);
        sender.start();
    }

    @Override
    public void setRobotHeading(double ftcHeadingDeg) {
        headingGiven = finite(ftcHeadingDeg);
        if (!headingGiven || !limelight.isConnected()) return;
        newestHeading.poll(); // an older one that still waits
        newestHeading.offer(ftcHeadingDeg);
    }

    @Override
    public void updateInputs(Inputs inputs) {
        boolean running = limelight.isRunning();
        inputs.connected = running && limelight.isConnected();
        LLResult r = limelight.getLatestResult();
        if (r != null) otherPipeline = r.getPipelineIndex() != pipeline;
        if (r == null || otherPipeline) {
            inputs.clearTarget();
            inputs.fresh = false;
            inputs.status = !running ? "STOPPED" : !inputs.connected ? "DISCONNECTED"
                    : r != null ? "OTHER_PIPELINE" : "NO_TAGS";
            return;
        }
        // the driver's own time stamps say when an answer came, also when the picture in it is an old one
        long now = System.nanoTime();
        double picture = r.getTimestamp();
        inputs.fresh = picture != lastPicture;
        if (inputs.fresh) {
            lastPicture = picture;
            receivedNanos = now - r.getStaleness() * 1000000;
        }
        double staleMs = (now - receivedNanos) / 1e6;
        double latency = r.getCaptureLatency() + r.getTargetingLatency();
        inputs.latencyMs = latency;
        inputs.captureAgeMs = latency + staleMs;
        inputs.captureNanos = receivedNanos - (long) (latency * 1e6);
        inputs.pipeline = r.getPipelineIndex();

        inputs.clearTarget();
        inputs.valid = r.isValid();
        if (inputs.valid) {
            inputs.txDeg = r.getTx();
            inputs.tyDeg = r.getTy();
            inputs.taPct = r.getTa();
        }
        List<LLResultTypes.FiducialResult> tags = r.getFiducialResults();
        if (tags != null) {
            for (int i = 0; i < tags.size(); i++) {
                LLResultTypes.FiducialResult f = tags.get(i);
                if (f != null) inputs.addTag(f.getFiducialId());
            }
        }

        int poseTags = r.getBotposeTagCount();
        boolean headingOld = headingGiven && now - headingTakenNanos >= HEADING_OLD_MS * 1e6;
        if (inputs.valid && poseTags > 0 && !headingOld) {
            Pose3D pose = headingGiven ? r.getBotpose_MT2() : r.getBotpose();
            Position p = pose == null ? null : pose.getPosition();
            YawPitchRollAngles o = pose == null ? null : pose.getOrientation();
            if (p != null && o != null) {
                double heading = o.getYaw(AngleUnit.RADIANS);
                // the driver reports meters; read the position's own unit when it has one
                double x = p.unit != null ? DistanceUnit.INCH.fromUnit(p.unit, p.x) : p.x * IN_PER_M;
                double y = p.unit != null ? DistanceUnit.INCH.fromUnit(p.unit, p.y) : p.y * IN_PER_M;
                // all zero: the Limelight did not compute MegaTag2 (no robot heading yet)
                if (finite(x) && finite(y) && finite(heading) && !(x == 0 && y == 0 && heading == 0)) {
                    inputs.hasPose = true;
                    inputs.x = x;
                    inputs.y = y;
                    inputs.headingRad = heading;
                    inputs.headingMeasured = !headingGiven;
                    inputs.frame = "ftc";
                    inputs.poseTagCount = poseTags;
                    double dist = r.getBotposeAvgDist();
                    inputs.avgRangeIn = dist > 0 ? dist * IN_PER_M : Double.NaN;
                    double[] sd = headingGiven ? r.getStddevMt2() : r.getStddevMt1();
                    if (sd != null && sd.length >= 6) {
                        inputs.stdDevs[0] = sd[0] * IN_PER_M;
                        inputs.stdDevs[1] = sd[1] * IN_PER_M;
                        inputs.stdDevs[2] = Math.toRadians(sd[5]);
                    }
                }
            }
        }
        inputs.status = !running ? "STOPPED" : !inputs.connected ? "DISCONNECTED" : staleMs > STALE_MS ? "STALE"
                : !inputs.valid ? "NO_TAGS" : headingOld ? "NO_HEADING" : "OK";
    }

    @Override
    public void stop() {
        stopped = true;
        sender.interrupt();
        limelight.stop();
    }

    private static boolean finite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
