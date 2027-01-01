// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.kinetic.KineticPoseEstimator;
import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticFrames;
import com.kinetic.core.KineticCore;
import com.kinetic.core.LogSink;
import com.kinetic.core.Topic;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.localization.Localizers;
import org.firstinspires.ftc.teamcode.subsystems.localization.VisionCorrection;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

/**
 * Vision with a fake camera and a fake localizer: no target, a frame that is not fresh, a stale frame ignored past
 * MAX_FRAME_AGE_MS, tag positions moved to the robot's center with the camera offsets, the backend switch, ENABLED
 * false, a missing camera, SHADOW never moving the localizer, and APPLY with FUSION_ENABLED moving it through
 * VisionCorrection. The localizer and the camera both use the FTC frame unless a test says otherwise.
 */
public class VisionTest {
    private static final long MS = 1000000L;
    private static final double EPS = 1e-9;

    /** A localizer whose device holds a pose that only writePose (a correction) or the test moves. */
    static final class FakeLocalizer extends Localizers.Base {
        final double[] device = new double[3];
        int writes;

        FakeLocalizer() {
            super(new VisionCorrection());
        }

        @Override
        protected void read(double nowMs) {
            pose[0] = device[0];
            pose[1] = device[1];
            pose[2] = device[2];
        }

        @Override
        protected void writePose(double x, double y, double headingRad) {
            device[0] = x;
            device[1] = y;
            device[2] = headingRad;
            writes++;
        }

        @Override
        protected void startAgain() {
            // this fake never stops
        }

        @Override
        protected String deviceStatus() {
            return "READY";
        }

        @Override
        public String type() {
            return "fake";
        }
    }

    private final ExampleConstants constants = new ExampleConstants();
    private FakeVisionIO camera;
    private FakeLocalizer localizer;
    private Vision vision;

    @Before
    public void setUp() {
        constants.install();
        camera = new FakeVisionIO();
        localizer = new FakeLocalizer();
        vision = new Vision(camera, Vision.WEBCAM, localizer).frame("ftc");
    }

    @After
    public void tearDown() {
        constants.restore();
    }

    /** One robot loop at {@code ms}: localizer, vision, then publishing. */
    private void loop(long ms) {
        localizer.update(ms);
        vision.update(ms * MS);
        localizer.publish();
        vision.publish();
    }

    /** Loops every 10 ms from {@code fromMs} to {@code toMs}, odometry only (the camera sees nothing new). */
    private void odometryOnly(long fromMs, long toMs) {
        for (long t = fromMs; t <= toMs; t += 10) loop(t);
    }

    private static Object topic(String name) {
        Topic t = KineticCore.get().topics().get(name);
        assertNotNull(name + " is published", t);
        return t.value();
    }

    // ------------------------------------------------------------------------------------------------ the camera

    @Test
    public void noTargetLeavesEverythingAlone() {
        odometryOnly(0, 100);
        camera.seeNothing(100 * MS);
        loop(110);
        assertTrue(vision.enabled());
        assertFalse(vision.hasTarget());
        assertFalse(vision.hasPose());
        assertEquals("no pose was given to the estimator", -1, vision.lastDecision());
        assertEquals(Boolean.FALSE, topic("Vision/valid"));
        assertEquals("NO_TAGS", topic("Vision/status"));
        assertEquals(0.0, localizer.pose()[0], 0);
        assertEquals(0.0, vision.estimator().x(), EPS);
        assertEquals("read once per loop", 12, camera.reads);
    }

    /** Turns the pose a robot has in the project's frame into what a perfect camera reports, and back. */
    @Test
    public void aPerfectCameraPoseMovesNothing() {
        RobotConstants.Vision.FUSION_ENABLED = true;
        vision = new Vision(camera, Vision.WEBCAM, localizer).frame("pedro");
        localizer.setPose(60, 12, Math.PI / 2);
        vision.resetPose(60, 12, Math.PI / 2);
        odometryOnly(0, 100);
        double[] ftc = KineticFrames.convertPoint("pedro", "ftc", KineticAuto.project().fieldSizeIn, 60, 12);
        double heading = Math.toRadians(KineticFrames.convertRotation("pedro", "ftc", 90));
        for (int i = 0; i < 20; i++) {
            long ms = 110 + 20 * i;
            camera.see(ftc[0], ftc[1], heading, (ms - 10) * MS, 40, 3, 4);
            loop(ms);
            assertEquals(KineticPoseEstimator.ACCEPTED, vision.lastDecision());
        }
        assertEquals(60, localizer.pose()[0], 0.01);
        assertEquals(12, localizer.pose()[1], 0.01);
        double[] seen = new double[3];
        assertTrue(vision.poseLikeOdometry(seen));
        assertEquals(60, seen[0], EPS);
        assertEquals(12, seen[1], EPS);
        assertEquals(Math.PI / 2, seen[2], EPS);
    }

    @Test
    public void aPoseOutsideTheFieldIsRefused() {
        double half = KineticAuto.project().fieldSizeIn / 2;
        localizer.setPose(half, 0, 0);
        vision.resetPose(half, 0, 0);
        odometryOnly(0, 100);
        camera.see(half + 3, 0, 0, 100 * MS, 40, 3, 4);
        loop(110);
        assertEquals("near the wall", KineticPoseEstimator.ACCEPTED, vision.lastDecision());
        camera.see(half + 9, 0, 0, 120 * MS, 40, 3, 4);
        loop(130);
        assertEquals(KineticPoseEstimator.OUT_OF_FIELD, vision.lastDecision());
    }

    @Test
    public void aSilentCameraFailsAfterASecondAndSeesNothing() {
        for (String status : new String[]{"STALE", "DISCONNECTED", "STOPPED", "OTHER_PIPELINE"}) {
            camera = new FakeVisionIO();
            vision = new Vision(camera, Vision.WEBCAM, localizer).frame("ftc");
            odometryOnly(0, 100);
            camera.see(10, 10, 0, 100 * MS, 40, 3);
            loop(110);
            assertTrue(vision.hasTarget() && vision.hasPose());
            camera.status = status;
            loop(120);
            assertFalse(status, vision.hasTarget() || vision.hasPose());
            assertFalse("a short gap is no fault", vision.failed());
            loop(1100);
            assertFalse(vision.failed());
            loop(1130);
            assertTrue(status, vision.failed());
            camera.status = "OK";
            loop(1140);
            assertFalse(vision.failed());
        }
    }

    @Test
    public void tagsWithoutAPoseArePublishedButNotFused() {
        odometryOnly(0, 100);
        camera.seeTagsOnly(100 * MS, 3, 7);
        loop(110);
        assertTrue(vision.hasTarget());
        assertFalse(vision.hasPose());
        assertEquals(-1, vision.lastDecision());
        assertEquals(Boolean.TRUE, topic("Vision/valid"));
        assertEquals(2.0, (Double) topic("Vision/tagCount"), 0);
    }

    @Test
    public void aFreshPoseIsPublishedAndFusedOnce() {
        odometryOnly(0, 100);
        camera.see(4, 0, 0, 90 * MS, 30, 12);
        loop(110);
        assertTrue(vision.hasPose());
        assertEquals(KineticPoseEstimator.ACCEPTED, vision.lastDecision());
        assertEquals(1, vision.estimator().count(KineticPoseEstimator.ACCEPTED));
        assertEquals(Boolean.TRUE, topic("Vision/valid"));
        assertNotNull(topic("Field/Vision"));
        assertNotNull(topic("Field/" + Vision.FUSED_NAME));
        assertEquals("accepted", topic(Vision.FUSED_NAME + "/decision"));
        // later loops read the same frame again: not fresh, so it is not fused twice
        odometryOnly(120, 200);
        assertEquals(1, vision.estimator().count(KineticPoseEstimator.ACCEPTED));
    }

    @Test
    public void aStaleFrameIsIgnoredPastMaxFrameAge() {
        odometryOnly(0, 1000);
        double fusedX = vision.estimator().x();
        // 300 ms old against the default 250 ms limit
        camera.see(4, 0, 0, 700 * MS, 30, 12);
        loop(1000);
        assertEquals(KineticPoseEstimator.STALE, vision.lastDecision());
        assertEquals(fusedX, vision.estimator().x(), EPS);
        // the limit is read every loop: at 400 ms a 300 ms old frame is used
        RobotConstants.Vision.MAX_FRAME_AGE_MS = 400;
        camera.see(4, 0, 0, 710 * MS, 30, 12);
        loop(1010);
        assertEquals(KineticPoseEstimator.ACCEPTED, vision.lastDecision());
        assertTrue(vision.estimator().x() > fusedX);
    }

    @Test
    public void aCameraErrorTurnsIntoAStatus() {
        odometryOnly(0, 50);
        camera.failure = new IllegalStateException("unplugged");
        loop(60);
        assertEquals("ERROR", vision.status());
        assertFalse(vision.hasTarget());
        camera.failure = null;
        camera.see(1, 0, 0, 60 * MS, 30, 12);
        loop(70);
        assertEquals("OK", vision.status());
    }

    @Test
    public void theLimelightGetsTheHeadingInTheFtcFrame() {
        localizer.device[2] = Math.PI / 2;
        loop(0);
        assertEquals(90.0, camera.lastHeadingDeg, 1e-9);
        // a Pedro-frame localizer: heading 0 there is +90 degrees in the FTC frame
        Vision pedro = new Vision(camera, Vision.LIMELIGHT, localizer).frame("pedro");
        localizer.device[2] = 0;
        localizer.update(10);
        pedro.update(10 * MS);
        assertEquals(90.0, camera.lastHeadingDeg, 1e-9);
        localizer.device[2] = Math.PI;
        localizer.update(20);
        pedro.update(20 * MS);
        assertEquals(-90.0, camera.lastHeadingDeg, 1e-9);
    }

    // ------------------------------------------------------------------------------------------------ geometry

    @Test
    public void tagPositionsMoveToTheRobotCenterWithTheCameraOffsets() {
        double[] out = new double[2];
        // a level camera 6 in forward, on the center line, facing forward: a tag 30 in ahead and 2 in right of it
        RobotConstants.Vision.CAMERA_FORWARD_IN = 6;
        RobotConstants.Vision.CAMERA_RIGHT_IN = 0;
        RobotConstants.Vision.CAMERA_YAW_DEG = 0;
        Vision.tagInRobot(2, 30, out);
        assertEquals(36.0, out[0], EPS);
        assertEquals(-2.0, out[1], EPS);
        // the camera 3 in right of center and facing left (+90): its view's forward is the robot's left, and its
        // right is the robot's front
        RobotConstants.Vision.CAMERA_RIGHT_IN = 3;
        RobotConstants.Vision.CAMERA_YAW_DEG = 90;
        Vision.tagInRobot(2, 30, out);
        assertEquals(8.0, out[0], EPS);
        assertEquals(27.0, out[1], EPS);
        // facing backward (180): a tag ahead of the lens is behind the robot
        RobotConstants.Vision.CAMERA_RIGHT_IN = 0;
        RobotConstants.Vision.CAMERA_YAW_DEG = 180;
        Vision.tagInRobot(0, 30, out);
        assertEquals(-24.0, out[0], EPS);
        assertEquals(0.0, out[1], EPS);
    }

    @Test
    public void theSdkCameraPoseIsRightForwardUpThenYawPitchRoll() {
        double[] c = new double[6];
        Vision.cameraPose(c);
        assertEquals(RobotConstants.Vision.CAMERA_RIGHT_IN, c[0], 0);
        assertEquals(RobotConstants.Vision.CAMERA_FORWARD_IN, c[1], 0);
        assertEquals(RobotConstants.Vision.CAMERA_UP_IN, c[2], 0);
        assertEquals(RobotConstants.Vision.CAMERA_YAW_DEG, c[3], 0);
        assertEquals(RobotConstants.Vision.CAMERA_PITCH_DEG, c[4], 0);
        assertEquals(RobotConstants.Vision.CAMERA_ROLL_DEG, c[5], 0);
        assertEquals("the default camera is level (the SDK's pitch -90)", -90.0, c[4], 0);
    }

    // ------------------------------------------------------------------------------------------------ building

    /** Backends that record which camera was built, and can act as a missing device. */
    private static final class Built implements Vision.Backends {
        final List<String> built = new ArrayList<String>();
        boolean missing;

        @Override
        public VisionIO limelight() {
            built.add(Vision.LIMELIGHT);
            if (missing) throw new IllegalArgumentException("Unable to find a hardware device with name \"limelight\"");
            return new FakeVisionIO();
        }

        @Override
        public VisionIO webcam() {
            built.add(Vision.WEBCAM);
            if (missing) throw new IllegalArgumentException("Unable to find a hardware device with name \"Webcam 1\"");
            return new FakeVisionIO();
        }
    }

    @Test
    public void theBackendSwitchBuildsOneCamera() {
        RobotConstants.Vision.ENABLED = true;
        for (String b : Vision.BACKENDS) {
            RobotConstants.Vision.BACKEND = b;
            Built built = new Built();
            Vision v = Vision.create(built, localizer);
            assertTrue(v.enabled());
            assertEquals(b, v.backend());
            assertEquals(1, built.built.size());
            assertEquals(b, built.built.get(0));
        }
    }

    @Test
    public void anUnknownBackendTurnsVisionOff() {
        RobotConstants.Vision.ENABLED = true;
        RobotConstants.Vision.BACKEND = "Limelight";
        Built built = new Built();
        Vision v = Vision.create(built, localizer);
        assertFalse(v.enabled());
        assertTrue(built.built.isEmpty());
        assertTrue(v.status(), v.status().contains("use limelight or webcam"));
    }

    @Test
    public void aMissingCameraTurnsVisionOffWithOneLine() {
        RobotConstants.Vision.ENABLED = true;
        RobotConstants.Vision.BACKEND = Vision.WEBCAM;
        Built built = new Built();
        built.missing = true;
        final List<String> lines = new ArrayList<String>();
        KineticCore.get().setLogSink(new LogSink() {
            @Override
            public void log(String level, String src, String msg) {
                if (Vision.NAME.equals(src)) lines.add(level + ": " + msg);
            }
        });
        Vision v;
        try {
            v = Vision.create(built, localizer);
            assertFalse(v.enabled());
            assertTrue(v.status(), v.status().startsWith("Vision is off: the webcam \"" + RobotConstants.Hardware.WEBCAM
                    + "\" did not start (Unable to find a hardware device"));
            assertTrue(v.status(), v.status().endsWith("). Check its cable, and its name in the active configuration "
                    + "(RobotConstants.Hardware.WEBCAM)."));
            assertEquals("one plain line", 1, lines.size());
            assertEquals("warn: " + v.status(), lines.get(0));
            RobotConstants.Vision.BACKEND = Vision.LIMELIGHT;
            v = Vision.create(built, localizer);
            assertFalse(v.enabled());
            assertTrue(v.status(), v.status().contains("RobotConstants.Hardware.LIMELIGHT"));
            assertEquals(2, lines.size());
        } finally {
            KineticCore.get().setLogSink(null);
        }
        // the robot keeps running: every call is a no-op
        v.update();
        v.publish();
        v.resetPose(1, 2, 3);
        v.stop();
    }

    @Test
    public void enabledFalseLeavesVisionOut() {
        assertFalse("off by default", RobotConstants.Vision.ENABLED);
        Built built = new Built();
        Vision v = Vision.create(built, localizer);
        assertFalse(v.enabled());
        assertTrue("no camera is built", built.built.isEmpty());
        assertNull(v.estimator());
        assertNull(v.backend());
        assertFalse(v.hasTarget());
        assertEquals("OFF", v.status());
        v.update(5 * MS);
        v.publish();
        assertEquals(-1, v.lastDecision());
    }

    @Test
    public void stopStopsTheCamera() {
        vision.stop();
        assertTrue(camera.stopped);
    }

    // ------------------------------------------------------------------------------------------------ fusion

    @Test
    public void shadowNeverMovesTheLocalizer() {
        RobotConstants.Vision.FUSION_ENABLED = false;
        odometryOnly(0, 100);
        for (long t = 110; t <= 300; t += 10) {
            camera.see(4, 0, 0, (t - 20) * MS, 30, 12);
            loop(t);
            assertFalse(vision.correctionHandedOver());
        }
        assertEquals(KineticPoseEstimator.ACCEPTED, vision.lastDecision());
        assertTrue("the fused pose moved toward the camera", vision.estimator().x() > 1);
        assertEquals("the localizer did not move", 0.0, localizer.pose()[0], 0);
        assertEquals(0, localizer.writes);
        assertEquals(0, localizer.visionCorrection().appliedCount());
        assertEquals("shadow", topic(Vision.FUSED_NAME + "/mode"));
    }

    @Test
    public void applyWithFusionEnabledMovesTheLocalizerThroughVisionCorrection() {
        RobotConstants.Vision.FUSION_ENABLED = true;
        odometryOnly(0, 100);
        camera.see(4, 0, 0, 90 * MS, 30, 12);
        loop(110);
        assertEquals(KineticPoseEstimator.ACCEPTED, vision.lastDecision());
        assertTrue(vision.correctionHandedOver());
        double dx = vision.estimator().correctionX();
        assertTrue("a correction toward the camera: " + dx, dx > 0 && dx < 4);
        assertEquals("not applied until the localizer's next update", 0.0, localizer.pose()[0], 0);
        assertEquals("apply", topic(Vision.FUSED_NAME + "/mode"));

        loop(120);
        assertEquals(dx, localizer.pose()[0], EPS);
        assertEquals("written to the device", dx, localizer.device[0], EPS);
        assertEquals(VisionCorrection.Result.APPLIED, localizer.visionCorrection().lastResult());
        assertEquals(1, localizer.visionCorrection().appliedCount());
        // the estimator saw the localizer jump by its own correction, so it does not count it twice
        assertEquals(localizer.pose()[0], vision.estimator().x(), 1e-6);

        // more frames keep pulling the localizer toward the camera, and stop there
        for (long t = 130; t <= 600; t += 10) {
            camera.see(4, 0, 0, (t - 20) * MS, 30, 12);
            loop(t);
        }
        loop(610);
        double x = localizer.pose()[0];
        // the estimator skips corrections under 0.002 in when it looks for them, so a few thousandths can stay
        assertTrue("the localizer moved most of the way: " + x, x > 3 && x <= 4.01);
        assertEquals(localizer.pose()[0], vision.estimator().x(), 0.01);
    }

    /**
     * A Limelight gives the robot's own heading back, one to five loops late. It works out the position from that, with a tag
     * 70 inches away, so the position is wrong too while the robot turns. The robot drives 72 inches and turns 180 degrees on
     * the way, and then it stands for a second. The camera corrects the position, and it must not turn or shift the pose.
     */
    @Test
    public void aLateHeadingThatTheCameraWasGivenDoesNotTurnThePose() {
        RobotConstants.Vision.FUSION_ENABLED = true;
        camera.headingMeasured = false;
        for (int late = 1; late <= 5; late++) {
            localizer = new FakeLocalizer();
            vision = new Vision(camera, Vision.LIMELIGHT, localizer).frame("ftc");
            double[] given = new double[171];
            double heading = Math.PI / 2;
            localizer.setPose(0, -39, heading); // 3 inches wrong
            vision.resetPose(0, -39, heading);
            for (int i = 0; i <= 170; i++) {
                // the turn starts and stops smoothly, with 140 degrees per second in the middle
                double turn = i <= 100 ? -Math.PI * Math.PI / 200 * Math.sin(Math.PI * i / 100) : 0;
                heading += turn;
                localizer.device[1] += i > 0 && i <= 120 ? 0.6 : 0;
                localizer.device[2] += turn;
                given[i] = localizer.device[2];
                double old = given[Math.max(0, i - late)];
                camera.see(70 * Math.sin(old - given[i]), -36 + 0.6 * Math.min(i, 120), old, i * 20 * MS, 40, 3, 4);
                loop(i * 20);
                // 30 degrees per second for one loop are 0.7 inches at 70 inches, and more while the turn slows down
                assertEquals(late + " loops late", 0, localizer.device[0], late);
            }
            loop(171 * 20);
            assertEquals(late + " loops late", Math.toDegrees(heading), Math.toDegrees(localizer.device[2]), 0.01);
            assertEquals(late + " loops late", 36, localizer.device[1], 0.5);
        }
    }

    /** A webcam measures the heading from the tags, so its poses count in a turn of 60 degrees per second too. */
    @Test
    public void aWebcamPoseCountsInATurn() {
        for (long ms = 0; ms <= 200; ms += 10) {
            localizer.device[2] = Math.toRadians(0.06 * ms);
            if (ms == 150) camera.see(1, 0, Math.toRadians(0.06 * 100), 100 * MS, 40, 3);
            loop(ms);
        }
        assertEquals(KineticPoseEstimator.ACCEPTED, vision.lastDecision());
    }

    /** Two camera poses before the localizer's next update: the second one replaces the first. */
    @Test
    public void twoCameraPosesInOneLoopDoNotAddUp() {
        RobotConstants.Vision.FUSION_ENABLED = true;
        odometryOnly(0, 100);
        for (long t = 110; t <= 120; t += 10) {
            camera.see(4, 0, 0, (t - 20) * MS, 30, 12);
            vision.update(t * MS);
        }
        double fused = vision.estimator().x();
        localizer.update(130);
        assertEquals(fused, localizer.pose()[0], EPS);
    }

    /** Average distance (in) from the true place on a 40 in/s drive back and forth with odometry noise, 25 frames a second. */
    private double averageError(int seed) {
        localizer = new FakeLocalizer();
        vision = new Vision(camera, Vision.WEBCAM, localizer).frame("ftc");
        Random noise = new Random(seed);
        double x = -40, sum = 0;
        localizer.setPose(x, 0, 0);
        vision.resetPose(x, 0, 0);
        for (int i = 1; i <= 1500; i++) {
            double step = i % 100 < 90 ? (i / 100 % 2 == 0 ? 0.8 : -0.8) : 0; // sharp starts and stops
            x += step;
            localizer.device[0] += step + 0.02 * noise.nextGaussian();
            localizer.device[1] += 0.02 * noise.nextGaussian();
            if (i % 2 == 0) {
                camera.see(x + 0.7 * noise.nextGaussian(), 0.7 * noise.nextGaussian(), 0.026 * noise.nextGaussian(),
                        i * 20 * MS, 40, 3, 4);
            }
            loop(i * 20);
            sum += Math.hypot(localizer.pose()[0] - x, localizer.pose()[1]);
        }
        return sum / 1500;
    }

    @Test
    public void theCorrectedPoseDoesNotDriftWithOdometryNoise() {
        RobotConstants.Vision.FUSION_ENABLED = true;
        double sum = 0;
        for (int seed = 1; seed <= 10; seed++) sum += averageError(seed) / 10;
        assertTrue("average error " + sum, sum < 0.8);
    }

    @Test
    public void turningFusionOnWritesTheWholeFusedPoseBack() {
        RobotConstants.Vision.FUSION_ENABLED = false;
        odometryOnly(0, 100);
        for (long t = 110; t <= 600; t += 10) {
            camera.see(4, 0, 0, (t - 20) * MS, 30, 12);
            loop(t);
        }
        assertEquals(0.0, localizer.pose()[0], 0);
        RobotConstants.Vision.FUSION_ENABLED = true;
        camera.see(4, 0, 0, 600 * MS, 30, 12);
        loop(610);
        double fused = vision.estimator().x();
        assertTrue("the fused pose is at the camera's: " + fused, fused > 3);
        loop(620);
        assertEquals("with one correction", fused, localizer.pose()[0], EPS);
        assertEquals(fused, vision.estimator().x(), 1e-6);
    }

    @Test
    public void turningFusionOffStopsTheCorrections() {
        RobotConstants.Vision.FUSION_ENABLED = true;
        odometryOnly(0, 100);
        camera.see(4, 0, 0, 90 * MS, 30, 12);
        loop(110);
        assertTrue(vision.correctionHandedOver());
        RobotConstants.Vision.FUSION_ENABLED = false;
        loop(120);
        assertEquals("VisionCorrection drops it while fusion is off", 0.0, localizer.pose()[0], 0);
        camera.see(4, 0, 0, 110 * MS, 30, 12);
        loop(130);
        assertFalse(vision.correctionHandedOver());
        loop(140);
        assertEquals(0.0, localizer.pose()[0], 0);
        assertNotEquals("the fused pose still shows the camera's pull", 0.0, vision.estimator().x(), 1e-6);
    }

    @Test
    public void resetPoseStartsTheFusedPoseOver() {
        odometryOnly(0, 100);
        localizer.setPose(10, 20, 0.5);
        vision.resetPose(10, 20, 0.5);
        loop(110);
        assertEquals(10.0, vision.estimator().x(), EPS);
        assertEquals(20.0, vision.estimator().y(), EPS);
        assertEquals(0.5, vision.estimator().heading(), EPS);
    }
}
