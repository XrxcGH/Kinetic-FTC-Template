package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.Test;

import java.lang.reflect.Field;
import java.net.InetAddress;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.concurrent.BlockingQueue;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.locks.LockSupport;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

/** Which of a Limelight's two poses is used: the one that takes the heading it is given, or the one that measures it. */
public class LimelightVisionIOTest {
    /** The camera, seen by the SDK. */
    public static final class Camera extends Limelight3A {
        /** The headings that reached it, and whether it answers and is plugged in. */
        final BlockingQueue<Double> given = new LinkedBlockingQueue<Double>();
        public volatile boolean hangs;
        volatile boolean connected = true;
        /** The camera sends the same picture again and again. */
        boolean frozen;
        private int picture;
        private volatile int pipeline = 9; // from another program

        public Camera() {
            super(null, null, InetAddress.getLoopbackAddress());
        }

        @Override
        public void start() {
        }

        @Override
        public boolean isRunning() {
            return true;
        }

        @Override
        public boolean isConnected() {
            return connected;
        }

        @Override
        public boolean pipelineSwitch(int index) {
            answer();
            pipeline = index;
            return true;
        }

        @Override
        public boolean updateRobotOrientation(double yaw) {
            given.add(yaw);
            return answer();
        }

        private boolean answer() {
            while (hangs) LockSupport.parkNanos(1000000); // as the SDK, which waits up to 15 seconds for an answer
            return true;
        }

        @Override
        public LLResult getLatestResult() {
            try { // the constructor needs Android's JSON
                Field f = Class.forName("sun.misc.Unsafe").getDeclaredField("theUnsafe");
                f.setAccessible(true);
                Result r = (Result) f.getType().getMethod("allocateInstance", Class.class).invoke(f.get(null), Result.class);
                r.picture = frozen ? picture : ++picture;
                r.pipeline = pipeline;
                return r;
            } catch (ReflectiveOperationException e) {
                throw new AssertionError(e);
            }
        }
    }

    /** Two tags. MegaTag1 measures a heading of 40 degrees, and MegaTag2 says what it was given: 90 degrees. */
    public static final class Result extends LLResult {
        private int picture, pipeline;

        Result() throws Exception {
            super(null);
        }

        private static Pose3D at(double xIn, double yawDeg) {
            return new Pose3D(new Position(DistanceUnit.INCH, xIn, 20, 0, 0),
                    new YawPitchRollAngles(AngleUnit.DEGREES, yawDeg, 0, 0, 0));
        }

        @Override
        public Pose3D getBotpose() {
            return at(1, 40);
        }

        @Override
        public Pose3D getBotpose_MT2() {
            return at(2, 90);
        }

        @Override
        public double[] getStddevMt1() {
            return new double[]{0.1, 0.1, 0, 0, 0, 5};
        }

        @Override
        public double[] getStddevMt2() {
            return new double[]{0.01, 0.01, 0, 0, 0, 999};
        }

        @Override
        public int getBotposeTagCount() {
            return 2;
        }

        @Override
        public double getBotposeAvgDist() {
            return 1;
        }

        @Override
        public boolean isValid() {
            return true;
        }

        @Override
        public long getStaleness() {
            return 5;
        }

        @Override
        public double getCaptureLatency() {
            return 10;
        }

        @Override
        public double getTargetingLatency() {
            return 10;
        }

        @Override
        public int getPipelineIndex() {
            return pipeline;
        }

        /** The camera's own time of the picture. */
        @Override
        public double getTimestamp() {
            return 20 * picture;
        }

        /** The time of receipt: new in each answer, also when the picture is old. */
        @Override
        public long getControlHubTimeStamp() {
            return System.nanoTime();
        }

        @Override
        public double getTx() {
            return 0;
        }

        @Override
        public double getTy() {
            return 0;
        }

        @Override
        public double getTa() {
            return 2;
        }

        @Override
        public List<LLResultTypes.FiducialResult> getFiducialResults() {
            return new ArrayList<LLResultTypes.FiducialResult>();
        }
    }

    /** Waits until the camera took a heading, so that MegaTag2 can be used. */
    private static VisionIO.Inputs untilStatus(LimelightVisionIO io, String status) throws Exception {
        VisionIO.Inputs in = new VisionIO.Inputs();
        for (int i = 0; i < 1000 && !status.equals(in.status); i++) {
            Thread.sleep(2);
            io.updateInputs(in);
        }
        assertEquals(status, in.status);
        return in;
    }

    private void check(LimelightVisionIO io, double xIn, double headingDeg, double sdDeg) {
        VisionIO.Inputs in = new VisionIO.Inputs();
        io.updateInputs(in);
        assertTrue(in.hasPose);
        assertEquals(xIn, in.x, 1e-6);
        assertEquals(20, in.y, 1e-6);
        assertEquals(headingDeg, Math.toDegrees(in.headingRad), 1e-6);
        assertEquals(sdDeg, Math.toDegrees(in.stdDevs[2]), 1e-6);
        assertEquals("only MegaTag1 measures the heading", xIn == 1, in.headingMeasured);
    }

    @Test
    public void theHeadingIsMeasuredUntilTheRobotGivesOne() throws Exception {
        Camera camera = new Camera();
        LimelightVisionIO io = new LimelightVisionIO(camera);
        untilStatus(io, "OK");
        check(io, 1, 40, 5);
        io.setRobotHeading(90);
        assertEquals((Double) 90.0, camera.given.poll(5, TimeUnit.SECONDS));
        untilStatus(io, "OK");
        check(io, 2, 90, 999);
        io.setRobotHeading(Double.NaN); // the odometry lost it
        check(io, 1, 40, 5);
        io.stop();
    }

    /** The camera answers with the same old picture: it counts once, and after a second it is no picture of now. */
    @Test
    public void aPictureCountsOnceAndGrowsOld() throws Exception {
        Camera camera = new Camera();
        LimelightVisionIO io = new LimelightVisionIO(camera);
        VisionIO.Inputs in = untilStatus(io, "OK");
        for (int i = 0; i < 3; i++) {
            io.updateInputs(in);
            assertTrue(in.fresh);
        }
        camera.frozen = true;
        long taken = in.captureNanos;
        io.updateInputs(in);
        assertFalse(in.fresh);
        assertEquals("OK", in.status);
        assertEquals(taken, in.captureNanos);
        Thread.sleep(1050);
        io.updateInputs(in);
        assertEquals("STALE", in.status);
        assertTrue(in.captureAgeMs > 1000);
        camera.frozen = false;
        io.updateInputs(in);
        assertEquals("OK", in.status);
        io.stop();
    }

    /** The camera starts on the pipeline that it used last. Nothing it sees there is used. */
    @Test(timeout = 10000)
    public void picturesOfAnotherPipelineAreNotUsed() throws Exception {
        int before = RobotConstants.Vision.PIPELINE;
        RobotConstants.Vision.PIPELINE = 3;
        Camera camera = new Camera();
        camera.hangs = true;
        LimelightVisionIO io = new LimelightVisionIO(camera);
        RobotConstants.Vision.PIPELINE = before;
        VisionIO.Inputs in = untilStatus(io, "OTHER_PIPELINE");
        assertFalse(in.valid || in.hasPose || in.fresh);
        camera.hangs = false;
        assertTrue(untilStatus(io, "OK").hasPose);
        io.stop();
    }

    /** MegaTag2 would work with the last heading that the camera took, so there is no pose until it takes a new one. */
    @Test(timeout = 10000)
    public void aCameraThatTakesNoHeadingGivesNoPose() throws Exception {
        Camera camera = new Camera();
        LimelightVisionIO io = new LimelightVisionIO(camera);
        io.setRobotHeading(1);
        assertTrue(untilStatus(io, "OK").hasPose);
        camera.hangs = true;
        io.setRobotHeading(2);
        VisionIO.Inputs in = untilStatus(io, "NO_HEADING");
        assertFalse(in.hasPose);
        assertTrue("it still sees the tags", in.valid);
        camera.hangs = false;
        assertTrue(untilStatus(io, "OK").hasPose);
        io.stop();
    }

    /** The thread that sends the requests ends with the OpMode, also when the camera did not answer at STOP. */
    @Test(timeout = 10000)
    public void theThreadEndsAfterStop() throws Exception {
        for (int hangs = 0; hangs < 2; hangs++) {
            Set<Thread> before = Thread.getAllStackTraces().keySet();
            Camera camera = new Camera();
            camera.hangs = hangs == 1;
            LimelightVisionIO io = new LimelightVisionIO(camera);
            Set<Thread> its = new HashSet<Thread>(Thread.getAllStackTraces().keySet());
            its.removeAll(before);
            assertEquals(1, its.size());
            if (hangs == 0) untilStatus(io, "OK"); // now it waits for a heading
            io.stop();
            camera.hangs = false;
            Thread sender = its.iterator().next();
            sender.join(5000);
            assertFalse(sender.isAlive());
        }
    }

    /** The camera takes a heading and does not answer. The loop goes on, and later the camera gets the newest heading only. */
    @Test(timeout = 10000)
    public void aCameraThatHangsDoesNotStopTheLoop() throws Exception {
        Camera camera = new Camera();
        LimelightVisionIO io = new LimelightVisionIO(camera);
        untilStatus(io, "OK");
        camera.hangs = true;
        io.setRobotHeading(1);
        assertEquals((Double) 1.0, camera.given.poll(5, TimeUnit.SECONDS));
        for (int deg = 2; deg <= 50; deg++) io.setRobotHeading(deg);
        assertNull("one request at a time", camera.given.poll(50, TimeUnit.MILLISECONDS));
        camera.hangs = false;
        assertEquals("the newest", (Double) 50.0, camera.given.poll(5, TimeUnit.SECONDS));
        io.stop();
    }

    @Test(timeout = 10000)
    public void nothingIsSentToACameraThatIsNotConnectedOrAfterStop() throws Exception {
        Camera camera = new Camera();
        LimelightVisionIO io = new LimelightVisionIO(camera);
        untilStatus(io, "OK");
        camera.connected = false;
        io.setRobotHeading(1);
        assertNull(camera.given.poll(50, TimeUnit.MILLISECONDS));
        camera.connected = true;
        camera.hangs = true;
        io.setRobotHeading(2);
        assertEquals((Double) 2.0, camera.given.poll(5, TimeUnit.SECONDS));
        io.setRobotHeading(3); // it waits when the OpMode ends
        io.stop();
        camera.hangs = false;
        assertNull(camera.given.poll(50, TimeUnit.MILLISECONDS));
    }
}