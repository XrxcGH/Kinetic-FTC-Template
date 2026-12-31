// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.Kinetic;
import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticCommands;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.FakeHardwareMap;
import org.firstinspires.ftc.teamcode.FakePinpoint;
import org.firstinspires.ftc.teamcode.PoseHandoff;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.localization.DeadWheelMath;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.IMU;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.PAR_LEFT;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/**
 * A whole auto (24 in forward from (60, 12)) on a simulated robot, with an odometry wheel or a gyro that stops counting
 * or counts backward. The auto must stop, and a healthy one must finish. A simulation, not a real robot: the distances
 * only show the size of the problem.
 */
public class DeadPodRunTest {
    private static final double TOP_SPEED_IN = 66.88;
    private static final double TICKS_PER_IN = 300;

    private final ExampleConstants constants = new ExampleConstants();
    private OpModeRig rig;
    private FakeHardwareMap.Motor left, right, perp;
    private FakeHardwareMap.Imu imu;
    private FakePinpoint pinpoint;
    /** Where the robot really is, and its speeds in its own directions. */
    private final double[] real = {OpModeRig.START_X, OpModeRig.START_Y, Math.PI / 2};
    private final double[] speed = new double[3];
    /** How each pod counts: 1 is right, 0 is dead, and -1 is backward. */
    private double leftCounts = 1, rightCounts = 1, perpCounts = 1;
    private boolean imuDead, driveEncoders, wall;
    /** The Pinpoint's x and y stand still. */
    private boolean pinpointFrozen;
    /** Whose wheel each drive encoder counts (front left, front right, back left, back right), and in which direction. */
    private int[] countsWheel = {0, 1, 2, 3};
    private double[] wheelCounts = {1, 1, 1, 1};
    /** A simulated clock (seconds): the distances must not depend on how busy the computer is. */
    private final double[] nowS = {1000};
    private double lastS, startS;
    /** Something moves the whole robot with it: inches per second forward and to the left, from when to when (seconds). */
    private double pushForward, pushLeft, pushFromS, pushToS;

    @Before
    public void setUp() {
        constants.install();
        RobotConstants.Localizer.DEAD_WHEEL_TICKS_PER_IN = TICKS_PER_IN;
        OpModeRig.installFiles("none");
        KineticCommands.setClock(() -> nowS[0]);
        KineticAuto.reset();
        PoseHandoff.clear();
    }

    @After
    public void tearDown() {
        if (rig != null) rig.stop();
        OpModeRig.removeFiles();
        KineticAuto.reset();
        Kinetic.setAlliance(null);
        PoseHandoff.clear();
        KineticCommands.setClock(null);
        constants.restore();
    }

    private void start(String localizer) {
        RobotConstants.Localizer.TYPE = localizer;
        rig = new OpModeRig(new AutoMain(), nowS);
        left = rig.hardware.motorOrNew(RobotConstants.Hardware.PAR_LEFT);
        right = rig.hardware.motorOrNew(RobotConstants.Hardware.PAR_RIGHT);
        perp = rig.hardware.motorOrNew(RobotConstants.Hardware.PERP);
        imu = rig.hardware.imu(RobotConstants.Hardware.IMU);
        pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        imu.yawRad = real[2];
        rig.initAndStart();
        startS = lastS = nowS[0];
    }

    /** Runs the auto for up to this many seconds, or until it ends. */
    private void run(double seconds) {
        double end = nowS[0] + seconds;
        while (nowS[0] < end && "running".equals(KineticAuto.status())) {
            move();
            rig.loop(1);
        }
    }

    private void move() {
        double dt = nowS[0] - lastS;
        lastS = nowS[0];
        FakeHardwareMap.Motor[] m = {rig.frontLeft, rig.frontRight, rig.backLeft, rig.backRight};
        double fl = m[0].power, fr = m[1].power, bl = m[2].power, br = m[3].power;
        double share = Math.min(1, dt / 0.1);
        speed[0] += share * ((fl + fr + bl + br) / 4 * TOP_SPEED_IN - speed[0]);
        speed[1] += share * ((-fl + fr + bl - br) / 4 * TOP_SPEED_IN - speed[1]);
        speed[2] += share * ((-fl + fr - bl + br) / 4 * TOP_SPEED_IN / 13.5 - speed[2]);
        if (wall && real[1] > 20) speed[0] = speed[1] = speed[2] = 0;
        double dx = speed[0] * dt, dy = speed[1] * dt, turn = speed[2] * dt;
        double t = nowS[0] - startS;
        if (t > pushFromS && t < pushToS) {
            dx += pushForward * dt;
            dy += pushLeft * dt;
        }
        DeadWheelMath.integrate(real, dx, dy, turn);
        boolean pods = RobotConstants.Localizer.TYPE.startsWith("deadWheels");
        if (pods) {
            left.rawTicks += leftCounts * TICKS_PER_IN * (dx - RobotConstants.Localizer.PAR_LEFT_Y_IN * turn);
            right.rawTicks += rightCounts * TICKS_PER_IN * (dx - RobotConstants.Localizer.PAR_RIGHT_Y_IN * turn);
            perp.rawTicks += perpCounts * TICKS_PER_IN * (dy + RobotConstants.Localizer.PERP_X_IN * turn);
        }
        imu.yawRad = DeadWheelMath.wrap(real[2]);
        imu.failing = imuDead;
        if (pinpointFrozen) pinpoint.headingRad = (float) real[2];
        else pinpoint.pose(real[0], real[1], real[2]);
        if (!driveEncoders) return;
        if (dt <= 0) return;
        double f = dx / dt, l = dy / dt, w = 13.5 * speed[2];
        double[] wheels = {f - l - w, f + l + w, f + l - w, f - l + w};
        for (int i = 0; i < 4; i++) {
            if (pods && (m[i] == left || m[i] == right || m[i] == perp)) continue; // this port counts the dead wheel
            double ticksPerS = wheelCounts[i] * wheels[countsWheel[i]] / (Math.PI * 4.094) * 537.7;
            m[i].rawTicksPerS = m[i].direction == DcMotorSimple.Direction.REVERSE ? -ticksPerS : ticksPerS;
            m[i].rawTicks += m[i].rawTicksPerS * dt;
        }
    }

    private void assertFinishes() {
        run(8);
        assertEquals(rig.screen.toString(), "finished", KineticAuto.status());
    }

    private void assertFinished() {
        assertFinishes();
        assertEquals("x", OpModeRig.START_X, real[0], 2);
        assertEquals("y", 36, real[1], 2);
    }

    private void assertStopped(String reason, double farthest) {
        run(8);
        assertEquals(rig.screen.toString(), "error", KineticAuto.status());
        assertEquals(0, rig.drivePower(), 0);
        assertTrue(rig.screen.toString(), rig.screen.toString().contains(reason));
        double way = Math.hypot(real[0] - OpModeRig.START_X, real[1] - OpModeRig.START_Y);
        assertTrue("it went " + way + " in", way < farthest);
    }

    @Test
    public void healthyPodsFinishTheAuto() {
        start("deadWheels3");
        assertFinished();
    }

    @Test
    public void healthyPodsAndTheImuFinishTheAuto() {
        start("deadWheels2");
        assertFinished();
    }

    /** Ends this run and puts the robot back on the start, for another one in the same test. */
    private void again(String drivetrain, int headingDeg) {
        if (rig != null) rig.stop();
        rig = null;
        tearDown();
        setUp();
        OpModeRig.installFiles("none", drivetrain, headingDeg);
        KineticAuto.reset();
        real[0] = OpModeRig.START_X;
        real[1] = OpModeRig.START_Y;
        real[2] = Math.toRadians(headingDeg);
        speed[0] = speed[1] = speed[2] = 0;
        leftCounts = rightCounts = perpCounts = 1;
        pinpointFrozen = false;
        wheelCounts = new double[]{1, 1, 1, 1};
        countsWheel = new int[]{0, 1, 2, 3};
        pushForward = pushLeft = pushFromS = pushToS = 0;
    }

    @Test
    public void aHealthyPinpointFinishesTheAutoWithAndWithoutDriveEncoders() {
        start("pinpoint");
        assertFinished();
        again("mecanum", 90);
        driveEncoders = true;
        start("pinpoint");
        assertFinished();
    }

    /** The drive encoders only say whether the wheels roll. One that counts backward must not stop a healthy auto. */
    @Test
    public void backwardDriveEncodersDoNotStopAHealthyAuto() {
        driveEncoders = true;
        for (double[] counts : new double[][]{{-1, 1, 1, 1}, {-1, 1, -1, 1}, {-1, -1, -1, -1}}) {
            again("mecanum", 90);
            wheelCounts = counts;
            start("pinpoint");
            assertFinished();
        }
    }

    /** Two swapped encoder cables: driving sideways, the wheels then seem to turn the robot. */
    @Test
    public void swappedDriveEncodersDoNotHideADeadPod() {
        driveEncoders = true;
        again("mecanum", 0);
        countsWheel = new int[]{1, 0, 3, 2};
        start("pinpoint");
        assertFinished();
        again("mecanum", 0);
        countsWheel = new int[]{1, 0, 3, 2};
        start("pinpoint");
        run(0.4);
        pinpointFrozen = true;
        assertStopped("does not count", 30);
    }

    @Test
    public void aTankDriveStopsForADeadOrReversedPodToo() {
        again("tank", 90);
        start("deadWheels3");
        assertFinished();
        again("tank", 90);
        start("deadWheels3");
        run(0.4);
        leftCounts = 0;
        assertStopped("the left dead wheel (" + PAR_LEFT + ") does not count", 24);
        again("tank", 90);
        leftCounts = -1;
        start("deadWheels3");
        assertStopped("the left dead wheel (" + PAR_LEFT + ") counts the wrong way", 24);
    }

    @Test
    public void aTankDriveAgainstAWallKeepsItsPose() {
        again("tank", 90);
        driveEncoders = true;
        wall = true;
        start("pinpoint");
        run(2);
        assertFalse(rig.screen.toString(), rig.screen.toString().contains("POSE LOST"));
        assertTrue("it reached the wall", real[1] > 20);
    }

    private void startLeg(String localizer, double lengthIn, int headingDeg) {
        again("mecanum", headingDeg);
        OpModeRig.installFiles("none", "mecanum", headingDeg, lengthIn);
        KineticAuto.reset();
        start(localizer);
    }

    /** From 12 in on, a wheel that is dead from the start stops the auto. HARDWARE.md says that a shorter leg is not judged. */
    @Test
    public void aDeadPodStopsALegOf12InchesOrMore() {
        for (double length : new double[]{12, 16, 24}) {
            startLeg("deadWheels2", length, 90);
            leftCounts = 0;
            assertStopped("the parallel dead wheel (" + PAR_LEFT + ") does not count", 45);
        }
    }

    @Test
    public void healthyShortLegsFinishWithTheirPose() {
        for (String localizer : new String[]{"pinpoint", "deadWheels2", "deadWheels3"}) {
            for (double length : new double[]{2, 4, 6, 8, 10, 12}) {
                for (int heading : new int[]{90, 0}) { // straight ahead, and sideways
                    startLeg(localizer, length, heading);
                    assertFinishes();
                    assertEquals(localizer + ", " + length + " in", 12 + length, real[1], 2);
                    assertFalse(rig.screen.toString(), rig.screen.toString().contains("POSE LOST"));
                }
            }
        }
    }

    /** The localizer that lives on the drive encoders: it must finish, or stop and name the encoder. */
    @Test
    public void theDriveEncoderLocalizerNoticesEncodersThatCountBackward() {
        driveEncoders = true;
        for (String drivetrain : new String[]{"mecanum", "tank"}) {
            again(drivetrain, 90);
            wheelCounts = new double[]{1, 1, 1, 1};
            start("driveEncoders");
            assertFinished();
            again(drivetrain, 90);
            wheelCounts = new double[]{-1, -1, -1, -1};
            start("driveEncoders");
            assertStopped("counts backward", 24);
        }
    }

    /** The robot faces 45 degrees from the way it drives, so only two wheels do the work. */
    @Test
    public void backwardEncodersOnADiagonalLegStopTheAuto() {
        driveEncoders = true;
        again("mecanum", 45);
        start("driveEncoders");
        assertFinished();
        for (double[] counts : new double[][]{{-1, -1, -1, -1}, {-1, 1, -1, 1}, {1, -1, 1, -1}}) {
            again("mecanum", 45);
            wheelCounts = counts;
            start("driveEncoders");
            assertStopped("counts backward", 24);
        }
    }

    /** The cables of frontLeft and backRight are swapped. The robot curves, and the pose must not say "finished". */
    @Test
    public void swappedCablesOfBothSidesStopAStraightAuto() {
        driveEncoders = true;
        for (int pair = 0; pair < 2; pair++) {
            again("mecanum", 90);
            countsWheel = pair == 0 ? new int[]{3, 1, 2, 0} : new int[]{0, 2, 1, 3};
            wheelCounts = pair == 0 ? new double[]{-1, 1, 1, -1} : new double[]{1, -1, -1, 1};
            start("driveEncoders");
            assertStopped("counts backward", 24);
        }
    }

    /** A loose plug that makes contact again while the robot rolls out: the way before is missing in the pose all the same. */
    @Test
    public void theReasonStaysAndTeleOpGetsNoWrongPose() {
        driveEncoders = true;
        for (int dead = 1; dead <= 2; dead++) { // three look like a healthy robot at a wall
            again("mecanum", 90);
            start("driveEncoders");
            run(0.4);
            for (int i = 0; i < dead; i++) wheelCounts[i] = 0;
            assertStopped("does not count", 24);
            wheelCounts = new double[]{1, 1, 1, 1};
            for (int i = 0; i < 300; i++) {
                move();
                rig.loop(1);
            }
            String screen = rig.screen.toString();
            assertTrue(screen, screen.contains("does not count") && screen.contains("does not know where it is"));
            rig.stop();
            assertFalse(PoseHandoff.take(KineticCommands.nowS(), new double[3]));
        }
    }

    /** Another robot pushes for a moment: not a reason to call an encoder backward. */
    @Test
    public void aPushDoesNotStopADriveEncoderAuto() {
        driveEncoders = true;
        for (double[] push : new double[][]{{-20, 0, 0.05, 0.8}, {0, 20, 0.6, 1.2}, {0, 15, 0.6, 1.2}, {-10, 0, 0, 1}}) {
            again("mecanum", 90);
            pushForward = push[0];
            pushLeft = push[1];
            pushFromS = push[2];
            pushToS = push[3];
            start("driveEncoders");
            assertFinishes();
        }
    }

    @Test
    public void aDeadParallelPodOfThreeStopsTheAuto() {
        start("deadWheels3");
        run(0.4);
        leftCounts = 0;
        assertStopped("the left dead wheel (" + PAR_LEFT + ") does not count", 24);
    }

    @Test
    public void aReversedParallelPodOfThreeStopsTheAuto() {
        leftCounts = -1;
        start("deadWheels3");
        assertStopped("the left dead wheel (" + PAR_LEFT + ") counts the wrong way", 24);
    }

    @Test
    public void aDeadParallelPodOfTwoStopsTheAuto() {
        start("deadWheels2");
        run(0.4);
        leftCounts = 0;
        assertStopped("the parallel dead wheel (" + PAR_LEFT + ") does not count", 40);
    }

    @Test
    public void aReversedParallelPodOfTwoStopsTheAuto() {
        leftCounts = -1;
        start("deadWheels2");
        assertStopped("the parallel dead wheel (" + PAR_LEFT + ") counts the wrong way", 36);
    }

    @Test
    public void aDeadHubImuStopsTheAuto() {
        start("deadWheels2");
        run(0.4);
        imuDead = true;
        assertStopped("the hub IMU gives no heading", 24);
    }

    @Test
    public void encoderCountsThatStartAgainStopTheAuto() {
        start("deadWheels3");
        run(0.4);
        left.rawTicks -= 40 * TICKS_PER_IN;
        right.rawTicks -= 40 * TICKS_PER_IN;
        assertStopped("the encoder counts jumped", 24);
    }

    /** The drive encoders say that the wheels stand still, so the pods are not to blame. */
    @Test
    public void aRobotAgainstAWallKeepsItsPose() {
        driveEncoders = true;
        wall = true;
        start("pinpoint");
        run(2);
        assertFalse(rig.screen.toString(), rig.screen.toString().contains("POSE LOST"));
        assertTrue("it reached the wall", real[1] > 20);
    }
}
