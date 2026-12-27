package org.firstinspires.ftc.teamcode.subsystems.localization;

import com.kinetic.auto.KineticDrivetrains;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.Catalog;
import org.firstinspires.ftc.teamcode.hardware.Resolved;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

/**
 * The dead-wheel localizers end to end with fake encoders and a fake IMU, using RobotConstants' default geometry
 * (the resolved ticks per inch, pod positions): pose, velocity, setPose, the pose source view, and a vision
 * correction.
 */
public class DeadWheelLocalizerTest {
    private static double ticksPerIn;
    private static final double LEFT_Y = RobotConstants.Localizer.PAR_LEFT_Y_IN;
    private static final double RIGHT_Y = RobotConstants.Localizer.PAR_RIGHT_Y_IN;
    private static final double PERP_X = RobotConstants.Localizer.PERP_X_IN;

    private final ExampleConstants constants = new ExampleConstants();

    @Before
    public void setUp() {
        constants.install();
        ticksPerIn = Resolved.fromConstants().deadWheelTicksPerIn();
    }

    @After
    public void tearDown() {
        constants.restore();
    }

    static final class FakeEncoder implements Localizers.Encoder {
        double ticks, ticksPerS;
        boolean silent;

        @Override
        public double position() {
            if (silent) throw new IllegalStateException("the hub does not answer");
            return ticks;
        }

        @Override
        public double velocity() {
            return ticksPerS;
        }

        void rollInches(double in) {
            ticks += in * ticksPerIn;
        }
    }

    static final class FakeImu implements Localizers.HeadingSensor {
        double heading;

        @Override
        public double headingRad() {
            return heading;
        }
    }

    private static void assertPose(double x, double y, double h, double[] p) {
        assertEquals("x", x, p[0], 1e-6);
        assertEquals("y", y, p[1], 1e-6);
        assertEquals("heading", h, p[2], 1e-6);
    }

    @Test
    public void threeWheelsTrackAnArcAndASpin() {
        FakeEncoder l = new FakeEncoder(), r = new FakeEncoder(), p = new FakeEncoder();
        ThreeDeadWheelLocalizer loc = new ThreeDeadWheelLocalizer(l, r, p, null);
        loc.update(0); // the first reading only sets the reference
        assertPose(0, 0, 0, loc.pose());
        // a counterclockwise quarter circle of radius 20 in, in ten steps
        double dTheta = Math.PI / 20;
        for (int i = 1; i <= 10; i++) {
            double arc = 20 * dTheta;
            l.rollInches(arc - LEFT_Y * dTheta);
            r.rollInches(arc - RIGHT_Y * dTheta);
            p.rollInches(PERP_X * dTheta);
            loc.update(i * 100);
        }
        assertPose(20, 20, Math.PI / 2, loc.pose());
        // then a half turn in place
        l.rollInches(-LEFT_Y * Math.PI / 2);
        r.rollInches(-RIGHT_Y * Math.PI / 2);
        p.rollInches(PERP_X * Math.PI / 2);
        loc.update(1200);
        assertPose(20, 20, Math.PI, loc.pose());
        assertEquals(Localizers.DEAD_WHEELS_3, loc.type());
    }

    /** The pods jump and the hub IMU is well: the driver keeps field-centric driving. */
    @Test
    public void aPodThatJumpsLeavesTheImusHeading() {
        FakeEncoder par = new FakeEncoder(), perp = new FakeEncoder();
        FakeImu imu = new FakeImu();
        TwoDeadWheelLocalizer loc = new TwoDeadWheelLocalizer(par, perp, imu, null);
        for (int i = 0; i < 20; i++) loc.update(i * 20);
        par.rollInches(100);
        for (int i = 20; i < 60; i++) {
            imu.heading += 0.02;
            loc.update(i * 20);
        }
        assertTrue(loc.poseLost());
        assertFalse(loc.status(), loc.headingLost());
        assertEquals(0.8, loc.pose()[2], 1e-6);
    }

    /** The pods' hub is silent, and the hub IMU goes on: its turn counts once, also after the pose was set. */
    @Test
    public void aTurnDuringASilentHubCountsOnce() {
        for (double deg : new double[]{9, 30, 60}) {
            FakeEncoder par = new FakeEncoder(), perp = new FakeEncoder();
            FakeImu imu = new FakeImu();
            TwoDeadWheelLocalizer loc = new TwoDeadWheelLocalizer(par, perp, imu, null);
            loc.update(0);
            loc.setPose(10, 20, Math.PI / 2);
            for (int i = 1; i < 20; i++) loc.update(i * 20);
            par.silent = perp.silent = true;
            for (int i = 20; i < 50; i++) {
                imu.heading += Math.toRadians(deg) / 30;
                loc.update(i * 20);
            }
            assertTrue(loc.poseLost());
            assertFalse(loc.status(), loc.headingLost());
            assertEquals(Math.PI / 2 + Math.toRadians(deg), loc.pose()[2], 1e-6);
            par.silent = perp.silent = false;
            for (int i = 50; i < 70; i++) loc.update(i * 20);
            assertTrue(loc.poseLost());
            assertFalse(loc.headingLost());
            assertEquals(Math.PI / 2 + Math.toRadians(deg), loc.pose()[2], 1e-6);
        }
    }

    /** A hub that restarts gives a heading of 0 again, while the robot faces 90 degrees. */
    @Test
    public void anImuThatStartsAgainLosesTheHeading() {
        FakeImu imu = new FakeImu();
        TwoDeadWheelLocalizer loc = new TwoDeadWheelLocalizer(new FakeEncoder(), new FakeEncoder(), imu, null);
        loc.update(0);
        for (int i = 1; i <= 45; i++) {
            imu.heading = Math.toRadians(2 * i);
            loc.update(i * 20);
        }
        assertFalse(loc.poseLost());
        imu.heading = 0;
        for (int i = 46; i < 70; i++) loc.update(i * 20);
        assertTrue(loc.poseLost());
        assertTrue(loc.headingLost());
        assertTrue(loc.status(), loc.status().contains("heading jumped"));
    }

    @Test
    public void threeWheelVelocityIsFieldRelative() {
        FakeEncoder l = new FakeEncoder(), r = new FakeEncoder(), p = new FakeEncoder();
        ThreeDeadWheelLocalizer loc = new ThreeDeadWheelLocalizer(l, r, p, null);
        loc.setPose(0, 0, Math.PI / 2);
        // 10 in/s forward while facing +y
        l.ticksPerS = 10 * ticksPerIn;
        r.ticksPerS = 10 * ticksPerIn;
        loc.update(0);
        assertPose(0, 10, 0, loc.velocity());
    }

    /** Three and two dead wheels at 70 in/s, while reads fail for 100, 150, and 200 ms (slow loops). */
    @Test
    public void aGlitchAtFullSpeedLosesNothing() {
        for (int gap = 100; gap <= 200; gap += 50) {
            for (int type = 0; type < 2; type++) {
                final boolean[] failing = new boolean[1];
                final double[] rolled = new double[1];
                final double perIn = ticksPerIn;
                Localizers.Encoder wheel = new Localizers.Encoder() {
                    @Override
                    public double position() {
                        if (failing[0]) throw new IllegalStateException("no reply");
                        return rolled[0] * perIn;
                    }

                    @Override
                    public double velocity() {
                        return 0;
                    }
                };
                FakeEncoder side = new FakeEncoder();
                Localizers.Base loc = type == 0 ? new ThreeDeadWheelLocalizer(wheel, wheel, side, null)
                        : new TwoDeadWheelLocalizer(wheel, side, new FakeImu(), null);
                double ms = 1000;
                for (int i = 0; i < 20; i++) {
                    rolled[0] += 1.4;
                    loc.update(ms += 20);
                }
                failing[0] = true;
                loc.update(ms + gap / 3.0);
                loc.update(ms + gap * 2 / 3.0);
                failing[0] = false;
                rolled[0] += 0.07 * gap;
                loc.update(ms + gap);
                assertEquals(gap + " ms, type " + type, false, loc.poseLost());
                assertEquals("nothing is missing", 19 * 1.4 + 0.07 * gap, loc.pose()[0], 1e-6);
                assertEquals("READY after the glitch", false, loc.status().startsWith("error"));
            }
        }
    }

    @Test
    public void twoWheelsTrackWithTheImu() {
        FakeEncoder par = new FakeEncoder(), perp = new FakeEncoder();
        FakeImu imu = new FakeImu();
        TwoDeadWheelLocalizer loc = new TwoDeadWheelLocalizer(par, perp, imu, null);
        loc.update(0);
        double dTheta = Math.PI / 20;
        for (int i = 1; i <= 10; i++) {
            par.rollInches(20 * dTheta - LEFT_Y * dTheta);
            perp.rollInches(PERP_X * dTheta);
            imu.heading += dTheta;
            loc.update(i * 10);
        }
        assertPose(20, 20, Math.PI / 2, loc.pose());
        // the turn rate comes from the IMU's change over the loop time: pi/20 per 10 ms
        assertEquals(Math.PI / 20 / 0.01, loc.velocity()[2], 1e-6);
        assertEquals(Localizers.DEAD_WHEELS_2, loc.type());
    }

    @Test
    public void setPoseMovesThePoseAndLaterMotionCountsFromIt() {
        FakeEncoder par = new FakeEncoder(), perp = new FakeEncoder();
        FakeImu imu = new FakeImu();
        imu.heading = 1.0; // the IMU's own zero does not matter
        TwoDeadWheelLocalizer loc = new TwoDeadWheelLocalizer(par, perp, imu, null);
        loc.update(0);
        loc.setPose(10, 20, Math.PI / 2);
        par.rollInches(5);
        loc.update(100);
        assertPose(10, 25, Math.PI / 2, loc.pose());
        loc.reset();
        assertPose(0, 0, 0, loc.pose());
    }

    @Test
    public void poseSourceViewCopiesAndReadsWhenNothingUpdated() {
        FakeEncoder l = new FakeEncoder(), r = new FakeEncoder(), p = new FakeEncoder();
        ThreeDeadWheelLocalizer loc = new ThreeDeadWheelLocalizer(l, r, p, null);
        KineticDrivetrains.PoseSource view = loc.asPoseSource();
        assertSame(view, loc.asPoseSource());
        loc.update(0);
        double[] a = view.pose();
        assertNotSame(loc.pose(), a);
        // nothing called update(): the view reads the encoders itself
        l.rollInches(3);
        r.rollInches(3);
        assertPose(3, 0, 0, view.pose());
        view.setPose(1, 2, 0.5);
        assertPose(1, 2, 0.5, loc.pose());
    }

    @Test
    public void visionCorrectionNudgesThePose() {
        FakeEncoder l = new FakeEncoder(), r = new FakeEncoder(), p = new FakeEncoder();
        VisionCorrection c = new VisionCorrection(true, 2.0, 4.0, 250.0, 1.0, 2.0);
        ThreeDeadWheelLocalizer loc = new ThreeDeadWheelLocalizer(l, r, p, c);
        loc.update(0);
        loc.update(10);
        c.addMeasurement(10, 0, Double.NaN, 10, 1);
        loc.update(20);
        assertTrue(loc.correctedThisLoop());
        assertPose(2, 0, 0, loc.pose()); // gain 0.2
        loc.update(30);
        assertEquals(false, loc.correctedThisLoop());
        assertSame(c, loc.visionCorrection());
    }

    @Test
    public void aSensorErrorKeepsThePoseAndShowsInStatus() {
        FakeEncoder l = new FakeEncoder(), r = new FakeEncoder();
        Localizers.Encoder broken = new Localizers.Encoder() {
            @Override
            public double position() {
                throw new IllegalStateException("unplugged");
            }

            @Override
            public double velocity() {
                return 0;
            }
        };
        ThreeDeadWheelLocalizer loc = new ThreeDeadWheelLocalizer(l, r, broken, null);
        loc.update(0);
        assertPose(0, 0, 0, loc.pose());
        assertTrue(loc.status(), loc.status().contains("unplugged"));
    }

    @Test
    public void anImuGlitchAtStartIsNotATurn() {
        FakeEncoder par = new FakeEncoder(), perp = new FakeEncoder();
        FakeImu imu = new FakeImu();
        imu.heading = Double.NaN; // the first reading fails
        TwoDeadWheelLocalizer loc = new TwoDeadWheelLocalizer(par, perp, imu, null);
        loc.update(0);
        imu.heading = 1.0; // the IMU's real (arbitrary) zero
        loc.update(10);
        par.rollInches(4);
        loc.update(100);
        assertPose(4, 0, 0, loc.pose());
    }

    @Test
    public void aBadTicksPerInchShowsInStatus() {
        double was = RobotConstants.Localizer.DEAD_WHEEL_TICKS_PER_IN;
        FakeEncoder l = new FakeEncoder(), r = new FakeEncoder(), p = new FakeEncoder();
        ThreeDeadWheelLocalizer loc = new ThreeDeadWheelLocalizer(l, r, p, null);
        try {
            RobotConstants.Localizer.DEAD_WHEEL_TICKS_PER_IN = -1;
            loc.update(0);
            assertTrue(loc.status(), loc.status().contains("DEAD_WHEEL_TICKS_PER_IN"));
        } finally {
            RobotConstants.Localizer.DEAD_WHEEL_TICKS_PER_IN = was;
        }
        loc.update(10);
        assertEquals("3 dead wheels", loc.status());
    }

    /**
     * At 0 the ticks per inch come from Setup.ODOMETRY_POD (the SDK's pod resolution x 25.4); a custom pod with the
     * field at 0 has none, which shows in status instead of a frozen pose.
     */
    @Test
    public void aZeroFieldTakesThePodsTicksAndACustomPodHasNone() {
        double was = RobotConstants.Localizer.DEAD_WHEEL_TICKS_PER_IN;
        String pod = RobotConstants.Setup.ODOMETRY_POD;
        try {
            RobotConstants.Localizer.DEAD_WHEEL_TICKS_PER_IN = 0;
            RobotConstants.Setup.ODOMETRY_POD = "gobilda-swingarm";
            double tpi = Catalog.Pod.GOBILDA_SWINGARM.ticksPerMm * 25.4;
            FakeEncoder l = new FakeEncoder(), r = new FakeEncoder(), p = new FakeEncoder();
            TwoDeadWheelLocalizer two = new TwoDeadWheelLocalizer(l, p, new FakeImu(), null);
            ThreeDeadWheelLocalizer three = new ThreeDeadWheelLocalizer(l, r, p, null);
            two.update(0);
            three.update(0);
            l.ticks = 2 * tpi;
            r.ticks = 2 * tpi;
            two.update(10);
            three.update(10);
            assertPose(2, 0, 0, two.pose());
            assertPose(2, 0, 0, three.pose());

            RobotConstants.Setup.ODOMETRY_POD = "custom";
            ThreeDeadWheelLocalizer custom = new ThreeDeadWheelLocalizer(l, r, p, null);
            custom.update(20);
            assertTrue(custom.status(), custom.status().contains("DEAD_WHEEL_TICKS_PER_IN is 0.0"));
            RobotConstants.Localizer.DEAD_WHEEL_TICKS_PER_IN = 336.9; // typed: read on the next loop
            custom.update(30);
            assertEquals("3 dead wheels", custom.status());
        } finally {
            RobotConstants.Localizer.DEAD_WHEEL_TICKS_PER_IN = was;
            RobotConstants.Setup.ODOMETRY_POD = pod;
        }
    }
}
