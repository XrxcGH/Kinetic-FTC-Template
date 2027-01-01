// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.localization;

import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticCommands;
import com.kinetic.auto.KineticDrivetrain;
import com.kinetic.auto.KineticDrivetrains;
import com.kinetic.auto.KineticProject;
import com.kinetic.core.Json;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.FakeHardwareMap;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.TemplateAssets;
import org.firstinspires.ftc.teamcode.hardware.Resolved;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.Arrays;
import java.util.Map;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

/**
 * The drive-encoder localizer with fake wheels and a fake IMU: each drivetrain's motion, the heading's wrap, resets,
 * vision, and what it does about an encoder that does not count or an IMU that does not turn.
 */
public class DriveEncoderLocalizerTest {
    /** Wheel travel per tick, worked out by hand: the wheel's circumference over the ticks of one wheel turn. */
    private static double inPerTick;
    private static final double TRACK = 14, WHEELBASE = 13, STRAFE = 1.25;
    private static final double LOOP_MS = 20;

    private static final class FakeWheel implements DriveEncoderLocalizer.Wheel {
        final String name;
        double ticks, ticksPerS, power;
        boolean unplugged, silent;

        FakeWheel(String name) {
            this.name = name;
        }

        @Override
        public String name() {
            return name;
        }

        @Override
        public double position() {
            if (silent) throw new IllegalStateException("the hub does not answer");
            return ticks;
        }

        @Override
        public double velocity() {
            return ticksPerS;
        }

        @Override
        public double power() {
            return power;
        }

        void roll(double in) {
            if (!unplugged) ticks += in / inPerTick;
        }
    }

    /** A robot that moves exactly as told and rolls its wheels to match. */
    private static final class Bot {
        final FakeWheel[] wheels;
        final DeadWheelLocalizerTest.FakeImu imu = new DeadWheelLocalizerTest.FakeImu();
        final String drivetrain;
        final DriveEncoderLocalizer loc;
        final double topSpeedIn;
        /** Whose wheel each encoder counts, and in which direction. */
        int[] port = {0, 1, 2, 3};
        double[] sign = {1, 1, 1, 1};
        /** The motors drive the way the wheels roll (else {@link #power} says what they do). */
        boolean powered;
        double ms;

        Bot(String drivetrain, int motors, VisionCorrection correction) {
            this.drivetrain = drivetrain;
            String[] names = {"frontLeft", "frontRight", "backLeft", "backRight"};
            wheels = new FakeWheel[motors];
            for (int i = 0; i < motors; i++) wheels[i] = new FakeWheel(names[i]);
            KineticProject project = project(drivetrain);
            topSpeedIn = project.robot.maxWheelSpeedIn;
            loc = new DriveEncoderLocalizer(wheels, imu, correction, project, null);
            loc.driveMotion(new double[3], null); // as in an auto
            loc.update(0);
        }

        /** Forward and left in inches, and the turn in radians, in the robot frame: one loop, or more for a long way. */
        void move(double forward, double left, double turn) {
            if (Math.abs(forward) + Math.abs(left) + TRACK * Math.abs(turn) > 4) {
                move(forward / 2, left / 2, turn / 2);
                move(forward / 2, left / 2, turn / 2);
                return;
            }
            double[] travel = travel(forward, left, turn);
            for (int i = 0; i < wheels.length; i++) wheels[i].roll(sign[i] * travel[port[i]]);
            if (powered) setPowers(forward, left, turn);
            imu.heading = DeadWheelMath.wrap(imu.heading + turn);
            loop();
        }

        void setPowers(double forward, double left, double turn) {
            double[] travel = travel(forward, left, turn);
            for (int i = 0; i < wheels.length; i++) wheels[i].power = travel[i] * 1000 / LOOP_MS / topSpeedIn;
        }

        /** How far each corner's wheel rolls for this motion. */
        private double[] travel(double forward, double left, double turn) {
            boolean x = drivetrain.equals("xdrive");
            boolean tank = drivetrain.equals("tank");
            double axis = x ? Math.sqrt(0.5) : 1;
            double radius = tank ? TRACK / 2 : x ? Math.hypot(TRACK, WHEELBASE) / 2 : (TRACK + WHEELBASE) / 2;
            double f = forward * axis;
            double l = tank ? 0 : left * STRAFE * axis;
            return new double[]{f - l - turn * radius, f + l + turn * radius, f + l - turn * radius,
                    f - l + turn * radius};
        }

        void loop() {
            ms += LOOP_MS;
            loc.update(ms);
        }

        void power(double p) {
            for (FakeWheel w : wheels) w.power = p;
        }
    }

    static KineticProject project(String drivetrain) {
        Map<String, Object> json = TemplateAssets.json("kinetic.project.json");
        Map<String, Object> robot = TemplateAssets.obj(json.get("robot"));
        robot.put("drivetrain", drivetrain);
        robot.put("trackWidthIn", TRACK);
        robot.put("wheelbaseIn", WHEELBASE);
        robot.put("strafeMultiplier", STRAFE);
        robot.put("maxWheelSpeedIn", 66.88);
        return KineticProject.parse(Json.write(json));
    }

    private static Bot[] everyDrivetrain() {
        return new Bot[]{new Bot("tank", 2, null), new Bot("tank", 4, null), new Bot("mecanum", 4, null),
                new Bot("xdrive", 4, null)};
    }

    private static void assertPose(double x, double y, double h, double[] p) {
        assertEquals("x", x, p[0], 1e-6);
        assertEquals("y", y, p[1], 1e-6);
        assertEquals("heading", h, p[2], 1e-6);
    }

    private final ExampleConstants constants = new ExampleConstants();

    @Test
    public void aGlitchAtFullSpeedLosesNothing() {
        for (int gap = 100; gap <= 200; gap += 50) {
            Bot bot = new Bot("mecanum", 4, null);
            for (int i = 0; i < 20; i++) bot.move(1.4, 0, 0);
            double at = bot.loc.pose()[0];
            double heading = bot.imu.heading;
            bot.imu.heading = Double.NaN;
            bot.loc.update(bot.ms + gap / 3.0);
            bot.loc.update(bot.ms + gap * 2 / 3.0);
            bot.imu.heading = heading;
            for (FakeWheel w : bot.wheels) w.roll(0.07 * gap);
            bot.loc.update(bot.ms + gap);
            assertFalse(gap + " ms", bot.loc.poseLost());
            assertEquals("nothing is missing", at + 0.07 * gap, bot.loc.pose()[0], 1e-6);
        }
    }

    @Test
    public void aHubImuThatGivesNoHeadingLosesThePose() {
        Bot bot = new Bot("mecanum", 4, null);
        for (int i = 0; i < 20; i++) bot.move(1, 0, 0);
        bot.imu.heading = Double.NaN;
        for (int i = 0; i < 20; i++) bot.loop();
        assertTrue(bot.loc.poseLost());
        assertTrue(bot.loc.headingLost());
        assertTrue(bot.loc.status(), bot.loc.status().contains("hub IMU gives no heading"));
    }

    @Before
    public void setUp() {
        constants.install();
        inPerTick = Math.PI * RobotConstants.Drive.WHEEL_DIAMETER_IN
                / (Resolved.fromConstants().driveTicksPerRev() * RobotConstants.Drive.GEAR_RATIO);
    }

    @After
    public void resetTheRunner() {
        KineticAuto.reset();
        constants.restore();
    }

    // ------------------------------------------------------------------------------------------------ motion

    @Test
    public void drivesStraightForwardAndBack() {
        for (Bot b : everyDrivetrain()) {
            b.move(24, 0, 0);
            assertPose(24, 0, 0, b.loc.pose());
            b.move(-30, 0, 0);
            assertPose(-6, 0, 0, b.loc.pose());
        }
    }

    @Test
    public void mecanumAndXdriveStrafe() {
        for (Bot b : new Bot[]{new Bot("mecanum", 4, null), new Bot("xdrive", 4, null)}) {
            b.move(0, 12, 0);
            assertPose(0, 12, 0, b.loc.pose());
            b.move(3, -20, 0);
            assertPose(3, -8, 0, b.loc.pose());
        }
    }

    @Test
    public void aTurnInPlaceMovesOnlyTheHeading() {
        for (Bot b : everyDrivetrain()) {
            for (int i = 0; i < 10; i++) b.move(0, 0, Math.PI / 20);
            assertPose(0, 0, Math.PI / 2, b.loc.pose());
        }
    }

    @Test
    public void anArcEndsWhereTheCircleSays() {
        for (Bot b : everyDrivetrain()) {
            // a counterclockwise quarter circle of radius 20 in
            for (int i = 0; i < 10; i++) b.move(Math.PI, 0, Math.PI / 20);
            assertPose(20, 20, Math.PI / 2, b.loc.pose());
        }
    }

    @Test
    public void theHeadingWrapsWithTheImu() {
        Bot b = new Bot("tank", 2, null);
        for (int i = 0; i < 25; i++) b.move(0, 0, Math.toRadians(10)); // 250 degrees reads as -110
        assertPose(0, 0, Math.toRadians(-110), b.loc.pose());
        assertEquals("the turn rate has no jump at the wrap", Math.toRadians(10) / (LOOP_MS / 1000),
                b.loc.velocity()[2], 1e-6);
        b.move(10, 0, 0);
        assertPose(10 * Math.cos(Math.toRadians(-110)), 10 * Math.sin(Math.toRadians(-110)), Math.toRadians(-110),
                b.loc.pose());
    }

    @Test
    public void velocityIsFieldRelative() {
        Bot b = new Bot("mecanum", 4, null);
        b.loc.setPose(0, 0, Math.PI / 2);
        for (FakeWheel w : b.wheels) w.ticksPerS = 10 / inPerTick;
        b.loop();
        assertPose(0, 10, 0, b.loc.velocity());
    }

    @Test
    public void setPoseMovesThePoseAndLaterMotionCountsFromIt() {
        Bot b = new Bot("tank", 2, null);
        b.move(7, 0, 1.0); // neither the ticks nor the IMU start at zero
        b.loc.setPose(10, 20, Math.PI / 2);
        b.move(5, 0, 0);
        assertPose(10, 25, Math.PI / 2, b.loc.pose());
        b.loc.reset();
        assertPose(0, 0, 0, b.loc.pose());
    }

    @Test
    public void aVisionResultMovesThePose() {
        VisionCorrection vision = new VisionCorrection(true, 2.0, 4.0, 250.0, 1.0, 2.0);
        Bot b = new Bot("tank", 2, vision);
        for (int i = 0; i < 5; i++) b.move(2, 0, 0);
        vision.addMeasurement(20, 0, Double.NaN, b.ms, 1); // 10 in ahead of the odometry
        b.loop();
        assertTrue(b.loc.correctedThisLoop());
        assertPose(12, 0, 0, b.loc.pose()); // gain 0.2
        b.move(4, 0, 0);
        assertPose(16, 0, 0, b.loc.pose());
    }

    // ------------------------------------------------------------------------------------------------ real motors

    /** The right motor is mounted mirrored, so it counts down rolling forward; its direction constant undoes that. */
    @Test
    public void reversedMotorsCountForwardBeforeAndAfterTheDriveSetsThem() {
        DcMotorSimple.Direction left = RobotConstants.Drive.FRONT_LEFT_DIRECTION;
        DcMotorSimple.Direction right = RobotConstants.Drive.FRONT_RIGHT_DIRECTION;
        try {
            RobotConstants.Drive.FRONT_LEFT_DIRECTION = DcMotorSimple.Direction.FORWARD;
            RobotConstants.Drive.FRONT_RIGHT_DIRECTION = DcMotorSimple.Direction.REVERSE;
            FakeHardwareMap hardware = new FakeHardwareMap();
            FakeHardwareMap.Motor fl = hardware.motor(RobotConstants.Hardware.FRONT_LEFT);
            FakeHardwareMap.Motor fr = hardware.motor(RobotConstants.Hardware.FRONT_RIGHT);
            hardware.imu(RobotConstants.Hardware.IMU);
            DriveEncoderLocalizer loc = new DriveEncoderLocalizer(hardware.map, project("tank"), null);
            loc.update(0);
            fl.rawTicks = 1000;
            fr.rawTicks = -1000;
            loc.update(1000);
            assertPose(1000 * inPerTick, 0, 0, loc.pose());
            // the drive is built after the localizer and then sets the motor's direction
            fr.direction = DcMotorSimple.Direction.REVERSE;
            fl.rawTicks = 1500;
            fr.rawTicks = -1500;
            loc.update(2000);
            assertPose(1500 * inPerTick, 0, 0, loc.pose());
        } finally {
            RobotConstants.Drive.FRONT_LEFT_DIRECTION = left;
            RobotConstants.Drive.FRONT_RIGHT_DIRECTION = right;
        }
    }

    // ------------------------------------------------------------------------------------------------ faults

    @Test
    public void initNamesTheWheelsThatHaveNotCountedYet() {
        Bot b = new Bot("tank", 2, null);
        assertEquals("roll the robot to check its encoders; no count yet from frontLeft, frontRight", b.loc.status());
        b.wheels[1].unplugged = true;
        b.move(3, 0, 0);
        assertEquals("roll the robot to check its encoders; no count yet from frontRight", b.loc.status());
        b.wheels[1].unplugged = false;
        b.move(3, 0, 0);
        assertEquals("drive encoders and the hub IMU", b.loc.status());
    }

    @Test
    public void anUnpluggedEncoderIsNamedAndThePoseIsLostUntilItIsSet() {
        Bot b = new Bot("tank", 2, null);
        b.power(0.6);
        b.wheels[0].unplugged = true;
        for (int i = 0; i < 16; i++) b.move(0.8, 0, 0);
        assertEquals("error: the encoder of frontLeft does not count; check its encoder cable"
                + ". In TeleOp, the reset heading button tries again", b.loc.status());
        double[] seen = b.loc.asPoseSource().pose();
        assertTrue("the auto runner sees no pose", Double.isNaN(seen[0]) && Double.isNaN(seen[1]));
        assertEquals("the heading still comes from the IMU", 0, seen[2], 0);
        assertFalse("TeleOp's pose stays a number", Double.isNaN(b.loc.pose()[0]));
        b.wheels[0].unplugged = false;
        for (int i = 0; i < 50; i++) b.move(0.8, 0, 0);
        assertTrue("it counts again, but the way before is missing: " + b.loc.status(),
                b.loc.status().contains("frontLeft") && b.loc.poseLost());
        b.loc.setPose(10, 0, 0);
        for (int i = 0; i < 50; i++) b.move(0.8, 0, 0);
        assertEquals("drive encoders and the hub IMU", b.loc.status());
        assertFalse(Double.isNaN(b.loc.asPoseSource().pose()[0]));
    }

    @Test
    public void aCableThatComesLooseLaterIsFound() {
        Bot b = new Bot("mecanum", 4, null);
        b.power(0.6);
        for (int i = 0; i < 10; i++) b.move(0.8, 0, 0);
        b.wheels[3].unplugged = true;
        for (int i = 0; i < 16; i++) b.move(0.8, 0, 0);
        assertTrue(b.loc.status(), b.loc.status().contains("backRight"));
    }

    /** Two or three cables that share a loose connector, in the middle of an auto. */
    @Test
    public void severalCablesThatComeLooseTogetherAreFound() {
        double[][] moves = {{0.8, 0}, {0, 0.8}, {-0.8, 0}, {0, -0.8}};
        for (int dead = 1; dead < 15; dead++) { // each bit is a wheel, and at least one still counts
            for (double[] move : moves) {
                for (double speed : new double[]{0.25, 1}) {
                    Bot b = new Bot("mecanum", 4, null);
                    drive(b, 20, speed * move[0], speed * move[1], 0);
                    for (int w = 0; w < 4; w++) b.wheels[w].unplugged = (dead >> w & 1) == 1;
                    drive(b, (int) (12 / speed), speed * move[0], speed * move[1], 0); // 9.6 in
                    // three wheels, or the two of a diagonal, can also be a healthy robot at a wall, so they take longer
                    boolean likeAWall = Integer.bitCount(dead) == 3 || dead == 6 || dead == 9;
                    assertEquals("wheels " + dead + ": " + b.loc.status(), !likeAWall, b.loc.poseLost());
                    drive(b, (int) (32 / speed), speed * move[0], speed * move[1], 0); // 35 in in all
                    assertTrue("wheels " + dead + ": " + b.loc.status(), b.loc.status().contains("does not count"));
                }
            }
        }
    }

    /** Close to 45 degrees only two wheels get much power. When the encoder of one fails, only the other one still rolls. */
    @Test
    public void aCableThatComesLooseOnADiagonalLegIsFound() {
        for (String drivetrain : new String[]{"mecanum", "xdrive"}) {
            for (int dead = 0; dead < 4; dead++) {
                boolean left = dead == 1 || dead == 2; // the two wheels that drive the robot forward and to the left
                for (double lean : new double[]{0.9, 1, 1.1}) {
                    Bot b = new Bot(drivetrain, 4, null);
                    double side = 0.5 / STRAFE * lean * (left ? 1 : -1);
                    drive(b, 40, 0.5, side, 0);
                    assertFalse(b.loc.status(), b.loc.poseLost());
                    b.wheels[dead].unplugged = true;
                    drive(b, 55, 0.5, side, 0); // each of the two wheels rolls about 1 in in a loop, or 0.7 on an X-drive
                    assertTrue(drivetrain + " " + dead + " " + lean + ": " + b.loc.status(),
                            b.loc.status().contains("the encoder of " + b.wheels[dead].name() + " does not count"));
                }
            }
        }
    }

    /** An auto or TeleOp that starts against a wall: no wheel rolled, so the pose is still right when they do. */
    @Test
    public void aStartAgainstAWallNeedsNoNewPose() {
        Bot b = new Bot("mecanum", 4, null);
        b.power(0.8);
        for (int i = 0; i < 30; i++) b.loop();
        assertTrue(b.loc.status(), b.loc.poseLost());
        b.move(-0.8, 0, 0);
        assertEquals("drive encoders and the hub IMU", b.loc.status());
    }

    @Test
    public void aRobotPushingOnAWallKeepsItsPose() {
        Bot b = new Bot("tank", 4, null);
        b.power(0.8);
        for (int i = 0; i < 10; i++) b.move(0.8, 0, 0);
        for (int i = 0; i < 100; i++) b.loop(); // every wheel stands still, with power, for 2 s
        assertEquals("drive encoders and the hub IMU", b.loc.status());
    }

    @Test
    public void aLowPowerThatDoesNotMoveTheRobotIsNotAFault() {
        Bot b = new Bot("tank", 2, null);
        b.power(0.2);
        for (int i = 0; i < 100; i++) b.loop();
        assertTrue(b.loc.status(), b.loc.status().startsWith("roll the robot"));
    }

    @Test
    public void anImuThatDoesNotTurnIsNamed() {
        for (Bot b : everyDrivetrain()) {
            b.loc.driveMotion(null, null); // in TeleOp on the floor, as HARDWARE.md says
            // the hub is not mounted as the facings say: the wheels turn 120 degrees and the heading stays 0
            double r = b.drivetrain.equals("tank") ? TRACK / 2 : (TRACK + WHEELBASE) / 2;
            for (int i = 0; i < 12; i++) {
                for (int w = 0; w < b.wheels.length; w++) b.wheels[w].roll((w % 2 == 0 ? -r : r) * Math.toRadians(10));
                b.loop();
            }
            assertTrue(b.loc.status(), b.loc.status().contains("the hub IMU does not see it"));
            assertTrue(Double.isNaN(b.loc.asPoseSource().pose()[0]));
        }
    }

    /** On the spot and in a curve, both ways, in an auto and in TeleOp: named within a turn of 100 degrees. */
    @Test
    public void anImuThatDoesNotTurnIsNamedInACurveToo() {
        for (int auto = 0; auto < 2; auto++) {
            for (int share = 0; share >= -1; share--) { // the IMU stands still, or it turns the wrong way
                for (double forward : new double[]{0, 0.5, 1}) {
                    for (double deg : new double[]{2, -2}) {
                        for (Bot b : everyDrivetrain()) {
                            b.loc.driveMotion(auto == 1 ? new double[3] : null, null);
                            b.powered = true;
                            for (int i = 1; i <= 50; i++) {
                                b.imu.heading = Math.toRadians(share * i * deg - deg); // move() adds the turn
                                b.move(forward, forward / 2, Math.toRadians(deg));
                            }
                            assertTrue(b.drivetrain + " " + share + " " + forward + " " + deg + ": " + b.loc.status(),
                                    b.loc.status().contains("the hub IMU does not see it"));
                        }
                    }
                }
            }
        }
    }

    /** Turns the wheels in {@code slips} (each bit is a wheel), and the robot stands still, so the IMU sees nothing. */
    private static void blockedTurn(Bot b, int slips, int loops) {
        for (int i = 0; i < loops; i++) {
            for (int w = 0; w < b.wheels.length; w++) {
                double way = w % 2 == 0 ? -1 : 1;
                b.wheels[w].power = way;
                b.wheels[w].roll(way * ((slips >> w & 1) == 1 ? 0.9 : 0.05));
            }
            b.loop();
        }
    }

    /** Another robot holds this one for 2 seconds. The hub IMU was right before, so once is no proof against it. */
    @Test
    public void aBlockedTurnDoesNotTakeTheHeading() {
        for (int slips = 1; slips < 16; slips++) {
            for (Bot b : everyDrivetrain()) {
                if (b.wheels.length < 4 && slips != 3) continue;
                b.loc.driveMotion(null, null);
                for (int i = 0; i < 15; i++) b.move(0, 0, Math.toRadians(2));
                blockedTurn(b, slips, 100);
                assertFalse(b.drivetrain + " " + slips + ": " + b.loc.status(), b.loc.headingLost());
            }
        }
    }

    /** The hub IMU worked, and then its heading stays. The first turn could be a slip, the second one names it. */
    @Test
    public void anImuThatFailsLaterIsNamedInTheSecondTurn() {
        for (Bot b : everyDrivetrain()) {
            b.loc.driveMotion(null, null);
            for (int i = 0; i < 15; i++) b.move(0, 0, Math.toRadians(2));
            for (int turns = 0; turns < 2; turns++) {
                assertFalse(b.loc.status(), b.loc.headingLost());
                b.power(0);
                for (int i = 0; i < 150; i++) b.loop();
                for (int i = 0; i < 50; i++) {
                    b.imu.heading -= Math.toRadians(2); // move() adds the turn
                    b.move(0, 0, Math.toRadians(2));
                }
            }
            assertTrue(b.loc.status(), b.loc.headingLost());
        }
    }

    /** An auto with a wrong heading drives into something, so there the first turn is enough. */
    @Test
    public void anAutoStopsInTheFirstTurnThatTheImuDoesNotSee() {
        for (Bot b : everyDrivetrain()) {
            for (int i = 0; i < 15; i++) b.move(0, 0, Math.toRadians(2));
            blockedTurn(b, 15, 60);
            assertTrue(b.loc.status(), b.loc.headingLost());
        }
    }

    /**
     * Blocked before the first real turn, while another robot turns this one the other way: the error shows, and it ends
     * when the IMU follows the wheels for 25 degrees.
     */
    @Test
    public void theImuErrorEndsWhenTheImuFollowsTheWheels() {
        for (Bot b : everyDrivetrain()) {
            b.loc.driveMotion(null, null);
            for (int i = 0; i < 60; i++) {
                b.imu.heading -= Math.toRadians(1);
                blockedTurn(b, 15, 1);
            }
            assertTrue(b.loc.status(), b.loc.headingLost());
            b.power(0);
            for (int i = 0; i < 150; i++) b.loop();
            for (int i = 0; i < 25; i++) {
                if (i == 15) assertTrue("15 degrees are not enough", b.loc.headingLost());
                b.move(0, 0, Math.toRadians(-1));
            }
            assertEquals("drive encoders and the hub IMU", b.loc.status());
        }
    }

    /** Held twice, more than 3 seconds apart. A real turn or the reset heading button in between makes it the first time again. */
    @Test
    public void twoBlockedTurnsApartDoNotTakeTheHeading() {
        for (int reset = 0; reset < 2; reset++) {
            for (Bot b : everyDrivetrain()) {
                b.loc.driveMotion(null, null);
                for (int i = 0; i < 15; i++) b.move(0, 0, Math.toRadians(2));
                for (int pushes = 0; pushes < 2; pushes++) {
                    blockedTurn(b, 15, 100);
                    assertFalse(b.drivetrain + " " + reset + " " + pushes + ": " + b.loc.status(), b.loc.headingLost());
                    b.power(0);
                    for (int i = 0; i < 150; i++) b.loop();
                    if (reset == 1) b.loc.setPose(0, 0, 0);
                    else for (int i = 0; i < 25; i++) b.move(0, 0, Math.toRadians(1));
                }
            }
        }
    }

    /** The 3 seconds count from the first unseen turn, also when the robot turns on and on. */
    @Test
    public void anImuThatFailsInALongTurnIsNamed() {
        for (Bot b : everyDrivetrain()) {
            b.loc.driveMotion(null, null);
            for (int i = 0; i < 15; i++) b.move(0, 0, Math.toRadians(2));
            for (int i = 0; i < 350; i++) {
                b.imu.heading -= Math.toRadians(2); // move() adds the turn
                b.move(0, 0, Math.toRadians(2));
            }
            assertTrue(b.loc.status(), b.loc.headingLost());
        }
    }

    /** The IMU turns the wrong way. The robot turns left, and then something holds it while its wheels turn right. */
    @Test
    public void aBlockedTurnDoesNotProveAnImuThatTurnsTheWrongWay() {
        for (Bot b : everyDrivetrain()) {
            b.loc.driveMotion(null, null);
            for (int i = 0; i < 80; i++) {
                double turn = Math.toRadians(i < 50 ? -2 : 2); // 100 degrees to the right, then 60 to the left
                b.imu.heading -= 2 * turn; // move() adds the turn
                b.move(0, 0, turn);
            }
            assertTrue(b.loc.status(), b.loc.headingLost());
            double r = b.drivetrain.equals("tank") ? TRACK / 2 : b.drivetrain.equals("xdrive")
                    ? Math.hypot(TRACK, WHEELBASE) / 2 : (TRACK + WHEELBASE) / 2;
            for (int i = 0; i < 43; i++) {
                for (int w = 0; w < b.wheels.length; w++) b.wheels[w].roll((w % 2 == 0 ? r : -r) * Math.toRadians(2));
                b.loop();
                assertTrue(b.drivetrain + " " + i + ": " + b.loc.status(), b.loc.headingLost());
            }
        }
    }

    /** The IMU sees 0.3 of each turn, as on a hub that is mounted on its side. 60 degrees and 40 back do not prove it. */
    @Test
    public void aTurnThereAndBackDoesNotProveTheImu() {
        for (Bot b : everyDrivetrain()) {
            b.loc.driveMotion(null, null);
            blockedTurn(b, 15, 60);
            b.power(0);
            for (int i = 0; i < 150; i++) b.loop();
            for (int i = 0; i < 50; i++) {
                double turn = Math.toRadians(i < 30 ? 2 : -2);
                b.imu.heading -= 0.7 * turn; // move() adds the turn
                b.move(0, 0, turn);
            }
            assertTrue(b.loc.status(), b.loc.headingLost());
        }
    }

    /** Another robot turns this one, and its wheels hardly turn with it: that does not show whether the IMU is right. */
    @Test
    public void aTurnWithoutTheWheelsDoesNotProveTheImu() {
        for (Bot b : everyDrivetrain()) {
            b.loc.driveMotion(null, null);
            blockedTurn(b, 15, 60);
            b.power(0);
            for (int i = 0; i < 150; i++) b.loop();
            for (int i = 0; i < 40; i++) {
                b.imu.heading += Math.toRadians(0.9);
                b.move(0, 0, Math.toRadians(0.1));
            }
            assertTrue(b.loc.status(), b.loc.headingLost());
        }
    }

    /** The turn before the pose was set does not count any more: 50 degrees twice are not 100. */
    @Test
    public void aNewPoseForgetsTheTurnBefore() {
        Bot b = new Bot("mecanum", 4, null);
        for (int turns = 0; turns < 2; turns++) {
            b.loc.setPose(0, 0, 0);
            blockedTurn(b, 15, 13);
            assertFalse(b.loc.status(), b.loc.headingLost());
        }
    }

    /** The slip of a push that is over does not hide a hub IMU that does not turn. */
    @Test
    public void anImuThatDoesNotTurnIsNamedAfterASlipToo() {
        for (Bot b : everyDrivetrain()) {
            if (b.wheels.length < 4) continue;
            b.loc.driveMotion(null, null);
            b.power(0.9);
            for (int i = 0; i < 200; i++) {
                b.wheels[0].roll(0.9);
                b.loop();
            }
            b.power(0);
            for (int i = 0; i < 300; i++) b.loop();
            assertFalse(b.loc.status(), b.loc.headingLost());
            blockedTurn(b, 15, 60);
            assertTrue(b.loc.status(), b.loc.headingLost());
        }
    }

    /** As the Driver Station says. A hub IMU that really does not turn is named again in the next turn. */
    @Test
    public void theResetHeadingButtonGivesTheImuAnotherChance() {
        for (Bot b : everyDrivetrain()) {
            b.loc.driveMotion(null, null);
            for (int turns = 0; turns < 2; turns++) {
                blockedTurn(b, 15, 60);
                assertTrue(b.loc.status(), b.loc.headingLost());
                b.loc.setPose(0, 0, 0);
                b.loop();
                assertEquals("drive encoders and the hub IMU", b.loc.status());
            }
        }
    }

    /** Each wheel alone, forward and backward, for 4 seconds right after a real turn. */
    @Test
    public void aWheelThatSlipsIsNotAnImuFault() {
        for (Bot b : everyDrivetrain()) {
            if (b.wheels.length < 4) continue; // there the other side counts as an encoder that does not count
            for (int slips = 0; slips < 4; slips++) {
                for (int way = -1; way <= 1; way += 2) {
                    b.loc.setPose(0, 0, 0);
                    b.loc.driveMotion(null, null);
                    for (int i = 0; i < 30; i++) b.move(0, 0, Math.toRadians(2));
                    b.power(0.9 * way);
                    for (int i = 0; i < 200; i++) {
                        b.wheels[slips].roll(0.9 * way);
                        b.loop();
                        assertFalse(b.drivetrain + " " + slips + " " + way + ": " + b.loc.status(), b.loc.headingLost());
                    }
                    assertEquals("drive encoders and the hub IMU", b.loc.status());
                }
            }
        }
    }

    /** The robot turns 32 degrees per second, and one wheel spins 50 inches per second faster than that. */
    @Test
    public void aWheelThatSlipsInASlowTurnIsNotAnImuFault() {
        Bot b = new Bot("tank", 4, null);
        for (int i = 0; i < 400; i++) {
            b.wheels[1].roll(1);
            b.move(0, 0, Math.toRadians(0.65));
        }
        assertFalse(b.loc.status(), b.loc.headingLost());
    }

    @Test
    public void slippingWheelsInATurnAreNotAnImuFault() {
        Bot b = new Bot("tank", 4, null);
        for (int i = 0; i < 40; i++) {
            b.move(0, 0, Math.toRadians(5));
            for (int w = 0; w < 4; w++) b.wheels[w].roll((w % 2 == 0 ? -1 : 1) * 0.6); // twice the robot's turn
        }
        assertEquals("drive encoders and the hub IMU", b.loc.status());
    }

    @Test
    public void aSensorThatThrowsLosesThePose() {
        final boolean[] broken = {false};
        FakeWheel[] wheels = {new FakeWheel("frontLeft"), new FakeWheel("frontRight")};
        DriveEncoderLocalizer loc = new DriveEncoderLocalizer(wheels, new Localizers.HeadingSensor() {
            @Override
            public double headingRad() {
                if (broken[0]) throw new IllegalStateException("no reply");
                return 0;
            }
        }, null, project("tank"), null);
        loc.update(0);
        assertFalse(Double.isNaN(loc.asPoseSource().pose()[0]));
        broken[0] = true;
        loc.update(20);
        assertTrue(loc.status(), loc.status().startsWith("error: "));
        assertFalse("one failed read is only a glitch", loc.poseLost());
        for (int i = 2; i < 10; i++) loc.update(i * 20);
        assertTrue(loc.status(), loc.status().contains("no reply"));
        assertTrue(Double.isNaN(loc.asPoseSource().pose()[0]));
    }

    private static void drive(Bot b, int loops, double forward, double left, double turn) {
        b.powered = true;
        for (int i = 0; i < loops; i++) b.move(forward, left, turn);
    }

    /** As above, but the motors get their power first, and the robot stands still in that loop. */
    private static void startAndDrive(Bot b, int loops, double forward, double left, double turn) {
        b.power(0);
        for (int i = 0; i < 3; i++) b.loop();
        b.powered = true;
        b.setPowers(forward, left, turn);
        b.loop();
        drive(b, loops, forward, left, turn);
    }

    private static void assertNamesABackwardEncoder(Bot b) {
        assertTrue(b.drivetrain + ": " + b.loc.status(), b.loc.status().contains("counts backward"));
        assertTrue(b.loc.poseLost());
        assertTrue("the auto runner sees no pose", Double.isNaN(b.loc.asPoseSource().pose()[0]));
        assertFalse("the heading comes from the IMU", b.loc.headingLost());
    }

    @Test
    public void encodersThatCountBackwardAreNamed() {
        for (Bot b : everyDrivetrain()) {
            for (int i = 0; i < 4; i++) b.sign[i] = -1;
            startAndDrive(b, 30, 0.8, 0, 0);
            assertNamesABackwardEncoder(b);
        }
        for (Bot b : everyDrivetrain()) {
            b.sign[1] = -1;
            startAndDrive(b, 30, 0.8, 0, 0);
            assertNamesABackwardEncoder(b);
            assertTrue(b.loc.status(), b.loc.status().contains("the encoder of frontRight counts"));
        }
    }

    /** The two motors of a pair: the left and the right side are mounted mirrored, so there the cables turn the sign too. */
    private static void swapCables(Bot b, int one, int two) {
        b.port[one] = two;
        b.port[two] = one;
        if (one % 2 != two % 2) b.sign[one] = b.sign[two] = -1;
    }

    /** Swapped cables of one side look right straight ahead, and those of the front or the back look right sideways. */
    @Test
    public void swappedEncoderCablesAreNamed() {
        int[][] pairs = {{0, 1}, {0, 2}, {0, 3}, {1, 2}, {1, 3}, {2, 3}};
        for (int[] pair : pairs) {
            for (String drivetrain : new String[]{"mecanum", "xdrive"}) {
                for (int way = -1; way <= 1; way += 2) {
                    boolean oneSide = pair[0] % 2 == pair[1] % 2, sameEnd = pair[0] / 2 == pair[1] / 2;
                    Bot b = new Bot(drivetrain, 4, null);
                    swapCables(b, pair[0], pair[1]);
                    startAndDrive(b, 40, 0.8 * way, 0, 0);
                    assertEquals(b.loc.status(), !oneSide, b.loc.poseLost());
                    if (!oneSide) {
                        assertNamesABackwardEncoder(b);
                        b = new Bot(drivetrain, 4, null);
                        swapCables(b, pair[0], pair[1]);
                    } // else the same robot goes on: right in one move does not mean right in the next
                    for (int i = 0; i < 25; i++) b.move(0, 0, 0);
                    startAndDrive(b, 40, 0, 0.8 * way, 0);
                    assertEquals(b.loc.status(), !sameEnd, b.loc.poseLost());
                    if (!sameEnd) assertNamesABackwardEncoder(b);
                }
            }
        }
        Bot tank = new Bot("tank", 2, null);
        swapCables(tank, 0, 1);
        startAndDrive(tank, 40, 0.8, 0, 0);
        assertNamesABackwardEncoder(tank);
    }

    /** The check that TEST_DAY.md asks for, on blocks: half stick forward, then sideways, for two seconds each. */
    @Test
    public void theStickCheckFindsEverySwapAndEveryBackwardEncoder() {
        double half = 0.5 * project("mecanum").robot.maxWheelSpeedIn * LOOP_MS / 1000;
        for (String drivetrain : new String[]{"mecanum", "xdrive"}) {
            for (int fault = -1; fault < 10; fault++) {
                Bot b = new Bot(drivetrain, 4, null);
                int[][] pairs = {{0, 1}, {0, 2}, {0, 3}, {1, 2}, {1, 3}, {2, 3}};
                if (fault >= 6) b.sign[fault - 6] = -1;
                else if (fault >= 0) swapCables(b, pairs[fault][0], pairs[fault][1]);
                startAndDrive(b, 100, half, 0, 0);
                b.powered = false;
                b.power(0);
                for (int i = 0; i < 25; i++) b.loop();
                startAndDrive(b, 100, 0, half / STRAFE, 0);
                if (fault >= 0) assertNamesABackwardEncoder(b);
                else assertEquals("drive encoders and the hub IMU", b.loc.status());
            }
        }
    }

    /** The first leg is too short to judge, and then it turns around hard: coasting must not hide the encoders for long. */
    @Test
    public void backwardEncodersAreFoundSoonAfterAShortLeg() {
        int[] coasts = {3, 5, 20}; // loops until it goes back at full speed
        for (int coast : coasts) {
            for (Bot b : new Bot[]{new Bot("tank", 2, null), new Bot("tank", 4, null), new Bot("mecanum", 4, null)}) {
                Arrays.fill(b.sign, -1);
                drive(b, 3, 1.2, 0, 0);
                b.powered = false;
                b.setPowers(-1.2, 0, 0);
                double back = 0;
                for (int i = 1; !b.loc.poseLost() && back < 60; i++) {
                    double in = 1.2 * (1 - 2 * Math.min(1, i / (double) coast));
                    b.move(in, 0, 0);
                    if (in < 0) back -= in;
                }
                assertNamesABackwardEncoder(b);
                assertTrue(b.drivetrain + ": " + back, back < 25);
            }
        }
    }

    /** It did not roll yet, and another robot pushes it along a diagonal: two of its wheels rightly stand still. */
    @Test
    public void aFirstPushAlongADiagonalIsNotADeadEncoder() {
        Bot b = new Bot("mecanum", 4, null);
        b.power(0.3);
        for (int i = 0; i < 60; i++) {
            b.wheels[1].roll(-0.15);
            b.wheels[2].roll(-0.15);
            b.loop();
        }
        assertTrue(b.loc.status(), b.loc.status().startsWith("roll the robot"));
    }

    /** At little power the motor asks for 10 in/s, and another robot pushes this one back at 22 in/s. */
    @Test
    public void aPushFasterThanTheMotorAsksForIsNotABackwardEncoder() {
        for (Bot b : everyDrivetrain()) {
            b.power(0.16);
            double wheel = b.travel(1, 0, 0)[0];
            for (int i = 0; i < 100; i++) b.move(-0.45 / wheel, 0, 0);
            assertEquals(b.drivetrain, "drive encoders and the hub IMU", b.loc.status());
        }
    }

    /** Two robots push each other: this one slides back in jerks, and only some of them are as fast as its motors ask. */
    @Test
    public void aPushInJerksIsNotABackwardEncoder() {
        for (Bot b : everyDrivetrain()) {
            b.power(0.5);
            for (int i = 0; i < 200; i++) b.move(i % 8 < 5 ? -0.5 : -0.1, 0, 0);
            assertEquals(b.drivetrain, "drive encoders and the hub IMU", b.loc.status());
        }
    }

    /** The robot pushes on a wall with one wheel off the floor: that one spins, and the others only creep. */
    @Test
    public void oneSpinningWheelAtAWallIsNotAFault() {
        for (String drivetrain : new String[]{"mecanum", "xdrive"}) {
            Bot b = new Bot(drivetrain, 4, null);
            drive(b, 5, 0.8, 0, 0);
            b.powered = false;
            b.power(0.6);
            for (int i = 0; i < 40; i++) {
                b.wheels[0].roll(0.8);
                for (int w = 1; w < 4; w++) if (i % 5 == 0) b.wheels[w].roll(0.005);
                b.loop();
            }
            assertEquals("drive encoders and the hub IMU", b.loc.status());
        }
    }

    /**
     * A healthy robot pushes on a wall: one wheel or one diagonal pair slips, and the others stand still. The wheels roll 27
     * in here, in 0.9 seconds: by then a path that ends a little past the wall is over. After 30 in it looks like encoders
     * that failed, and the auto stops.
     */
    @Test
    public void wheelsThatSlipAtAWallDoNotStopAnAuto() {
        for (int slips : new int[]{1, 2, 4, 8, 6, 9}) { // each bit is a wheel
            Bot b = new Bot("mecanum", 4, null);
            drive(b, 20, 0.8, 0, 0);
            b.powered = false;
            b.power(0.6);
            for (int i = 0; i < 45; i++) {
                for (int w = 0; w < 4; w++) if ((slips >> w & 1) == 1) b.wheels[w].roll(0.6);
                b.loop();
            }
            assertFalse("wheels " + slips + ": " + b.loc.status(), b.loc.poseLost());
        }
    }

    /**
     * In TeleOp a driver may push a wall as long as they like, at 45 inches per second. The slipping wheel says nothing
     * about the hub IMU either. An auto that does so has a wrong pose.
     */
    @Test
    public void onlyAnAutoStopsAfterALongPushAtAWall() {
        for (int auto = 0; auto < 2; auto++) {
            for (String drivetrain : new String[]{"mecanum", "xdrive", "tank"}) {
                for (int slips : new int[]{1, 2, 4, 8, 6, 9}) { // each bit is a wheel
                    Bot b = new Bot(drivetrain, 4, null);
                    b.loc.driveMotion(auto == 1 ? new double[3] : null, null);
                    drive(b, 20, 0.8, 0, 0);
                    b.power(0.9);
                    for (int i = 0; i < 200; i++) {
                        for (int w = 0; w < 4; w++) if ((slips >> w & 1) == 1) b.wheels[w].roll(0.9);
                        b.loop();
                        assertFalse(drivetrain + " " + slips + ": " + b.loc.status(), b.loc.headingLost());
                    }
                    assertEquals(drivetrain + " " + slips + ": " + b.loc.status(), auto == 1, b.loc.poseLost());
                    if (auto == 0) assertEquals("drive encoders and the hub IMU", b.loc.status());
                }
            }
        }
    }

    /** On a diagonal leg only two wheels get clear power. */
    @Test
    public void aDiagonalLegShowsBackwardEncoders() {
        double[][] signs = {{-1, -1, -1, -1}, {-1, 1, -1, 1}, {1, -1, 1, -1}};
        for (String drivetrain : new String[]{"mecanum", "xdrive"}) {
            for (double[] s : signs) {
                for (int side = -1; side <= 1; side += 2) {
                    Bot b = new Bot(drivetrain, 4, null);
                    b.sign = s.clone();
                    startAndDrive(b, 40, 0.6, 0.6 * side, 0);
                    assertNamesABackwardEncoder(b);
                }
            }
            Bot healthy = new Bot(drivetrain, 4, null);
            startAndDrive(healthy, 200, 0.6, 0.6, 0);
            startAndDrive(healthy, 200, 0.6, -0.6, 0);
            assertEquals("drive encoders and the hub IMU", healthy.loc.status());
        }
    }

    /** In one slow loop the wheels roll far. That is not a push. */
    @Test
    public void aSlowLoopDoesNotHideABackwardEncoder() {
        for (Bot b : everyDrivetrain()) {
            Arrays.fill(b.sign, -1);
            startAndDrive(b, 6, 0.8, 0, 0);
            double[] travel = b.travel(0.8 * 10, 0, 0);
            for (int i = 0; i < b.wheels.length; i++) b.wheels[i].roll(-travel[i]);
            b.ms += 9 * LOOP_MS;
            b.loop();
            drive(b, 10, 0.8, 0, 0);
            assertNamesABackwardEncoder(b);
        }
    }

    /** The cables were swapped after the first drive, and then somebody set the pose. */
    @Test
    public void aWheelThatWasRightIsCheckedAgainWhenThePoseIsSet() {
        Bot b = new Bot("mecanum", 4, null);
        startAndDrive(b, 30, 0.8, 0, 0);
        assertFalse(b.loc.poseLost());
        for (int i = 0; i < 4; i++) b.sign[i] = -1;
        b.loc.setPose(0, 0, 0);
        startAndDrive(b, 30, 0.8, 0, 0);
        assertNamesABackwardEncoder(b);
    }

    /** With the encoders of one side backward, the wheels seem to turn the robot. That must not look like a bad IMU. */
    @Test
    public void aBackwardSideIsNotBlamedOnTheImu() {
        Bot b = new Bot("tank", 4, null);
        b.sign = new double[]{-1, 1, -1, 1};
        b.powered = false;
        b.power(0.02); // too little power to judge the encoders, so the IMU is suspected first
        for (int i = 0; i < 30; i++) b.move(0.8, 0, 0);
        assertTrue(b.loc.status(), b.loc.status().contains("the hub IMU does not see it"));
        for (int i = 0; i < 25; i++) b.loop(); // it stands still
        startAndDrive(b, 30, 0.8, 0, 0);
        assertNamesABackwardEncoder(b);
    }

    /** The weak side of a tight curve can be dragged backward by the strong one. */
    @Test
    public void aWheelWithLittlePowerIsNotJudged() {
        Bot b = new Bot("tank", 4, null);
        for (int i = 0; i < 100; i++) {
            for (int w = 0; w < 4; w++) b.wheels[w].power = w % 2 == 0 ? 0.2 : 0.9;
            b.move(0.4, 0, 0.09);
        }
        assertEquals("drive encoders and the hub IMU", b.loc.status());
    }

    /** Another robot pushes it back or sideways, at a speed that has nothing to do with the power of the motors. */
    @Test
    public void aRobotThatIsPushedFromTheStartIsNotBlamed() {
        for (Bot b : everyDrivetrain()) {
            for (double push : new double[]{0.2, 0.3, 0.4, 0.6}) {
                b.loc.setPose(0, 0, 0);
                b.power(0);
                for (int i = 0; i < 20; i++) b.loop();
                b.powered = false;
                for (int i = 0; i < 150; i++) {
                    b.power(Math.min(1, i * 0.02));
                    b.move(-push, 0, 0);
                }
                assertEquals(b.drivetrain, "drive encoders and the hub IMU", b.loc.status());
            }
        }
    }

    /** A slow auto, whose motors never get much power. */
    @Test
    public void anUnpluggedEncoderIsNamedAtLowPower() {
        for (Bot b : everyDrivetrain()) {
            drive(b, 5, 0.2, 0, 0);
            b.wheels[1].unplugged = true;
            drive(b, 24, 0.2, 0, 0);
            assertFalse(b.loc.status(), b.loc.poseLost());
            assertTrue("" + b.loc.podWarning(), b.loc.podWarning().contains("frontRight"));
            drive(b, 30, 0.2, 0, 0);
            assertEquals("error: the encoder of frontRight does not count; check its encoder cable"
                + ". In TeleOp, the reset heading button tries again", b.loc.status());
            assertNull(b.loc.podWarning());
        }
        // both encoders of the front, and a push that holds one diagonal still
        Bot front = new Bot("mecanum", 4, null);
        front.wheels[0].unplugged = front.wheels[1].unplugged = true;
        drive(front, 40, 0.2, 0, 0);
        assertTrue(front.loc.status(), front.loc.status().contains("does not count"));
        Bot healthy = new Bot("mecanum", 4, null);
        drive(healthy, 20, 0.8, 0, 0);
        healthy.powered = false;
        for (int i = 0; i < 20; i++) healthy.move(0.6, 0.55 / STRAFE, 0); // no push goes exactly along a diagonal
        assertEquals("drive encoders and the hub IMU", healthy.loc.status());
    }

    /** The hub of the drive encoders is silent, and the hub IMU goes on: its turn counts once. */
    @Test
    public void aTurnDuringASilentHubCountsOnce() {
        for (double deg : new double[]{9, 30, 60}) {
            Bot b = new Bot("mecanum", 4, null);
            b.loc.setPose(10, 20, Math.PI / 2);
            drive(b, 10, 0.5, 0, 0);
            final int loops = 30;
            for (FakeWheel w : b.wheels) w.silent = true;
            for (int i = 0; i < loops; i++) b.move(0, 0, Math.toRadians(deg) / loops);
            assertTrue(b.loc.poseLost());
            assertFalse(b.loc.status(), b.loc.headingLost());
            assertEquals(Math.PI / 2 + Math.toRadians(deg), b.loc.pose()[2], 1e-6);
            for (FakeWheel w : b.wheels) w.silent = false;
            for (int i = 0; i < 20; i++) b.move(0, 0, 0);
            assertTrue("nobody measured the way", b.loc.poseLost());
            assertFalse(b.loc.headingLost());
            assertEquals(DeadWheelMath.wrap(Math.PI / 2 + Math.toRadians(deg)), b.loc.pose()[2], 1e-6);
        }
    }

    /** A heavy robot rolls on for a moment after its motors turned around, and other robots push it. */
    @Test
    public void aHealthyRobotThatChangesDirectionOrIsPushedIsNotBlamed() {
        for (Bot b : everyDrivetrain()) {
            boolean tank = b.drivetrain.equals("tank");
            double[][] motions = {{1, 0, 0}, {-1, 0, 0}, {0, 0, 0.08}, {0, 0, -0.08}, {0, tank ? 0 : 0.8, tank ? 0.08 : 0},
                    {0, tank ? 0 : -0.8, tank ? -0.08 : 0}, {0.7, 0, 0.03}};
            double[] before = {0, 0, 0};
            for (int round = 0; round < 6; round++) {
                for (double[] m : motions) {
                    drive(b, 1, m[0], m[1], m[2]); // the motors already push the new way
                    b.powered = false;
                    for (int i = 0; i < 12; i++) b.move(before[0] * (12 - i) / 12, before[1] * (12 - i) / 12,
                            before[2] * (12 - i) / 12);
                    drive(b, 25, m[0], m[1], m[2]);
                    before = m;
                }
            }
            assertEquals(b.drivetrain, "drive encoders and the hub IMU", b.loc.status());
        }
        for (Bot b : everyDrivetrain()) {
            startAndDrive(b, 8, 0.8, 0, 0);
            b.powered = false; // the motors push forward, and a stronger robot pushes it back 24 in
            for (int i = 0; i < 40; i++) b.move(-0.6, 0, 0);
            assertEquals(b.drivetrain, "drive encoders and the hub IMU", b.loc.status());
            assertFalse(b.loc.poseLost());
        }
    }

    @Test
    public void aRepairedEncoderGetsAnotherChanceWhenThePoseIsSet() {
        Bot b = new Bot("mecanum", 4, null);
        b.sign[0] = -1;
        drive(b, 30, 0.8, 0, 0);
        assertNamesABackwardEncoder(b);
        b.sign[0] = 1;
        drive(b, 30, 0.8, 0, 0);
        assertTrue("it does not come back by itself", b.loc.poseLost());
        b.loc.setPose(0, 0, 0);
        drive(b, 30, 0.8, 0, 0);
        assertFalse(b.loc.status(), b.loc.poseLost());
    }

    /** The point of losing the pose: Kinetic's auto runner stops the drive instead of chasing a pose that lags. */
    @Test
    public void anAutoStopsWhenNoEncoderCounts() {
        final Bot b = new Bot("tank", 2, null);
        for (FakeWheel w : b.wheels) w.unplugged = true;
        final KineticDrivetrain drive = KineticDrivetrains.tank(b.loc.asPoseSource(), TRACK,
                new KineticDrivetrains.TankOutput() {
                    @Override
                    public void drive(double leftInPerS, double rightInPerS) {
                        b.wheels[0].power = leftInPerS / 60;
                        b.wheels[1].power = rightInPerS / 60;
                    }
                });
        KineticAuto.configure(drive);
        KineticAuto.start(KineticCommands.run(new Runnable() {
            @Override
            public void run() {
                drive.driveFieldRelative(40, 0, 0);
            }
        }));
        KineticAuto.update();
        assertTrue("the auto drives", b.wheels[0].power > 0.5);
        for (int i = 0; i < 20; i++) {
            b.loop();
            KineticAuto.update();
        }
        assertFalse("the auto stopped", KineticAuto.isRunning());
        assertEquals(0, b.wheels[0].power, 0);
        assertEquals(0, b.wheels[1].power, 0);
    }
}