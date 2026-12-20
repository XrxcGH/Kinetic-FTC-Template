package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.kinetic.Kinetic;
import com.kinetic.auto.KineticDrivetrains;
import com.kinetic.auto.KineticProject;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.Resolved;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

/**
 * MecanumDrive on a fake DriveIO: zero input gives zero power, slow mode, desaturation keeps the wheel ratios,
 * field-centric rotation by the heading the caller passes (Kinetic.driveHeading's in TeleOp), and the auto drivetrain.
 */
public class MecanumDriveTest {
    private static final double EPS = 1e-9;

    private double driveSpeed;
    private double turnSpeed;
    private double slowScale;
    private double deadband;
    private double gearRatio;
    private double batteryFilter;
    private int batteryEveryLoops;

    private FakeDriveIO io;
    private FakePose pose;
    private MecanumDrive drive;

    /** A pose source the test moves by hand. */
    private static final class FakePose implements KineticDrivetrains.PoseSource {
        double x;
        double y;
        double heading;

        @Override
        public double[] pose() {
            return new double[]{x, y, heading};
        }

        @Override
        public void setPose(double x, double y, double headingRad) {
            this.x = x;
            this.y = y;
            this.heading = headingRad;
        }
    }

    @Before
    public void setUp() {
        driveSpeed = RobotConstants.Drive.TELEOP_DRIVE_SPEED;
        turnSpeed = RobotConstants.Drive.TELEOP_TURN_SPEED;
        slowScale = RobotConstants.Drive.SLOW_MODE_SCALE;
        deadband = RobotConstants.Controls.STICK_DEADBAND;
        gearRatio = RobotConstants.Drive.GEAR_RATIO;
        batteryFilter = RobotConstants.Drive.BATTERY_FILTER;
        batteryEveryLoops = RobotConstants.Drive.BATTERY_EVERY_LOOPS;
        RobotConstants.Drive.TELEOP_DRIVE_SPEED = 1.0;
        RobotConstants.Drive.TELEOP_TURN_SPEED = 1.0;
        RobotConstants.Drive.SLOW_MODE_SCALE = 0.4;
        RobotConstants.Controls.STICK_DEADBAND = 0.05;
        io = new FakeDriveIO();
        pose = new FakePose();
        drive = new MecanumDrive(io, pose, KineticProject.defaults(), null);
    }

    @After
    public void tearDown() {
        RobotConstants.Drive.TELEOP_DRIVE_SPEED = driveSpeed;
        RobotConstants.Drive.TELEOP_TURN_SPEED = turnSpeed;
        RobotConstants.Drive.SLOW_MODE_SCALE = slowScale;
        RobotConstants.Controls.STICK_DEADBAND = deadband;
        RobotConstants.Drive.GEAR_RATIO = gearRatio;
        RobotConstants.Drive.BATTERY_FILTER = batteryFilter;
        RobotConstants.Drive.BATTERY_EVERY_LOOPS = batteryEveryLoops;
    }

    /** A project whose feedforward is in volts, so the drive reads the battery. */
    private static KineticProject voltsProject() {
        return KineticProject.parse(
                "{\"version\":1,\"controller\":{\"feedforward\":{\"kV\":0.5,\"units\":\"volts\"}}}");
    }

    private void assertPowers(double fl, double fr, double bl, double br) {
        assertArrayEquals(new double[]{fl, fr, bl, br}, io.powers, 1e-6);
    }

    @Test
    public void zeroInputGivesZeroPower() {
        io.setPowers(0.3, 0.3, 0.3, 0.3);
        drive.drive(0, 0, 0, false);
        assertPowers(0, 0, 0, 0);

        drive.drive(0, 0, 0, true);
        assertPowers(0, 0, 0, 0);

        drive.driveFieldCentric(0, 0, 0, false, 1.2);
        assertPowers(0, 0, 0, 0);
    }

    @Test
    public void readingsInsideTheDeadbandAreZero() {
        drive.drive(0.04, -0.05, 0.03, false);
        assertPowers(0, 0, 0, 0);
        drive.drive(Double.NaN, 0, 0, false);
        assertPowers(0, 0, 0, 0);
    }

    @Test
    public void forwardStrafeAndTurnFollowTheMecanumSigns() {
        drive.drive(0.5, 0, 0, false);
        assertPowers(0.5, 0.5, 0.5, 0.5);
        drive.drive(0, 0.5, 0, false); // left
        assertPowers(-0.5, 0.5, 0.5, -0.5);
        drive.drive(0, 0, 0.5, false); // counter-clockwise
        assertPowers(-0.5, 0.5, -0.5, 0.5);
    }

    @Test
    public void speedCapsScaleDriveAndTurn() {
        RobotConstants.Drive.TELEOP_DRIVE_SPEED = 0.8;
        RobotConstants.Drive.TELEOP_TURN_SPEED = 0.5;
        drive.drive(1, 0, 0, false);
        assertPowers(0.8, 0.8, 0.8, 0.8);
        drive.drive(0, 0, 1, false);
        assertPowers(-0.5, 0.5, -0.5, 0.5);
    }

    @Test
    public void slowModeScalesDriveAndTurn() {
        drive.drive(1, 0, 0, true);
        assertPowers(0.4, 0.4, 0.4, 0.4);
        drive.drive(0, 0, -1, true);
        assertPowers(0.4, -0.4, 0.4, -0.4);

        RobotConstants.Drive.SLOW_MODE_SCALE = 0.25;
        drive.drive(0.8, 0, 0, true);
        assertPowers(0.2, 0.2, 0.2, 0.2);
        drive.drive(0.8, 0, 0, false);
        assertPowers(0.8, 0.8, 0.8, 0.8);
    }

    @Test
    public void desaturationKeepsRatios() {
        // raw wheel mix for forward 1, left 0.5, turn 0.5: FL 0, FR 2, BL 1, BR 1
        double[] raw = {1 - 0.5 - 0.5, 1 + 0.5 + 0.5, 1 + 0.5 - 0.5, 1 - 0.5 + 0.5};
        drive.drive(1, 0.5, 0.5, false);
        double max = 0;
        for (double p : io.powers) max = Math.max(max, Math.abs(p));
        assertEquals("the largest wheel runs at full power", 1.0, max, EPS);
        for (int i = 0; i < 4; i++) {
            assertEquals("wheel " + i + " keeps its share", raw[i] / 2, io.powers[i], EPS);
        }

        // full forward and full turn: FL 0, FR 2, BL 0, BR 2 -> 0, 1, 0, 1
        drive.drive(1, 0, 1, false);
        assertPowers(0, 1, 0, 1);

        // nothing above 1: no scaling
        drive.drive(0.3, 0.2, 0.1, false);
        assertPowers(0.3 - 0.2 - 0.1, 0.3 + 0.2 + 0.1, 0.3 + 0.2 - 0.1, 0.3 - 0.2 + 0.1);
    }

    @Test
    public void desaturateHelperKeepsRatiosOfNegativePowers() {
        double[] p = MecanumDrive.desaturate(new double[]{-3, 1.5, 0, 0.75});
        assertArrayEquals(new double[]{-1, 0.5, 0, 0.25}, p, EPS);
    }

    @Test
    public void fieldCentricRotatesTheSticksByTheHeading() {
        // facing field left (counter-clockwise 90 degrees): stick forward = field forward = the robot's right
        drive.driveFieldCentric(0.5, 0, 0, false, Math.PI / 2);
        assertPowers(0.5, -0.5, -0.5, 0.5);

        drive.driveFieldCentric(0.5, 0, 0, false, Math.PI); // facing the driver
        assertPowers(-0.5, -0.5, -0.5, -0.5);

        // facing field right: stick left = field left = behind the robot
        drive.driveFieldCentric(0, 0.5, 0, false, -Math.PI / 2);
        assertPowers(-0.5, -0.5, -0.5, -0.5);

        // turning is the same in both modes
        drive.driveFieldCentric(0, 0, 0.5, false, -Math.PI / 2);
        assertPowers(-0.5, 0.5, -0.5, 0.5);
    }

    @Test
    public void fieldCentricAtAnAngleKeepsTheStickMagnitude() {
        drive.driveFieldCentric(0.6, 0, 0, false, Math.toRadians(30));
        double c = Math.cos(Math.toRadians(30));
        double s = Math.sin(Math.toRadians(30));
        double f = 0.6 * c;
        double l = -0.6 * s;
        assertPowers(f - l, f + l, f + l, f - l);
    }

    @Test
    public void robotCentricIgnoresTheHeading() {
        pose.heading = Math.PI / 2;
        drive.drive(0.5, 0, 0, false);
        assertPowers(0.5, 0.5, 0.5, 0.5);
    }

    @Test
    public void aHeadingThatIsNotANumberDrivesRobotCentric() {
        drive.driveFieldCentric(0.5, 0, 0, false, Double.NaN);
        assertPowers(0.5, 0.5, 0.5, 0.5);
        drive.driveFieldCentric(0.5, 0, 0, false, Double.POSITIVE_INFINITY);
        assertPowers(0.5, 0.5, 0.5, 0.5);
    }

    @Test
    public void fieldCentricUsesTheHeadingPassedInNotThePoseSource() {
        pose.heading = Math.PI; // the localizer's heading is not field "forward"; the caller's heading is
        drive.driveFieldCentric(0.5, 0, 0, false, 0);
        assertPowers(0.5, 0.5, 0.5, 0.5);
    }

    @Test
    public void teleOpUsesTheProjectStrafeMultiplier() {
        KineticProject p = KineticProject.parse("{\"version\":1,\"robot\":{\"strafeMultiplier\":1.2}}");
        MecanumDrive d = new MecanumDrive(io, pose, p, null);
        d.drive(0, 0.5, 0, false);
        assertPowers(-0.6, 0.6, 0.6, -0.6);
    }

    @Test
    public void batteryIsReadOnlyInVoltsModeAndEveryFewLoops() {
        drive.update();
        drive.update();
        assertEquals("power-mode feedforward never needs the battery", 0, io.batteryReads);

        RobotConstants.Drive.BATTERY_EVERY_LOOPS = 5;
        MecanumDrive d = new MecanumDrive(io, pose, voltsProject(), null);
        d.update();
        assertEquals("the first update reads the battery", 1, io.batteryReads);
        for (int i = 0; i < 4; i++) d.update();
        assertEquals(1, io.batteryReads);
        d.update();
        assertEquals(2, io.batteryReads);
    }

    @Test
    public void batteryReadSpacingFollowsTheConstant() {
        RobotConstants.Drive.BATTERY_EVERY_LOOPS = 2;
        MecanumDrive d = new MecanumDrive(io, pose, voltsProject(), null);
        for (int i = 0; i < 5; i++) d.update();
        assertEquals("loops 1, 3, and 5 read the battery", 3, io.batteryReads);

        RobotConstants.Drive.BATTERY_EVERY_LOOPS = 1; // tuned live: every loop from now on
        d.update();
        d.update();
        assertEquals(5, io.batteryReads);

        RobotConstants.Drive.BATTERY_EVERY_LOOPS = 0; // out of range: treated as every loop
        d.update();
        assertEquals(6, io.batteryReads);
    }

    @Test
    public void batteryFilterFollowsTheConstant() {
        RobotConstants.Drive.BATTERY_EVERY_LOOPS = 1;
        RobotConstants.Drive.BATTERY_FILTER = 0.1;
        MecanumDrive d = new MecanumDrive(io, pose, voltsProject(), null);
        io.volts = 12.0;
        d.update();
        assertEquals("the first reading is taken as it is", 12.0, d.filteredBatteryVolts(), EPS);
        io.volts = 11.0;
        d.update();
        assertEquals(12.0 - 0.1, d.filteredBatteryVolts(), EPS);

        RobotConstants.Drive.BATTERY_FILTER = 1.0; // each reading as it is
        io.volts = 10.0;
        d.update();
        assertEquals(10.0, d.filteredBatteryVolts(), EPS);

        io.volts = Double.NaN; // no reading: the filtered value is kept
        d.update();
        assertEquals(10.0, d.filteredBatteryVolts(), EPS);
    }

    @Test
    public void noPoseSourceStillDrives() {
        MecanumDrive d = new MecanumDrive(io, null, KineticProject.defaults(), null);
        d.drive(0.5, 0, 0, false);
        assertPowers(0.5, 0.5, 0.5, 0.5);
        assertArrayEquals(new double[]{0, 0, 0}, d.pose(), EPS);
    }

    @Test
    public void stopSendsZeroPower() {
        drive.drive(1, 0, 0, false);
        drive.stop();
        assertPowers(0, 0, 0, 0);
    }

    @Test
    public void autoDrivetrainSendsAllFourPowersInOneWrite() {
        int before = io.writes;
        drive.driveFieldRelative(20, 0, 0);
        assertEquals(before + 1, io.writes);
        assertTrue(io.powers[0] > 0);
        for (int i = 1; i < 4; i++) assertEquals(io.powers[0], io.powers[i], EPS);
        for (int i = 0; i < 4; i++) assertEquals(io.powers[i], drive.power(i), EPS);
    }

    @Test
    public void autoDrivetrainIsFieldRelative() {
        pose.heading = Math.PI / 2;
        drive.pose(); // the auto runner reads the pose first each update
        drive.driveFieldRelative(20, 0, 0); // field +x = the robot's right
        assertTrue(io.powers[DriveIO.FRONT_LEFT] > 0);
        assertTrue(io.powers[DriveIO.FRONT_RIGHT] < 0);
        assertTrue(io.powers[DriveIO.BACK_LEFT] < 0);
        assertTrue(io.powers[DriveIO.BACK_RIGHT] > 0);
        assertEquals(io.powers[DriveIO.FRONT_LEFT], -io.powers[DriveIO.FRONT_RIGHT], 1e-9);

        drive.driveFieldRelative(0, 0, 0);
        assertPowers(0, 0, 0, 0);
    }

    @Test
    public void setPoseResetsThePoseSource() {
        drive.setPose(10, -4, 0.5);
        assertEquals(10, pose.x, EPS);
        assertEquals(-4, pose.y, EPS);
        assertEquals(0.5, pose.heading, EPS);
        assertArrayEquals(new double[]{10, -4, 0.5}, drive.pose(), EPS);
    }

    @Test
    public void chassisSpeedsComeFromTheWheelVelocities() {
        double inPerTick = Math.PI * RobotConstants.Drive.WHEEL_DIAMETER_IN
                / (Resolved.fromConstants().driveTicksPerRev() * RobotConstants.Drive.GEAR_RATIO);
        io.velocities[0] = 100;
        io.velocities[1] = 100;
        io.velocities[2] = 100;
        io.velocities[3] = 100;
        drive.update();
        double[] c = drive.chassisSpeeds();
        assertNotNull(c);
        assertEquals(100 * inPerTick, c[0], 1e-9);
        assertEquals(0, c[1], 1e-9);
        assertEquals(0, c[2], 1e-9);

        // spin in place counter-clockwise: left wheels back, right wheels forward
        io.velocities[0] = -100;
        io.velocities[1] = 100;
        io.velocities[2] = -100;
        io.velocities[3] = 100;
        drive.update();
        c = drive.chassisSpeeds();
        double r = (KineticProject.defaults().robot.trackWidthIn + KineticProject.defaults().robot.wheelbaseIn) / 2;
        assertEquals(0, c[0], 1e-9);
        assertEquals(0, c[1], 1e-9);
        assertEquals(100 * inPerTick / r, c[2], 1e-9);
    }

    @Test
    public void anXDriveMeasuresWithItsOwnTurnRadiusAndWheelAngle() {
        KineticProject x = KineticProject.parse(
                "{\"version\":1,\"robot\":{\"drivetrain\":\"xdrive\",\"trackWidthIn\":14,\"wheelbaseIn\":14}}");
        MecanumDrive d = new MecanumDrive(io, pose, x, null);
        double inPerTick = Math.PI * RobotConstants.Drive.WHEEL_DIAMETER_IN
                / (Resolved.fromConstants().driveTicksPerRev() * RobotConstants.Drive.GEAR_RATIO);
        double cos45 = Math.cos(Math.PI / 4);

        // each wheel rolls cos 45 deg of the chassis motion along its axis
        for (int i = 0; i < 4; i++) io.velocities[i] = 100;
        d.update();
        assertEquals(100 * inPerTick / cos45, d.chassisSpeeds()[0], 1e-9);
        assertEquals(0, d.chassisSpeeds()[1], 1e-9);
        io.velocities[DriveIO.FRONT_LEFT] = -100;
        io.velocities[DriveIO.FRONT_RIGHT] = 100;
        io.velocities[DriveIO.BACK_LEFT] = 100;
        io.velocities[DriveIO.BACK_RIGHT] = -100;
        d.update();
        assertEquals(0, d.chassisSpeeds()[0], 1e-9);
        assertEquals(100 * inPerTick / cos45, d.chassisSpeeds()[1], 1e-9);

        // spin in place: the radius is half the wheel diagonal (KineticProject.effectiveRadiusIn)
        io.velocities[DriveIO.FRONT_LEFT] = -100;
        io.velocities[DriveIO.FRONT_RIGHT] = 100;
        io.velocities[DriveIO.BACK_LEFT] = -100;
        io.velocities[DriveIO.BACK_RIGHT] = 100;
        d.update();
        assertEquals(x.effectiveRadiusIn(), Math.sqrt(7 * 7 + 7 * 7), 1e-9);
        assertEquals(100 * inPerTick / x.effectiveRadiusIn(), d.chassisSpeeds()[2], 1e-9);
    }

    @Test
    public void anXDriveTakesTheMecanumTeleOpPowers() {
        KineticProject x = KineticProject.parse("{\"version\":1,\"robot\":{\"drivetrain\":\"xdrive\"}}");
        FakeDriveIO xio = new FakeDriveIO();
        MecanumDrive d = new MecanumDrive(xio, pose, x, null);
        double[][] inputs = {{0.5, 0, 0}, {0, 0.5, 0}, {0, 0, 0.5}, {1, 0.5, 0.5}, {-0.3, 0.7, -0.2}};
        for (double[] in : inputs) {
            drive.drive(in[0], in[1], in[2], false);
            d.drive(in[0], in[1], in[2], false);
            assertArrayEquals(io.powers, xio.powers, EPS);
        }
    }

    @Test
    public void gearRatioIsMotorTurnsPerWheelTurn() {
        RobotConstants.Drive.GEAR_RATIO = 1.0;
        for (int i = 0; i < 4; i++) io.velocities[i] = 200;
        drive.update();
        double direct = drive.chassisSpeeds()[0];
        assertTrue(direct > 0);

        RobotConstants.Drive.GEAR_RATIO = 2.0; // geared down 2:1: the wheel turns once per two motor turns
        assertEquals("the same motor speed rolls the wheel half as fast", direct / 2, drive.chassisSpeeds()[0], 1e-9);

        RobotConstants.Drive.GEAR_RATIO = 0;
        assertNull("a gear ratio of 0 is not usable", drive.chassisSpeeds());
    }

    @Test
    public void updatePublishesWithoutThrowing() {
        MecanumDrive published = new MecanumDrive(io, pose, KineticProject.defaults(), Kinetic.drive("DriveTest"));
        published.drive(0.5, 0.2, 0.1, false);
        io.volts = Double.NaN; // no battery reading: ignored
        published.update();
        io.volts = 12.0;
        published.update();
        published.driveFieldRelative(10, 0, 0);
        published.update();
    }
}
