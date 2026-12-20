package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.kinetic.Kinetic;
import com.kinetic.auto.KineticDrivetrains;
import com.kinetic.auto.KineticProject;
import com.kinetic.core.KineticCore;
import com.kinetic.core.Topic;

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
 * TankDrive on a fake DriveIO (design 8.3): arcade mixing with MecanumDrive's deadband, speed caps, slow mode, and
 * desaturation; the strafe input and field-centric are ignored; the two-motor and four-motor pairs get the same powers
 * per side; autos go through Kinetic's tank adapter; and the Drive/ topics are published.
 */
public class TankDriveTest {
    private static final double EPS = 1e-9;
    private static final String TANK_PROJECT = "{\"version\":1,\"robot\":{\"drivetrain\":\"tank\",\"trackWidthIn\":15,"
            + "\"maxWheelSpeedIn\":60}}";

    private double driveSpeed;
    private double turnSpeed;
    private double slowScale;
    private double deadband;
    private double gearRatio;

    private FakeDriveIO io;
    private FakePose pose;
    private TankDrive drive;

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
        RobotConstants.Drive.TELEOP_DRIVE_SPEED = 1.0;
        RobotConstants.Drive.TELEOP_TURN_SPEED = 1.0;
        RobotConstants.Drive.SLOW_MODE_SCALE = 0.4;
        RobotConstants.Controls.STICK_DEADBAND = 0.05;
        io = new FakeDriveIO();
        pose = new FakePose();
        drive = new TankDrive(io, pose, true, project(), null);
    }

    @After
    public void tearDown() {
        RobotConstants.Drive.TELEOP_DRIVE_SPEED = driveSpeed;
        RobotConstants.Drive.TELEOP_TURN_SPEED = turnSpeed;
        RobotConstants.Drive.SLOW_MODE_SCALE = slowScale;
        RobotConstants.Controls.STICK_DEADBAND = deadband;
        RobotConstants.Drive.GEAR_RATIO = gearRatio;
    }

    private static KineticProject project() {
        return KineticProject.parse(TANK_PROJECT);
    }

    /** Left side, then right side; each side's two motors must match. */
    private void assertSides(double left, double right) {
        assertArrayEquals(new double[]{left, right, left, right}, io.powers, 1e-6);
    }

    @Test
    public void zeroInputGivesZeroPower() {
        io.setPowers(0.3, 0.3, 0.3, 0.3);
        drive.drive(0, 0, 0, false);
        assertSides(0, 0);
        drive.drive(0, 0, 0, true);
        assertSides(0, 0);
        drive.driveFieldCentric(0, 0, 0, false, 1.2);
        assertSides(0, 0);
    }

    @Test
    public void readingsInsideTheDeadbandAreZero() {
        drive.drive(0.04, 0, -0.05, false);
        assertSides(0, 0);
        drive.drive(Double.NaN, 0, 0, false);
        assertSides(0, 0);
    }

    @Test
    public void forwardAndTurnMixArcadeStyle() {
        drive.drive(0.5, 0, 0, false);
        assertSides(0.5, 0.5);
        drive.drive(0, 0, 0.5, false); // counter-clockwise: the left side backward, the right side forward
        assertSides(-0.5, 0.5);
        drive.drive(0.3, 0, 0.2, false);
        assertSides(0.1, 0.5);
    }

    @Test
    public void theStrafeInputIsIgnored() {
        drive.drive(0, 0.8, 0, false);
        assertSides(0, 0);
        drive.drive(0.5, -1, 0, false);
        assertSides(0.5, 0.5);
    }

    @Test
    public void withNoStrafeTheMecanumDriveGivesTheSamePowers() {
        FakeDriveIO mecanumIo = new FakeDriveIO();
        MecanumDrive mecanum = new MecanumDrive(mecanumIo, pose, KineticProject.defaults(), null);
        double[][] inputs = {{0.5, 0}, {0, -0.7}, {1, 1}, {-0.6, 0.9}, {0.03, 0.5}};
        for (double[] in : inputs) {
            for (boolean slow : new boolean[]{false, true}) {
                drive.drive(in[0], 0, in[1], slow);
                mecanum.drive(in[0], 0, in[1], slow);
                assertArrayEquals(mecanumIo.powers, io.powers, EPS);
            }
        }
    }

    @Test
    public void speedCapsScaleDriveAndTurn() {
        RobotConstants.Drive.TELEOP_DRIVE_SPEED = 0.8;
        RobotConstants.Drive.TELEOP_TURN_SPEED = 0.5;
        drive.drive(1, 0, 0, false);
        assertSides(0.8, 0.8);
        drive.drive(0, 0, 1, false);
        assertSides(-0.5, 0.5);
    }

    @Test
    public void slowModeScalesDriveAndTurn() {
        drive.drive(1, 0, 0, true);
        assertSides(0.4, 0.4);
        drive.drive(0, 0, -1, true);
        assertSides(0.4, -0.4);
    }

    @Test
    public void desaturationKeepsTheRatioOfTheSides() {
        drive.drive(1, 0, 0.5, false); // raw 0.5 and 1.5: divide both by 1.5
        assertSides(0.5 / 1.5, 1);
        drive.drive(1, 0, 1, false); // raw 0 and 2
        assertSides(0, 1);
        drive.drive(-1, 0, 1, false); // raw -2 and 0
        assertSides(-1, 0);
    }

    @Test
    public void fieldCentricDrivesRobotCentric() {
        drive.driveFieldCentric(0.5, 0, 0, false, Math.PI / 2);
        assertSides(0.5, 0.5);
        drive.driveFieldCentric(0.5, 0.5, 0.2, false, Math.PI);
        assertSides(0.3, 0.7);
    }

    @Test
    public void twoMotorAndFourMotorPairsGetTheSamePowersPerSide() {
        FakeDriveIO twoIo = new FakeDriveIO();
        TankDrive two = new TankDrive(twoIo, pose, false, project(), null);
        assertTrue(drive.hasBackPair());
        assertTrue(!two.hasBackPair());
        drive.drive(0.6, 0, 0.3, false);
        two.drive(0.6, 0, 0.3, false);
        assertArrayEquals(io.powers, twoIo.powers, EPS);

        drive.driveFieldRelative(20, 0, 0);
        two.driveFieldRelative(20, 0, 0);
        assertArrayEquals(io.powers, twoIo.powers, EPS);
    }

    @Test
    public void stopSendsZeroPower() {
        drive.drive(1, 0, 0, false);
        drive.stop();
        assertSides(0, 0);
    }

    @Test
    public void autosGoThroughTheLibrarysTankAdapter() {
        int before = io.writes;
        drive.driveFieldRelative(30, 0, 0); // straight ahead at half of the 60 in/s max wheel speed
        assertEquals("all four powers in one write", before + 1, io.writes);
        assertSides(0.5, 0.5);
        for (int i = 0; i < 4; i++) assertEquals(io.powers[i], drive.power(i), EPS);

        drive.driveFieldRelative(0, 0, 2); // turning in place: side speed = omega x trackWidth / 2 = 15 in/s
        assertSides(-0.25, 0.25);

        pose.heading = Math.PI / 2;
        drive.pose(); // the auto runner reads the pose first each update
        drive.driveFieldRelative(0, 30, 0); // field +y is the robot's forward now
        assertSides(0.5, 0.5);

        drive.driveFieldRelative(0, 0, 0);
        assertSides(0, 0);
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
    public void chassisSpeedsComeFromEachSidesMotors() {
        double inPerTick = Math.PI * RobotConstants.Drive.WHEEL_DIAMETER_IN
                / (Resolved.fromConstants().driveTicksPerRev() * RobotConstants.Drive.GEAR_RATIO);
        for (int i = 0; i < 4; i++) io.velocities[i] = 100;
        drive.update();
        double[] c = drive.chassisSpeeds();
        assertNotNull(c);
        assertEquals(100 * inPerTick, c[0], EPS);
        assertEquals(0, c[1], EPS);
        assertEquals(0, c[2], EPS);

        // spin in place counter-clockwise: the left side back, the right side forward; radius = trackWidth / 2
        io.velocities[DriveIO.FRONT_LEFT] = -100;
        io.velocities[DriveIO.BACK_LEFT] = -100;
        io.velocities[DriveIO.FRONT_RIGHT] = 100;
        io.velocities[DriveIO.BACK_RIGHT] = 100;
        drive.update();
        c = drive.chassisSpeeds();
        assertEquals(0, c[0], EPS);
        assertEquals(100 * inPerTick / 7.5, c[2], EPS);

        // a two-motor tank reads only the front pair (its back slots read 0)
        FakeDriveIO twoIo = new FakeDriveIO();
        twoIo.velocities[DriveIO.FRONT_LEFT] = 100;
        twoIo.velocities[DriveIO.FRONT_RIGHT] = 100;
        TankDrive two = new TankDrive(twoIo, pose, false, project(), null);
        two.update();
        assertEquals(100 * inPerTick, two.chassisSpeeds()[0], EPS);

        RobotConstants.Drive.GEAR_RATIO = 0;
        assertNull("a gear ratio of 0 is not usable", drive.chassisSpeeds());
    }

    private static Object topicValue(String name) {
        Topic t = KineticCore.get().topics().get(name);
        return t == null ? null : t.value();
    }

    @Test
    public void updatePublishesTheDriveTopicsInTheTwoSidedForm() {
        TankDrive published = new TankDrive(io, pose, true, project(), Kinetic.drive("TankDriveTest"));
        published.drive(0.5, 0, 0.25, false);
        published.update();
        assertEquals(0.25, ((Number) topicValue("TankDriveTest/left/power")).doubleValue(), EPS);
        assertEquals(0.75, ((Number) topicValue("TankDriveTest/right/power")).doubleValue(), EPS);
        assertNotNull(topicValue("TankDriveTest/left/velocity"));
        assertNotNull(topicValue("TankDriveTest/Chassis"));
        assertNotNull(topicValue("TankDriveTest/Command"));
        published.driveFieldRelative(10, 0, 0);
        published.update();
    }
}
