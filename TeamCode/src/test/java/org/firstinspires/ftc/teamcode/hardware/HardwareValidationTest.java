package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.motors.GoBILDA5201Series;
import com.qualcomm.hardware.motors.NeveRest20Gearmotor;
import com.qualcomm.hardware.motors.RevRobotics20HdHexMotor;
import com.qualcomm.hardware.motors.RevRobotics40HdHexMotor;
import com.qualcomm.hardware.motors.RevRoboticsUltraPlanetaryHdHexMotor;
import com.qualcomm.robotcore.hardware.configuration.UnspecifiedMotor;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.TemplateAssets;
import org.firstinspires.ftc.teamcode.hardware.HardwareValidation.Level;
import org.firstinspires.ftc.teamcode.hardware.HardwareValidation.Part;
import org.firstinspires.ftc.teamcode.hardware.HardwareValidation.Problem;
import org.junit.Assume;
import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.GOBILDA;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.check;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.driveMotors;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.messages;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.plain;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.shipped;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

/**
 * HardwareValidation: the exact error list for the shipped constants on an empty configuration in each phase, a clean
 * pass with the default configuration names, and one case per validation row this lane implements (design 2.7).
 */
public class HardwareValidationTest {
    private static final Inventory.MotorType REV_20 = Inventory.MotorType.ofSdkClass(RevRobotics20HdHexMotor.class);
    private static final Inventory.MotorType REV_40 = Inventory.MotorType.ofSdkClass(RevRobotics40HdHexMotor.class);
    private static final Inventory.MotorType ULTRA =
            Inventory.MotorType.ofSdkClass(RevRoboticsUltraPlanetaryHdHexMotor.class);

    private static String missingMotor(String drivetrain, String name, String constant) {
        return "Drive (" + drivetrain + "): no motor named \"" + name + "\". Configured motors: none. Rename them in "
                + "the Driver Station configuration, or change RobotConstants.Hardware." + constant + ".";
    }

    private static List<String> missingDriveMotors() {
        return Arrays.asList(missingMotor("mecanum", "frontLeft", "FRONT_LEFT"),
                missingMotor("mecanum", "frontRight", "FRONT_RIGHT"),
                missingMotor("mecanum", "backLeft", "BACK_LEFT"),
                missingMotor("mecanum", "backRight", "BACK_RIGHT"));
    }

    // ------------------------------------------------------------------------------------------------ phases

    /**
     * Before FB-T4 (Localizer.TYPE is pinpoint): the shipped constants on an empty configuration report the four drive
     * motors and the Pinpoint, and nothing else. Lane fb-auto flips the default to auto; this case then sets pinpoint.
     */
    @Test
    public void shippedConstantsOnAnEmptyConfigurationBeforeFbT4() {
        Assume.assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        List<String> expected = new java.util.ArrayList<String>(missingDriveMotors());
        expected.add("Odometry (pinpoint): no goBILDA Pinpoint named \"pinpoint\". Configured odometry devices: none. "
                + "Configure it, or set Localizer.TYPE to the odometry the robot has.");
        assertEquals(expected, messages(check(shipped(), Inventory.empty()), Level.ERROR));
    }

    /** After FB-T4 (Localizer.TYPE auto, which falls through to driveEncoders): the drive motors and the hub IMU. */
    @Test
    public void shippedConstantsOnAnEmptyConfigurationAfterFbT4() {
        Assume.assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        HardwareSelection.Inputs in = shipped();
        in.odometry = HardwareSelection.AUTO;
        List<String> expected = new java.util.ArrayList<String>(missingDriveMotors());
        expected.add("Odometry driveEncoders needs a heading, and no IMU named \"imu\" is configured. Configure the hub "
                + "IMU as \"imu\", or use a localizer with its own heading (pinpoint, otos, or deadWheels3).");
        assertEquals(expected, messages(check(in, Inventory.empty()), Level.ERROR));
    }

    @Test
    public void theDefaultConfigurationNamesPass() {
        Assume.assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        Inventory inv = driveMotors(GOBILDA).pinpoint("pinpoint").imu("imu").build();
        List<Problem> problems = check(shipped(), inv);
        assertEquals(Collections.<String>emptyList(), messages(problems, Level.ERROR));
        assertEquals(Collections.<String>emptyList(), messages(problems, Level.WARNING));
        // The shipped project's drive kV is 0 (PJ:64), so the one information line says what the follower does.
        assertEquals(1, messages(problems, Level.INFO).size());
        assertTrue(messages(problems, Level.INFO).get(0).startsWith("Drive kV is 0 in kinetic.project.json"));
    }

    // ------------------------------------------------------------------------------------------------ ids

    @Test
    public void anUnknownDriveMotorListsEveryValidId() {
        HardwareSelection.Inputs in = plain();
        in.driveMotor = "gobilda-312";
        List<String> errors = messages(check(in, driveMotors(GOBILDA).pinpoint("pinpoint").build()), Level.ERROR);
        assertEquals(1, errors.size());
        String m = errors.get(0);
        assertTrue(m, m.startsWith("Setup.DRIVE_MOTOR is \"gobilda-312\"; use one of gobilda-5203-6000, "));
        assertTrue(m, m.contains(", rev-hd-hex-up-60, sdk, or custom."));
    }

    @Test
    public void anUnknownLocalizerListsEveryValidId() {
        HardwareSelection.Inputs in = plain();
        in.odometry = "pinpiont";
        assertEquals(Collections.singletonList("Localizer.TYPE is \"pinpiont\"; use one of auto, pinpoint, otos, "
                        + "deadWheels3, deadWheels2, or driveEncoders."),
                messages(check(in, driveMotors(GOBILDA).build()), Level.ERROR));
    }

    @Test
    public void anUnknownOrReservedDrivetrainIsRefused() {
        HardwareSelection.Inputs in = plain();
        in.drivetrain = "hdrive";
        Inventory inv = driveMotors(GOBILDA).pinpoint("pinpoint").build();
        assertEquals(Collections.singletonList("kinetic.project.json robot.drivetrain is \"hdrive\"; use mecanum, "
                + "tank, or xdrive."), messages(check(in, inv), Level.ERROR));
        in.drivetrain = "swerve";
        assertEquals(Collections.singletonList("kinetic.project.json robot.drivetrain is swerve, which has no FTC "
                + "runtime yet. Use mecanum, tank, or xdrive."), messages(check(in, inv), Level.ERROR));
    }

    // ------------------------------------------------------------------------------------------------ drivetrain

    @Test
    public void aTankProjectThatIsStillHolonomicIsAnError() {
        HardwareSelection.Inputs in = plain();
        in.drivetrain = "tank";
        in.holonomic = true;
        Inventory inv = Inventory.builder().motors(GOBILDA, "frontLeft", "frontRight").pinpoint("pinpoint").build();
        List<String> errors = messages(check(in, inv), Level.ERROR);
        assertEquals(1, errors.size());
        assertTrue(errors.get(0).startsWith("robot.drivetrain is tank but kinetic.project.json sets holonomic true."));
        in.holonomic = false;
        assertEquals(Collections.<String>emptyList(), messages(check(in, inv), Level.ERROR));
    }

    @Test
    public void aTankBackPairIsBothOrNeither() {
        HardwareSelection.Inputs in = plain();
        in.drivetrain = "tank";
        in.holonomic = false;
        Inventory inv = Inventory.builder().motors(GOBILDA, "frontLeft", "frontRight", "backLeft")
                .pinpoint("pinpoint").build();
        assertEquals(Collections.singletonList("Drive (tank): backLeft is configured but backRight is not. Configure "
                + "both or neither."), messages(check(in, inv), Level.ERROR));
    }

    @Test
    public void xdriveWarnsTeleOpOnlyAndAboutDriveEncoders() {
        HardwareSelection.Inputs in = plain();
        in.drivetrain = "xdrive";
        Inventory inv = driveMotors(GOBILDA).pinpoint("pinpoint").imu("imu").build();
        assertEquals(Collections.singletonList("xdrive: TeleOp only until Kinetic's X-drive follower kinematics ship; "
                + "autos plan as mecanum."), messages(check(in, inv), Level.WARNING));
        in.odometry = "driveEncoders";
        List<String> warnings = messages(check(in, inv), Level.WARNING);
        assertEquals(2, warnings.size());
        assertTrue(warnings.get(1).startsWith("xdrive with driveEncoders: the drive still uses mecanum chassis speeds"));
    }

    // ------------------------------------------------------------------------------------------------ sdk

    private static String sdkError(Inventory.MotorType type) {
        HardwareSelection.Inputs in = plain();
        in.driveMotor = Catalog.SDK;
        List<String> errors = messages(check(in, driveMotors(type).pinpoint("pinpoint").build()), Level.ERROR);
        assertEquals(errors.toString(), 1, errors.size());
        return errors.get(0);
    }

    @Test
    public void sdkIsRefusedOnTypesTheSdkCannotGive() {
        String series = sdkError(GOBILDA);
        assertEquals("Setup.DRIVE_MOTOR = sdk, but frontLeft is configured as \"GoBILDA 5202/3/4 series\", one SDK "
                + "type for every ratio. Set the catalog id, or custom with the ticks field.", series);
        assertTrue(sdkError(ULTRA).contains("one SDK type for every UltraPlanetary stack"));
        assertTrue(sdkError(Inventory.MotorType.ofSdkClass(UnspecifiedMotor.class))
                .contains("\"Unspecified Motor\", which has no motor data of its own"));
        assertTrue(sdkError(Inventory.MotorType.ofSdkClass(GoBILDA5201Series.class))
                .contains("\"GoBILDA 5201 series\", whose SDK values are not confirmed for one ratio"));
    }

    @Test
    public void sdkOnAnExactTypePasses() {
        HardwareSelection.Inputs in = plain();
        in.driveMotor = Catalog.SDK;
        List<Problem> problems = check(in, driveMotors(REV_20).pinpoint("pinpoint").build());
        assertEquals(Collections.<String>emptyList(), messages(problems, Level.ERROR));
        assertEquals(Collections.<String>emptyList(), messages(problems, Level.WARNING));
    }

    @Test
    public void sdkWithMotorsOfDifferentTypesIsAnError() {
        HardwareSelection.Inputs in = plain();
        in.driveMotor = Catalog.SDK;
        Inventory inv = Inventory.builder().motors(REV_20, "frontLeft", "frontRight", "backRight")
                .motor("backLeft", REV_40).pinpoint("pinpoint").build();
        assertEquals(Collections.singletonList("Setup.DRIVE_MOTOR = sdk: frontLeft is RevRobotics20HDHexMotor but "
                + "backLeft is RevRobotics40HDHexMotor."), messages(check(in, inv), Level.ERROR));
    }

    @Test
    public void sdkOnTheNeveRest20TypeAddsTheOrbitalNote() {
        HardwareSelection.Inputs in = plain();
        in.driveMotor = Catalog.SDK;
        Inventory inv = driveMotors(Inventory.MotorType.ofSdkClass(NeveRest20Gearmotor.class)).pinpoint("pinpoint")
                .build();
        List<Problem> problems = check(in, inv);
        assertEquals(Collections.<String>emptyList(), messages(problems, Level.ERROR));
        assertEquals(Collections.singletonList("frontLeft is configured as \"NeveRest 20 Gearmotor\": using the SDK's "
                        + "560 ticks and 315 rpm, which are AndyMark am-3102's. An Orbital 20 has no SDK type; if that is "
                        + "the motor, set custom and type its counts."),
                messages(problems, Level.INFO));
    }

    // ------------------------------------------------------------------------------------------------ catalog and SDK

    @Test
    public void aConfiguredExactTypeThatIsNotTheSelectedMotorWarns() {
        HardwareSelection.Inputs in = plain();
        assertEquals(Collections.singletonList("frontLeft is configured as RevRobotics40HDHexMotor, but "
                        + "Setup.DRIVE_MOTOR is gobilda-5203-312."),
                messages(check(in, driveMotors(REV_40).pinpoint("pinpoint").build()), Level.WARNING));
    }

    @Test
    public void ultraPlanetaryPrintsTheCatalogAndTheSdkValues() {
        HardwareSelection.Inputs in = plain();
        in.driveMotor = "rev-hd-hex-up-20";
        assertEquals(Collections.singletonList("rev-hd-hex-up-20: catalog 529.2 ticks/rev, 317 rpm; the SDK's "
                        + "RevRoboticsUltraplanetaryHDHexMotor type says 560, 300. Using the catalog; Drive Tuning "
                        + "measures the truth."),
                messages(check(in, driveMotors(ULTRA).pinpoint("pinpoint").build()), Level.INFO));
    }

    @Test
    public void theGoBildaSeriesTypeIsNeverComparedWithTheCatalog() {
        List<Problem> problems = check(plain(), driveMotors(GOBILDA).pinpoint("pinpoint").build());
        assertEquals(Collections.<String>emptyList(), messages(problems, Level.WARNING));
        assertEquals(Collections.<String>emptyList(), messages(problems, Level.INFO));
    }

    // ------------------------------------------------------------------------------------------------ odometry

    @Test
    public void aMissingPinpointNamesTheConfiguredOtos() {
        HardwareSelection.Inputs in = plain();
        assertEquals(Collections.singletonList("Odometry (pinpoint): no goBILDA Pinpoint named \"pinpoint\". "
                        + "Configured odometry devices: otos. Set Localizer.TYPE = \"otos\"."),
                messages(check(in, driveMotors(GOBILDA).otos("otos").build()), Level.ERROR));
    }

    @Test
    public void aPinpointUnderAnotherNameGetsTheRenameFix() {
        assertEquals(Collections.singletonList("Found a goBILDA Pinpoint named \"odo\". Rename it to \"pinpoint\" in "
                        + "the configuration, or change RobotConstants.Hardware.PINPOINT."),
                messages(check(plain(), driveMotors(GOBILDA).pinpoint("odo").build()), Level.ERROR));
    }

    @Test
    public void deadWheelsNeedTheirEncoderPorts() {
        HardwareSelection.Inputs in = plain();
        in.odometry = "deadWheels3";
        List<String> errors = messages(check(in, driveMotors(GOBILDA).motor("parLeft", null).build()), Level.ERROR);
        assertEquals(2, errors.size());
        assertTrue(errors.get(0).startsWith("Odometry (deadWheels3): no encoder port named \"parRight\"."));
        assertTrue(errors.get(1).startsWith("Odometry (deadWheels3): no encoder port named \"perp\"."));
    }

    @Test
    public void aHubImuHeadingNeedsAnImuNamedImu() {
        HardwareSelection.Inputs in = plain();
        in.odometry = "deadWheels2";
        Inventory.Builder b = driveMotors(GOBILDA).motor("parLeft", null).motor("perp", null);
        assertEquals(Collections.singletonList("Odometry deadWheels2 needs a heading, and no IMU named \"imu\" is "
                        + "configured. Configure the hub IMU as \"imu\", or use a localizer with its own heading "
                        + "(pinpoint, otos, or deadWheels3)."),
                messages(check(in, b.build()), Level.ERROR));
        assertEquals(Collections.singletonList("Found an IMU named \"imu2\". Rename it to \"imu\" in the "
                        + "configuration, or change RobotConstants.Hardware.IMU."),
                messages(check(in, b.imu("imu2").build()), Level.ERROR));
    }

    @Test
    public void parallelImuFacingsAreAnError() {
        HardwareSelection.Inputs in = plain();
        in.odometry = "driveEncoders";
        in.imuLogoFacing = RobotConstants.HubFacing.UP;
        in.imuUsbFacing = RobotConstants.HubFacing.DOWN;
        assertEquals(Collections.singletonList("RobotConstants.Localizer.IMU_LOGO_FACING (UP) and IMU_USB_FACING "
                        + "(DOWN) must be at right angles to each other."),
                messages(check(in, driveMotors(GOBILDA).imu("imu").build()), Level.ERROR));
        // A localizer with its own heading does not read the facings.
        in.odometry = "pinpoint";
        assertEquals(Collections.<String>emptyList(),
                messages(check(in, driveMotors(GOBILDA).pinpoint("pinpoint").build()), Level.ERROR));
    }

    // ------------------------------------------------------------------------------------------------ custom, ticks

    @Test
    public void customNeedsItsTicksField() {
        HardwareSelection.Inputs in = plain();
        in.driveMotor = Catalog.CUSTOM;
        Inventory inv = driveMotors(GOBILDA).pinpoint("pinpoint").build();
        assertEquals(Collections.singletonList("Setup.DRIVE_MOTOR = custom: type Drive.TICKS_PER_REV (counts per "
                + "output turn)."), messages(check(in, inv), Level.ERROR));
        in.driveTicksPerRev = 600;
        assertEquals(Collections.<String>emptyList(), messages(check(in, inv), Level.ERROR));

        in.pod = Catalog.CUSTOM;
        assertEquals(Collections.singletonList("Setup.ODOMETRY_POD = custom: type "
                + "Localizer.PINPOINT_POD_TICKS_PER_MM."), messages(check(in, inv), Level.ERROR));
        in.pinpointPodTicksPerMm = 19.95;
        assertEquals(Collections.<String>emptyList(), messages(check(in, inv), Level.ERROR));
    }

    @Test
    public void typedTicksMoreThanFivePercentFromDerivedWarn() {
        HardwareSelection.Inputs in = plain();
        Inventory inv = driveMotors(GOBILDA).pinpoint("pinpoint").build();
        in.driveTicksPerRev = 600;
        assertEquals(Collections.singletonList("Drive.TICKS_PER_REV 600 typed; derived 537.7 from gobilda-5203-312."),
                messages(check(in, inv), Level.WARNING));
        in.driveTicksPerRev = 560; // 4.1% away: inside Kinetic's 5%
        assertEquals(Collections.<String>emptyList(), messages(check(in, inv), Level.WARNING));
    }

    // ------------------------------------------------------------------------------------------------ mechanisms

    @Test
    public void anEnabledLiftReportsItsTicksAndItsKvSeed() {
        HardwareSelection.Inputs in = plain();
        in.liftEnabled = true;
        in.liftSpoolDiameterIn = 1.496;
        in.liftTicksPerIn = 140;
        in.liftKv = 0.3;
        List<Problem> problems = check(in, driveMotors(GOBILDA).pinpoint("pinpoint").build());
        assertEquals(Collections.singletonList("Mechanisms.Lift.TICKS_PER_IN 140 typed; derived 114.4 from "
                + "gobilda-5203-312, spool 1.496 in."), messages(problems, Level.WARNING));
        assertEquals(Collections.singletonList("Mechanisms.Lift.KV 0.3 typed; datasheet seed 0.491 from "
                + "gobilda-5203-312, spool 1.496 in."), messages(problems, Level.INFO));
    }

    @Test
    public void aMechanismProblemTurnsOnlyThatMechanismOff() {
        HardwareSelection.Inputs in = plain();
        in.liftEnabled = true; // no spool diameter yet, and its ticks field is 0
        in.armEnabled = true;
        in.armMotor = "gobilda-117";
        in.armTicksPerDeg = 3.96;
        List<Problem> problems = check(in, driveMotors(GOBILDA).pinpoint("pinpoint").build());
        List<Problem> errors = HardwareValidation.at(problems, Level.ERROR);
        assertEquals(2, errors.size());
        assertEquals(Part.LIFT, errors.get(0).part);
        assertEquals("Mechanisms.Lift.TICKS_PER_IN is 0 and cannot be derived without the spool diameter: type it. "
                + "Lift stays off.", errors.get(0).message);
        assertEquals(Part.ARM, errors.get(1).part);
        assertTrue(errors.get(1).message.startsWith("Mechanisms.Arm.MOTOR is \"gobilda-117\"; use one of "));
        for (Problem p : errors) assertFalse(p.message, p.stopsInit());
        HardwareValidation.requireDriveReady(problems); // does not throw
    }

    @Test
    public void aFlywheelClampAboveFreeSpeedWarns() {
        HardwareSelection.Inputs in = plain();
        in.flywheelEnabled = true;
        in.flywheelTicksPerRev = 28;
        in.flywheelKv = 0.002;
        in.flywheelMaxRpm = 7000;
        assertEquals(Collections.singletonList("Mechanisms.Flywheel.MAX_RPM 7000 is above the free speed 6000 rpm "
                        + "from gobilda-5203-6000; the target cannot be reached."),
                messages(check(in, driveMotors(GOBILDA).pinpoint("pinpoint").build()), Level.WARNING));
        in.flywheelMaxRpm = 5000;
        assertEquals(Collections.<String>emptyList(),
                messages(check(in, driveMotors(GOBILDA).pinpoint("pinpoint").build()), Level.WARNING));
    }

    // ------------------------------------------------------------------------------------------------ vision, leds

    @Test
    public void anUnknownVisionOrLightIdTurnsOnlyThatPartOff() {
        HardwareSelection.Inputs in = plain();
        in.visionBackend = "photon";
        Inventory inv = driveMotors(GOBILDA).pinpoint("pinpoint").build();
        assertEquals(Collections.<String>emptyList(), messages(check(in, inv), Level.ERROR)); // vision is off
        in.visionEnabled = true;
        in.leds = "neopixel";
        List<Problem> errors = HardwareValidation.at(check(in, inv), Level.ERROR);
        assertEquals(2, errors.size());
        assertEquals("Vision.BACKEND is \"photon\"; use one of auto, webcam, or limelight. Vision stays off.",
                errors.get(0).message);
        assertEquals("Setup.LEDS is \"neopixel\"; use one of auto, gobildaRgb, blinkin, or none. The light stays off.",
                errors.get(1).message);
        for (Problem p : errors) assertFalse(p.stopsInit());
    }

    // ------------------------------------------------------------------------------------------------ INIT

    @Test
    public void driveAndLocalizerErrorsStopInitWithTheWholeList() {
        List<Problem> problems = check(plain(), Inventory.empty());
        try {
            HardwareValidation.requireDriveReady(problems);
            fail("expected the drive and localizer errors to stop INIT");
        } catch (IllegalStateException e) {
            String m = e.getMessage();
            assertTrue(m, m.startsWith("5 hardware problems stop INIT:\n"));
            for (String expected : missingDriveMotors()) assertTrue(m, m.contains(expected));
            assertTrue(m, m.contains("no goBILDA Pinpoint named \"pinpoint\""));
        }
    }

    @Test
    public void checkNeverThrowsOnNullsAndUnknownIds() {
        HardwareSelection.Inputs in = new HardwareSelection.Inputs();
        in.drivetrain = null;
        in.driveMotor = null;
        in.odometry = null;
        in.pod = null;
        in.visionBackend = null;
        in.leds = null;
        in.liftMotor = null;
        in.liftEnabled = true;
        List<Problem> problems = HardwareValidation.check(HardwareSelection.resolve(in, null), null);
        assertFalse(HardwareValidation.at(problems, Level.ERROR).isEmpty());
    }
}
