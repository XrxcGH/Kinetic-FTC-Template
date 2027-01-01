// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.motors.GoBILDA5201Series;
import com.qualcomm.hardware.motors.NeveRest20Gearmotor;
import com.qualcomm.hardware.motors.RevRobotics20HdHexMotor;
import com.qualcomm.hardware.motors.RevRobotics40HdHexMotor;
import com.qualcomm.hardware.motors.RevRoboticsUltraPlanetaryHdHexMotor;
import com.qualcomm.robotcore.hardware.configuration.UnspecifiedMotor;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.TemplateAssets;
import org.firstinspires.ftc.teamcode.subsystems.localization.Localizers;
import org.firstinspires.ftc.teamcode.hardware.HardwareValidation.Level;
import org.firstinspires.ftc.teamcode.hardware.HardwareValidation.Part;
import org.firstinspires.ftc.teamcode.hardware.HardwareValidation.Problem;
import org.junit.Assume;
import org.junit.Test;

import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.BACK_LEFT;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.BACK_RIGHT;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.FRONT_LEFT;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.FRONT_RIGHT;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.IMU;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.OTOS;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.PAR_LEFT;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.PAR_RIGHT;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.PERP;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.PINPOINT;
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
 * pass with the default configuration names, and one case per validation row.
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
        return Arrays.asList(missingMotor("mecanum", FRONT_LEFT, "FRONT_LEFT"),
                missingMotor("mecanum", FRONT_RIGHT, "FRONT_RIGHT"),
                missingMotor("mecanum", BACK_LEFT, "BACK_LEFT"),
                missingMotor("mecanum", BACK_RIGHT, "BACK_RIGHT"));
    }

    // ------------------------------------------------------------------------------------------------ phases

    /**
     * The shipped constants on an empty configuration report the four drive
     * motors and the Pinpoint, and nothing else.
     */
    @Test
    public void shippedConstantsOnAnEmptyConfigurationBeforeFbT4() {
        Assume.assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        List<String> expected = new java.util.ArrayList<String>(missingDriveMotors());
        expected.add("Odometry (pinpoint): no goBILDA Pinpoint named \"" + PINPOINT
                + "\". Configured odometry devices: none. "
                + "Configure it, or set Localizer.TYPE to the odometry the robot has (\"driveEncoders\" when it has no "
                + "odometry sensor).");
        assertEquals(expected, messages(check(shipped(), Inventory.empty()), Level.ERROR));
    }

    /** Localizer.TYPE auto falls through to driveEncoders: the drive motors and the hub IMU. */
    @Test
    public void shippedConstantsOnAnEmptyConfigurationAfterFbT4() {
        Assume.assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        HardwareSelection.Inputs in = shipped();
        in.odometry = HardwareSelection.AUTO;
        List<String> expected = new java.util.ArrayList<String>(missingDriveMotors());
        expected.add("Odometry driveEncoders needs a heading, and no IMU named \"" + IMU
                + "\" is configured. Configure the hub "
                + "IMU as \"" + IMU + "\", or use a localizer with its own heading (pinpoint, otos, or deadWheels3).");
        assertEquals(expected, messages(check(in, Inventory.empty()), Level.ERROR));
    }

    @Test
    public void theDefaultConfigurationNamesPass() {
        Assume.assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        Inventory inv = driveMotors(GOBILDA).pinpoint(PINPOINT).imu(IMU).build();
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
        List<String> errors = messages(check(in, driveMotors(GOBILDA).pinpoint(PINPOINT).build()), Level.ERROR);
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
        Inventory inv = driveMotors(GOBILDA).pinpoint(PINPOINT).build();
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
        Inventory inv = Inventory.builder().motors(GOBILDA, FRONT_LEFT, FRONT_RIGHT).pinpoint(PINPOINT).build();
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
        Inventory inv = Inventory.builder().motors(GOBILDA, FRONT_LEFT, FRONT_RIGHT, BACK_LEFT)
                .pinpoint(PINPOINT).build();
        assertEquals(Collections.singletonList("Drive (tank): " + BACK_LEFT + " is configured but " + BACK_RIGHT
                + " is not. Configure "
                + "both or neither."), messages(check(in, inv), Level.ERROR));
    }

    @Test
    public void xdriveWarnsTeleOpOnly() {
        HardwareSelection.Inputs in = plain();
        in.drivetrain = "xdrive";
        Inventory inv = driveMotors(GOBILDA).pinpoint(PINPOINT).imu(IMU).build();
        List<String> teleOpOnly = Collections.singletonList("xdrive: TeleOp only until Kinetic's X-drive follower "
                + "kinematics ship; autos plan as mecanum.");
        assertEquals(teleOpOnly, messages(check(in, inv), Level.WARNING));
        // MecanumDrive measures an X-drive with its own radius and wheel angle, so driveEncoders adds nothing
        in.odometry = "driveEncoders";
        assertEquals(teleOpOnly, messages(check(in, inv), Level.WARNING));
    }

    // ------------------------------------------------------------------------------------------------ sdk

    private static String sdkError(Inventory.MotorType type) {
        HardwareSelection.Inputs in = plain();
        in.driveMotor = Catalog.SDK;
        List<String> errors = messages(check(in, driveMotors(type).pinpoint(PINPOINT).build()), Level.ERROR);
        assertEquals(errors.toString(), 1, errors.size());
        return errors.get(0);
    }

    @Test
    public void sdkIsRefusedOnTypesTheSdkCannotGive() {
        String series = sdkError(GOBILDA);
        assertEquals("Setup.DRIVE_MOTOR = sdk, but " + FRONT_LEFT
                + " is configured as \"GoBILDA 5202/3/4 series\", one SDK "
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
        List<Problem> problems = check(in, driveMotors(REV_20).pinpoint(PINPOINT).build());
        assertEquals(Collections.<String>emptyList(), messages(problems, Level.ERROR));
        assertEquals(Collections.<String>emptyList(), messages(problems, Level.WARNING));
    }

    @Test
    public void sdkWithMotorsOfDifferentTypesIsAnError() {
        HardwareSelection.Inputs in = plain();
        in.driveMotor = Catalog.SDK;
        Inventory inv = Inventory.builder().motors(REV_20, FRONT_LEFT, FRONT_RIGHT, BACK_RIGHT)
                .motor(BACK_LEFT, REV_40).pinpoint(PINPOINT).build();
        assertEquals(Collections.singletonList("Setup.DRIVE_MOTOR = sdk: " + FRONT_LEFT
                + " is RevRobotics20HDHexMotor but "
                + BACK_LEFT + " is RevRobotics40HDHexMotor."), messages(check(in, inv), Level.ERROR));
    }

    @Test
    public void sdkOnTheNeveRest20TypeAddsTheOrbitalNote() {
        HardwareSelection.Inputs in = plain();
        in.driveMotor = Catalog.SDK;
        Inventory inv = driveMotors(Inventory.MotorType.ofSdkClass(NeveRest20Gearmotor.class)).pinpoint(PINPOINT)
                .build();
        List<Problem> problems = check(in, inv);
        assertEquals(Collections.<String>emptyList(), messages(problems, Level.ERROR));
        assertEquals(Collections.singletonList(FRONT_LEFT
                + " is configured as \"NeveRest 20 Gearmotor\": using the SDK's "
                        + "560 ticks and 315 rpm, which are AndyMark am-3102's. An Orbital 20 has no SDK type; if that is "
                        + "the motor, set custom and type its counts."),
                messages(problems, Level.INFO));
    }

    // ------------------------------------------------------------------------------------------------ catalog and SDK

    @Test
    public void aConfiguredExactTypeThatIsNotTheSelectedMotorWarns() {
        HardwareSelection.Inputs in = plain();
        assertEquals(Collections.singletonList(FRONT_LEFT + " is configured as RevRobotics40HDHexMotor, but "
                        + "Setup.DRIVE_MOTOR is gobilda-5203-312."),
                messages(check(in, driveMotors(REV_40).pinpoint(PINPOINT).build()), Level.WARNING));
    }

    @Test
    public void ultraPlanetaryPrintsTheCatalogAndTheSdkValues() {
        HardwareSelection.Inputs in = plain();
        in.driveMotor = "rev-hd-hex-up-20";
        assertEquals(Collections.singletonList("rev-hd-hex-up-20: catalog 529.2 ticks/rev, 317 rpm; the SDK's "
                        + "RevRoboticsUltraplanetaryHDHexMotor type says 560, 300. Using the catalog; Drive Tuning "
                        + "measures the truth."),
                messages(check(in, driveMotors(ULTRA).pinpoint(PINPOINT).build()), Level.INFO));
    }

    @Test
    public void theGoBildaSeriesTypeIsNeverComparedWithTheCatalog() {
        List<Problem> problems = check(plain(), driveMotors(GOBILDA).pinpoint(PINPOINT).build());
        assertEquals(Collections.<String>emptyList(), messages(problems, Level.WARNING));
        assertEquals(Collections.<String>emptyList(), messages(problems, Level.INFO));
    }

    // ------------------------------------------------------------------------------------------------ odometry

    @Test
    public void aMissingPinpointNamesTheConfiguredOtos() {
        HardwareSelection.Inputs in = plain();
        assertEquals(Collections.singletonList("Odometry (pinpoint): no goBILDA Pinpoint named \"" + PINPOINT + "\". "
                        + "Configured odometry devices: " + OTOS + ". Set Localizer.TYPE = \"otos\"."),
                messages(check(in, driveMotors(GOBILDA).otos(OTOS).build()), Level.ERROR));
    }

    @Test
    public void aPinpointUnderAnotherNameGetsTheRenameFix() {
        assertEquals(Collections.singletonList("Found a goBILDA Pinpoint named \"" + PINPOINT + "2\". Rename it to \""
                + PINPOINT + "\" in "
                        + "the configuration, or change RobotConstants.Hardware.PINPOINT."),
                messages(check(plain(), driveMotors(GOBILDA).pinpoint(PINPOINT + "2").build()), Level.ERROR));
    }

    @Test
    public void deadWheelsNeedTheirEncoderPorts() {
        HardwareFixtures.assumeDeadWheelsHaveTheirOwnPorts();
        HardwareSelection.Inputs in = plain();
        in.odometry = "deadWheels3";
        List<String> errors = messages(check(in, driveMotors(GOBILDA).motor(PAR_LEFT, null).build()), Level.ERROR);
        assertEquals(2, errors.size());
        assertTrue(errors.get(0).startsWith("Odometry (deadWheels3): no encoder port named \"" + PAR_RIGHT + "\"."));
        assertTrue(errors.get(1).startsWith("Odometry (deadWheels3): no encoder port named \"" + PERP + "\"."));
    }

    @Test
    public void aHubImuHeadingNeedsAnImuNamedImu() {
        HardwareSelection.Inputs in = plain();
        in.odometry = "deadWheels2";
        Inventory.Builder b = driveMotors(GOBILDA).motor(PAR_LEFT, null).motor(PERP, null);
        assertEquals(Collections.singletonList("Odometry deadWheels2 needs a heading, and no IMU named \"" + IMU
                + "\" is "
                        + "configured. Configure the hub IMU as \"" + IMU + "\", or use a localizer with its own heading "
                        + "(pinpoint, otos, or deadWheels3)."),
                messages(check(in, b.build()), Level.ERROR));
        assertEquals(Collections.singletonList("Found an IMU named \"imu2\". Rename it to \"" + IMU + "\" in the "
                        + "configuration, or change RobotConstants.Hardware.IMU."),
                messages(check(in, b.imu("imu2").build()), Level.ERROR));
    }

    @Test
    public void driveEncodersNeedTheWheelsSize() {
        HardwareSelection.Inputs in = plain();
        in.odometry = "driveEncoders";
        Inventory inv = driveMotors(GOBILDA).imu(IMU).build();
        assertEquals(Collections.<String>emptyList(), messages(check(in, inv), Level.ERROR));
        assertEquals(Collections.<String>emptyList(), messages(check(in, inv), Level.INFO));
        in.wheelDiameterIn = 0;
        in.driveGearRatio = -1;
        assertEquals(Arrays.asList("Odometry (driveEncoders): Drive.WHEEL_DIAMETER_IN is 0. Measure a drive wheel and "
                        + "type its diameter in inches.",
                "Odometry (driveEncoders): Drive.GEAR_RATIO is -1. Type the motor turns per wheel turn (1 for a wheel "
                        + "on the motor)."), messages(check(in, inv), Level.ERROR));
    }

    /** Drive encoders are the least exact choice, so they are never taken over a configured sensor without a line. */
    @Test
    public void driveEncodersNameABetterSensorThatIsConfigured() {
        HardwareFixtures.assumeDeadWheelsHaveTheirOwnPorts();
        HardwareSelection.Inputs in = plain();
        in.odometry = HardwareSelection.AUTO;
        assertEquals(Collections.singletonList("Localizer.TYPE = auto found only part of a dead-wheel set ("
                + PAR_LEFT + ", "
                        + PAR_RIGHT + "), so it uses the drive encoders, which drift more. Configure " + PAR_LEFT
                        + ", " + PAR_RIGHT + ", and "
                        + PERP + ", or " + PAR_LEFT + ", " + PERP + ", and the hub IMU."),
                messages(check(in, driveMotors(GOBILDA).motor(PAR_LEFT, null).motor(PAR_RIGHT, null).imu(IMU)
                        .build()), Level.WARNING));
        assertEquals("nothing to name", Collections.<String>emptyList(),
                messages(check(in, driveMotors(GOBILDA).imu(IMU).build()), Level.WARNING));
        in.odometry = "driveEncoders";
        assertEquals(Collections.singletonList("Localizer.TYPE is driveEncoders, but the configuration has "
                + PINPOINT + ", "
                        + "which drifts less. Set Localizer.TYPE to use it."),
                messages(check(in, driveMotors(GOBILDA).pinpoint(PINPOINT).imu(IMU).build()), Level.INFO));
    }

    @Test
    public void parallelImuFacingsAreAnError() {
        HardwareSelection.Inputs in = plain();
        in.odometry = "driveEncoders";
        in.imuLogoFacing = RobotConstants.HubFacing.UP;
        in.imuUsbFacing = RobotConstants.HubFacing.DOWN;
        assertEquals(Collections.singletonList("RobotConstants.Localizer.IMU_LOGO_FACING (UP) and IMU_USB_FACING "
                        + "(DOWN) must be at right angles to each other."),
                messages(check(in, driveMotors(GOBILDA).imu(IMU).build()), Level.ERROR));
        // A localizer with its own heading does not read the facings.
        in.odometry = "pinpoint";
        assertEquals(Collections.<String>emptyList(),
                messages(check(in, driveMotors(GOBILDA).pinpoint(PINPOINT).build()), Level.ERROR));
    }

    // ------------------------------------------------------------------------------------------------ custom, ticks

    @Test
    public void customNeedsItsTicksField() {
        HardwareSelection.Inputs in = plain();
        in.driveMotor = Catalog.CUSTOM;
        Inventory inv = driveMotors(GOBILDA).pinpoint(PINPOINT).build();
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
        Inventory inv = driveMotors(GOBILDA).pinpoint(PINPOINT).build();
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
        List<Problem> problems = check(in, driveMotors(GOBILDA).pinpoint(PINPOINT).build());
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
        List<Problem> problems = check(in, driveMotors(GOBILDA).pinpoint(PINPOINT).build());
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
                messages(check(in, driveMotors(GOBILDA).pinpoint(PINPOINT).build()), Level.WARNING));
        in.flywheelMaxRpm = 5000;
        assertEquals(Collections.<String>emptyList(),
                messages(check(in, driveMotors(GOBILDA).pinpoint(PINPOINT).build()), Level.WARNING));
    }

    /**
     * The shipped cruise (25 in/s) stays, and INIT warns that it is above what the power cap allows:
     * the derived free speed (312 rpm on the 1.496 in example spool, 24.44 in/s) x MAX_POWER 0.8 = 19.55 in/s.
     */
    @Test
    public void aLiftCruiseAboveTheReachableSpeedWarns() {
        HardwareSelection.Inputs in = plain();
        in.liftEnabled = true;
        in.liftSpoolDiameterIn = 1.496;
        in.liftMaxVelocity = 25.0; // the shipped Lift.MAX_VELOCITY
        in.liftMaxPower = 0.8; // the shipped Lift.MAX_POWER
        Inventory inv = driveMotors(GOBILDA).pinpoint(PINPOINT).build();
        double reachable = Derived.of(HardwareSelection.resolve(in, inv), inv).liftFreeSpeedInPerS() * in.liftMaxPower;
        assertEquals(19.55, reachable, 0.01);
        List<Problem> problems = check(in, inv);
        assertEquals(Collections.singletonList("Mechanisms.Lift.MAX_VELOCITY 25 in/s is above the reachable 19.55 in/s "
                + "(free speed 24.44 in/s x Mechanisms.Lift.MAX_POWER 0.8, from gobilda-5203-312, spool 1.496 in); "
                + "the profile cannot be followed. Run Mechanism Tuning's Tune step for a suggested limit."),
                messages(problems, Level.WARNING));
        assertEquals("a warning, never an error", Collections.<String>emptyList(), messages(problems, Level.ERROR));
        HardwareValidation.requireDriveReady(problems); // does not throw

        in.liftMaxVelocity = 19; // inside the reachable speed
        assertEquals(Collections.<String>emptyList(), messages(check(in, inv), Level.WARNING));
        in.liftMaxVelocity = 25;
        in.liftMaxPower = 1; // 24.44 in/s reachable: still too fast
        assertEquals(1, messages(check(in, inv), Level.WARNING).size());
        in.liftSpoolDiameterIn = 0; // no derived free speed: no warning, and nothing guessed
        in.liftTicksPerIn = 114.4;
        assertEquals(Collections.<String>emptyList(), messages(check(in, inv), Level.WARNING));
    }

    // ------------------------------------------------------------------------------------------------ vision, leds

    @Test
    public void anUnknownVisionOrLightIdTurnsOnlyThatPartOff() {
        HardwareSelection.Inputs in = plain();
        in.visionBackend = "photon";
        Inventory inv = driveMotors(GOBILDA).pinpoint(PINPOINT).build();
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
            assertTrue(m, m.contains("no goBILDA Pinpoint named \"" + PINPOINT + "\""));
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

    // ------------------------------------------------------------------------------------------------ names

    private static final List<String> MECHANISM_MOTORS = Arrays.asList("LIFT_LEFT", "LIFT_RIGHT", "ARM", "FLYWHEEL",
            "FLYWHEEL_FOLLOWER", "TURRET", "INTAKE");
    private static final List<String> COUNTED_MOTORS = Arrays.asList("LIFT_LEFT", "ARM", "FLYWHEEL", "TURRET");

    /** The name problems when these constants hold another constant's name, on the shipped constants. */
    private static List<Problem> nameProblems(HardwareSelection.Inputs in, String... constantAndName) {
        Map<String, String> names = new HashMap<String, String>();
        for (Field f : RobotConstants.Hardware.class.getFields()) {
            try {
                names.put(f.getName(), (String) f.get(null));
            } catch (IllegalAccessException e) {
                throw new AssertionError(e);
            }
        }
        for (int i = 0; i < constantAndName.length; i += 2) names.put(constantAndName[i], constantAndName[i + 1]);
        List<Problem> out = new ArrayList<Problem>();
        HardwareSelection selection = HardwareSelection.resolve(in, Inventory.empty());
        for (Problem p : HardwareValidation.check(selection, Inventory.empty(), names)) {
            if (p.message.startsWith("RobotConstants.Hardware.")) out.add(p);
        }
        return out;
    }

    @Test
    public void twoDevicesWithOneNameStopInitAndNameBothConstants() {
        assertTrue(nameProblems(shipped()).isEmpty());
        List<Problem> p = nameProblems(shipped(), "FRONT_RIGHT", FRONT_LEFT); // front: a tank drive may have no back motors
        assertEquals(1, p.size());
        assertTrue(p.get(0).stopsInit());
        assertEquals("RobotConstants.Hardware.FRONT_LEFT and RobotConstants.Hardware.FRONT_RIGHT are both \""
                + FRONT_LEFT + "\". Each device needs its own name, in RobotConstants and in the Driver Station "
                + "configuration.", p.get(0).message);
    }

    @Test
    public void namesOfDevicesThatTheRobotDoesNotUseDoNotCount() {
        HardwareSelection.Inputs in = shipped();
        in.odometry = Localizers.PINPOINT;
        // the switch of a disabled mechanism, the other odometry sensor, and no camera
        in.liftEnabled = false;
        in.visionEnabled = false;
        assertTrue(nameProblems(in, "LIFT_LIMIT", FRONT_LEFT, "OTOS", PINPOINT, "PAR_LEFT", PERP,
                "LIMELIGHT", FRONT_LEFT).isEmpty());
    }

    /** The drive would move that motor, or the dead wheel would sit on its port, although the mechanism is off. */
    @Test
    public void theMotorsOfMechanismsThatAreOffCountToo() {
        ExampleConstants constants = new ExampleConstants().install();
        try {
            Map<String, String> names = HardwareValidation.hardwareNames();
            HardwareSelection.Inputs in = plain();
            in.odometry = Localizers.DEAD_WHEELS_3;
            for (int run = 0; run < 2; run++) {
                for (String motor : MECHANISM_MOTORS) {
                    assertStops(nameProblems(in, "FRONT_LEFT", names.get(motor), "PAR_LEFT", "podA", "PAR_RIGHT", "podB",
                            "PERP", "podC"), "FRONT_LEFT", motor);
                }
                for (String motor : COUNTED_MOTORS) {
                    assertStops(nameProblems(in, "PERP", names.get(motor), "PAR_LEFT", "podA", "PAR_RIGHT", "podB"),
                            "PERP", motor);
                }
                // then with the lift and the flywheel on, but without their second motors, and with a servo intake
                in.liftEnabled = true;
                in.flywheelEnabled = true;
                RobotConstants.Mechanisms.Lift.HAS_RIGHT_MOTOR = false;
                RobotConstants.Mechanisms.Flywheel.HAS_FOLLOWER = false;
                RobotConstants.Mechanisms.Intake.ENABLED = true;
                RobotConstants.Mechanisms.Intake.USE_SERVOS = true;
            }
        } finally {
            constants.restore();
        }
    }

    /** Only a drive motor or a dead wheel would move or read the motor of a mechanism that is off. */
    @Test
    public void aMechanismMayHaveTheNameOfOneThatIsOff() {
        HardwareSelection.Inputs in = plain();
        in.liftEnabled = true;
        in.armEnabled = false;
        assertTrue(nameProblems(in, "LIFT_LEFT", "m", "ARM", "m").isEmpty());
    }

    /** The SDK finds a device also with spaces around the name, so such names are the same device. */
    @Test
    public void spacesAroundANameDoNotHideAClash() {
        assertStops(nameProblems(shipped(), "FRONT_RIGHT", " " + FRONT_LEFT + " "), "FRONT_LEFT", "FRONT_RIGHT");
    }

    @Test
    public void onlyATankIsToldToLeaveItsBackMotorsOut() {
        HardwareSelection.Inputs in = plain();
        in.drivetrain = "mecanum";
        List<Problem> p = nameProblems(in, "BACK_LEFT", FRONT_LEFT);
        assertStops(p, "FRONT_LEFT", "BACK_LEFT");
        assertFalse(p.get(0).message, p.get(0).message.contains("tank"));
        in.drivetrain = "tank";
        assertTrue("no back motor is configured", nameProblems(in, "BACK_LEFT", FRONT_LEFT).isEmpty());

        Map<String, String> names = HardwareValidation.hardwareNames();
        names.put("BACK_LEFT", FRONT_LEFT); // the back motor is the second of the two
        Inventory inv = driveMotors(GOBILDA).pinpoint(PINPOINT).build();
        String all = HardwareValidation.check(HardwareSelection.resolve(in, inv), inv, names).toString();
        assertTrue(all, all.contains("RobotConstants.Hardware.BACK_LEFT are both"));
        assertTrue(all, all.contains("leaves them out of the configuration"));
    }

    /** The lift motor of a two-motor tank has a back name, and nothing is configured under the other back name. */
    @Test
    public void aTankWithOneBackNameConfiguredIsToldWhichDevicesShareIt() {
        HardwareSelection.Inputs in = plain();
        in.drivetrain = "tank";
        in.liftEnabled = true;
        for (String back : new String[]{"BACK_LEFT", "BACK_RIGHT"}) {
            Map<String, String> names = HardwareValidation.hardwareNames();
            names.put("LIFT_LEFT", names.get(back));
            Inventory inv = Inventory.builder().motors(GOBILDA, FRONT_LEFT, FRONT_RIGHT, names.get(back))
                    .pinpoint(PINPOINT).build();
            String all = HardwareValidation.check(HardwareSelection.resolve(in, inv), inv, names).toString();
            assertTrue(all, all.contains(back + " and RobotConstants.Hardware.LIFT_LEFT are both"));
        }
    }

    /** A two-motor tank whose lift motors have the back names: the drive would take them as its own, so INIT stops. */
    @Test
    public void aTankBackMotorThatIsAlsoALiftMotorStopsInit() {
        HardwareSelection.Inputs in = plain();
        in.drivetrain = "tank";
        in.liftEnabled = true;
        Map<String, String> names = HardwareValidation.hardwareNames();
        names.put("LIFT_LEFT", BACK_LEFT);
        Inventory inv = driveMotors(GOBILDA).pinpoint(PINPOINT).build();
        List<Problem> p = new ArrayList<Problem>();
        for (Problem x : HardwareValidation.check(HardwareSelection.resolve(in, inv), inv, names)) {
            if (x.message.contains("RobotConstants.Hardware.LIFT_LEFT are both")) p.add(x);
        }
        assertEquals(1, p.size());
        assertTrue(p.get(0).stopsInit());
        assertTrue(p.get(0).message, p.get(0).message.contains("Each device needs its own name, in"
                + " RobotConstants and in the Driver Station configuration. With only two drive motors, keep the back"
                + " names and give the mechanism's motor another name. With four, do this: Look in"));
    }

    /** A dead wheel may be plugged into the encoder port of a motor whose encoder nothing reads. */
    @Test
    public void aDeadWheelMayShareADriveMotorPortButNotALiftPort() {
        HardwareSelection.Inputs in = shipped();
        in.odometry = Localizers.DEAD_WHEELS_3;
        in.liftEnabled = true;
        assertTrue(nameProblems(in, "PAR_LEFT", FRONT_LEFT, "PAR_RIGHT", FRONT_RIGHT, "PERP", BACK_LEFT).isEmpty());
        assertEquals(1, nameProblems(in, "PERP", RobotConstants.Hardware.LIFT_LEFT).size());
        assertEquals(1, nameProblems(in, "PERP", PAR_LEFT).size());
    }

    /** Every device that a robot can use counts: with a drive motor's name, INIT stops or only its part is off. */
    @Test
    public void everyDeviceCountsInTheNameCheck() {
        ExampleConstants constants = new ExampleConstants().install();
        try {
            HardwareSelection.Inputs in = everythingOn();
            String[] stop = {"FRONT_RIGHT", "BACK_LEFT", "BACK_RIGHT", "PINPOINT", "LIFT_LEFT", "LIFT_RIGHT", "ARM",
                    "FLYWHEEL", "FLYWHEEL_FOLLOWER", "TURRET", "INTAKE"};
            for (String constant : stop) assertStops(nameProblems(in, constant, FRONT_LEFT), "FRONT_LEFT", constant);
            in.odometry = Localizers.OTOS;
            assertStops(nameProblems(in, "OTOS", FRONT_LEFT), "FRONT_LEFT", "OTOS");
            in.odometry = Localizers.DEAD_WHEELS_2;
            assertStops(nameProblems(in, "IMU", FRONT_LEFT), "FRONT_LEFT", "IMU");

            in.odometry = Localizers.PINPOINT;
            // the second motors count against the other mechanisms too: both parts are off
            assertEquals(2, nameProblems(in, "LIFT_RIGHT", RobotConstants.Hardware.ARM).size());
            assertEquals(2, nameProblems(in, "FLYWHEEL_FOLLOWER", RobotConstants.Hardware.TURRET).size());
            assertOnlyOff(in, "LIFT_LIMIT", Part.LIFT);
            assertOnlyOff(in, "ARM_LIMIT", Part.ARM);
            assertOnlyOff(in, "INTAKE_SENSOR", Part.INTAKE);
            assertOnlyOff(in, "CLAW", Part.CLAW);
            assertOnlyOff(in, "LED", Part.LEDS);
            assertOnlyOff(in, "WEBCAM", Part.VISION);
            in.visionBackend = "limelight";
            assertOnlyOff(in, "LIMELIGHT", Part.VISION);
            RobotConstants.Mechanisms.Intake.USE_SERVOS = true;
            assertOnlyOff(in, "INTAKE_SERVO_LEFT", Part.INTAKE);
            assertOnlyOff(in, "INTAKE_SERVO_RIGHT", Part.INTAKE);
        } finally {
            constants.restore();
        }
    }

    /** The wrong name can also be the drive's or the dead wheel's: the drive would then move the mechanism. */
    @Test
    public void aDriveMotorOrADeadWheelWithAMechanismMotorsNameStopsInit() {
        ExampleConstants constants = new ExampleConstants().install();
        try {
            Map<String, String> names = HardwareValidation.hardwareNames();
            HardwareSelection.Inputs in = everythingOn();
            for (String drivetrain : new String[]{"mecanum", "xdrive", "tank"}) {
                in.drivetrain = drivetrain;
                for (String drive : new String[]{"FRONT_LEFT", "FRONT_RIGHT", "BACK_LEFT", "BACK_RIGHT"}) {
                    if (drivetrain.equals("tank") && drive.startsWith("BACK_")) continue; // has its own test
                    for (String motor : MECHANISM_MOTORS) {
                        List<Problem> p = nameProblems(in, drive, names.get(motor));
                        assertStops(p, drive, motor);
                        // the student looks at the port first: each of the two constants can be the wrong one
                        assertTrue(p.get(0).message, p.get(0).message.contains("If it is the drive motor, correct " + motor
                                + ". If it is the mechanism's motor, correct " + drive + ". Turning the mechanism off "
                                + "does not help: the drive motor"));
                        assertFalse(p.get(0).message, p.get(0).message.contains("two drive motors"));
                        // the SDK ignores spaces around a name, so a space in the drive's own name changes nothing
                        assertStops(nameProblems(in, drive, names.get(motor) + " "), drive, motor);
                    }
                }
            }
            in.drivetrain = "mecanum";
            in.odometry = Localizers.DEAD_WHEELS_3;
            String[] pods = {"PAR_LEFT", "PAR_RIGHT", "PERP"};
            for (int i = 0; i < 3; i++) {
                // the other two have names of their own: the team's may be the port of one of these motors
                String[] own = {"PAR_LEFT", "podA", "PAR_RIGHT", "podB", "PERP", "podC"};
                for (String motor : MECHANISM_MOTORS) {
                    own[2 * i + 1] = names.get(motor);
                    List<Problem> p = nameProblems(in, own);
                    // nothing reads the encoders of the others, so a dead wheel may use their ports
                    if (COUNTED_MOTORS.contains(motor)) {
                        assertStops(p, pods[i], motor);
                        assertTrue(p.get(0).message, p.get(0).message.contains("If only the dead wheel is, correct " + motor
                                + ". If the mechanism's motor is, plug the dead wheel into another port and correct "
                                + pods[i] + "."));
                    } else {
                        assertTrue(pods[i] + ", " + motor, p.isEmpty());
                    }
                }
            }
        } finally {
            constants.restore();
        }
    }

    /** Every mechanism, the camera, and the light on, with every optional device. */
    private static HardwareSelection.Inputs everythingOn() {
        RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = true;
        RobotConstants.Mechanisms.Flywheel.HAS_FOLLOWER = true;
        RobotConstants.Mechanisms.Intake.ENABLED = true;
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = true;
        RobotConstants.Mechanisms.Claw.ENABLED = true;
        HardwareSelection.Inputs in = plain();
        in.odometry = Localizers.PINPOINT;
        in.liftEnabled = true;
        in.armEnabled = true;
        in.flywheelEnabled = true;
        in.turretEnabled = true;
        in.visionEnabled = true;
        in.visionBackend = "webcam";
        in.leds = "blinkin";
        return in;
    }

    private static void assertStops(List<Problem> p, String first, String second) {
        assertEquals(first + ", " + second + ": " + p, 1, p.size());
        assertTrue(p.toString(), p.get(0).stopsInit());
        assertTrue(p.toString(), p.get(0).message.startsWith("RobotConstants.Hardware." + first
                + " and RobotConstants.Hardware." + second + " are both "));
    }

    private static void assertOnlyOff(HardwareSelection.Inputs in, String constant, Part part) {
        List<Problem> p = nameProblems(in, constant, FRONT_LEFT);
        assertEquals(constant + ": " + p, 1, p.size());
        assertEquals(constant, part, p.get(0).part);
        assertTrue(constant, p.get(0).nameClash);
        assertFalse(constant, p.get(0).stopsInit());
    }

    @Test
    public void aOneServoIntakeGivesBothServoConstantsOneName() {
        boolean enabled = RobotConstants.Mechanisms.Intake.ENABLED;
        boolean servos = RobotConstants.Mechanisms.Intake.USE_SERVOS;
        RobotConstants.Mechanisms.Intake.ENABLED = true;
        RobotConstants.Mechanisms.Intake.USE_SERVOS = true;
        try {
            assertTrue(nameProblems(shipped(), "INTAKE_SERVO_RIGHT",
                    RobotConstants.Hardware.INTAKE_SERVO_LEFT).isEmpty());
        } finally {
            RobotConstants.Mechanisms.Intake.ENABLED = enabled;
            RobotConstants.Mechanisms.Intake.USE_SERVOS = servos;
        }
    }
}
