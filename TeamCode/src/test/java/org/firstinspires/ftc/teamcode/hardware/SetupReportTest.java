package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.motors.GoBILDA5201Series;
import com.qualcomm.hardware.motors.RevRobotics20HdHexMotor;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.Test;

import java.util.Arrays;
import java.util.List;

import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.GOBILDA;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.driveMotors;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.plain;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

/**
 * The INIT report's Setup section and the INIT stop: its lines for a passing
 * robot, and, through the report, more validation rows: tank but holonomic (permanent), the xdrive
 * warnings, the sdk refusals, and heading needed. A drive or localizer error stops INIT with the whole list; a warning
 * or information line is printed and INIT goes on.
 */
public class SetupReportTest {
    private static SetupReport report(HardwareSelection.Inputs in, Inventory inv, String claw) {
        return SetupReport.build(HardwareSelection.resolve(in, inv), inv, claw);
    }

    private static Inventory pinpointRobot() {
        return driveMotors(GOBILDA).pinpoint("pinpoint").imu("imu").build();
    }

    /** The message INIT stops with, or fails when INIT goes on. */
    private static String stopMessage(SetupReport r) {
        try {
            r.requireDriveReady();
        } catch (IllegalStateException e) {
            return e.getMessage();
        }
        fail("INIT should stop: " + r.lines());
        return null;
    }

    @Test
    public void aPassingRobotGetsTheSetupSection() {
        SetupReport r = report(plain(), pinpointRobot(), null);
        r.requireDriveReady();
        assertEquals(Arrays.asList(
                "Setup:",
                "  drivetrain: mecanum (project)",
                "  drive motor: gobilda-5203-312 (typed; datasheet) 537.7 ticks/rev, 312 rpm",
                "  wheel: 4.094 in (typed) 41.81 ticks/in, 66.88 in/s max",
                "  odometry: pinpoint (typed) pod gobilda-4bar 19.89 ticks/mm (SDK pod, field is 0)",
                "  heading: pinpoint (the localizer's own)",
                "  vision: off (Vision.ENABLED = false)"), r.lines());
        assertEquals(r.lines().size(), r.lineCount());
        assertEquals(SetupReport.HEADER, r.line(0));
        assertEquals(String.join("\n", r.lines()), r.text());
    }

    @Test
    public void typedFieldsAndTheProjectValueArePrinted() {
        HardwareSelection.Inputs in = plain();
        in.driveTicksPerRev = 537.7;
        in.pinpointPodTicksPerMm = 19.95;
        in.projectMaxWheelSpeedIn = 66.88;
        in.projectMaxWheelSpeedProvenance = "estimated";
        List<String> lines = report(in, pinpointRobot(), null).lines();
        assertEquals("  wheel: 4.094 in (typed) 41.81 ticks/in, 66.88 in/s max (project: 66.88 in/s, estimated)",
                lines.get(3));
        assertEquals("  odometry: pinpoint (typed) 19.95 ticks/mm (Localizer.PINPOINT_POD_TICKS_PER_MM, typed)",
                lines.get(4));
    }

    @Test
    public void aTopSpeedThatDoesNotFitTheMotorIsAWarning() {
        HardwareSelection.Inputs in = plain();
        in.projectMaxWheelSpeedIn = 66.88;
        in.projectMaxWheelSpeedProvenance = "estimated";
        assertEquals(0, HardwareFixtures.messages(report(in, pinpointRobot(), null).problems(),
                HardwareValidation.Level.WARNING).size());

        in.driveMotor = "gobilda-5203-435"; // changed by hand; the project file still has the 312 rpm speed
        SetupReport r = report(in, pinpointRobot(), null);
        r.requireDriveReady();
        String warning = HardwareFixtures.messages(r.problems(), HardwareValidation.Level.WARNING).get(0);
        assertTrue(warning, warning.startsWith("Autos would drive too fast: "));
        assertTrue(warning, warning.contains("66.88 in/s") && warning.contains("93.25 in/s"));
        assertTrue(r.text(), r.text().contains(warning));
        in.driveMotor = "gobilda-5203-312";
        in.driveGearRatio = 2;
        assertTrue(HardwareFixtures.messages(report(in, pinpointRobot(), null).problems(),
                HardwareValidation.Level.WARNING).get(0).startsWith("Autos would drive too slowly: "));

        in.projectMaxWheelSpeedProvenance = "measured"; // the team's own number
        assertEquals(0, HardwareFixtures.messages(report(in, pinpointRobot(), null).problems(),
                HardwareValidation.Level.WARNING).size());
    }

    /** The shipped mechanism numbers belong to example motors, so INIT must not compare a team's numbers with them. */
    @Test
    public void aTeamsMechanismNumbersAreNotComparedWithTheExampleMotors() {
        HardwareSelection.Inputs in = HardwareSelection.Inputs.fromConstants(null);
        in.liftEnabled = in.armEnabled = in.flywheelEnabled = in.turretEnabled = true;
        in.liftTicksPerIn = 60;
        in.armTicksPerDeg = 7;
        in.flywheelTicksPerRev = 103.8;
        in.turretTicksPerDeg = 12;
        for (HardwareValidation.Problem p : report(in, pinpointRobot(), null).problems()) {
            assertFalse(p.message, p.level != HardwareValidation.Level.ERROR && p.message.contains("Mechanisms."));
        }
        in.armTicksPerDeg = 0;
        assertTrue(HardwareFixtures.messages(report(in, pinpointRobot(), null).problems(),
                HardwareValidation.Level.ERROR).contains(
                "Mechanisms.Arm.TICKS_PER_DEG is 0: measure it and type it. Arm stays off."));
    }

    @Test
    public void aMissingProjectFileIsAWarning() {
        HardwareSelection.Inputs in = plain();
        in.projectMissing = true;
        String text = report(in, pinpointRobot(), null).text();
        assertTrue(text, text.contains("kinetic.project.json is not on the robot"));
        assertTrue(text, text.contains("the code drives as mecanum"));
        assertFalse(text, report(plain(), pinpointRobot(), null).text().contains("is not on the robot"));
    }

    @Test
    public void aTankIsNotToldToMeasureNumbersItDoesNotUse() {
        for (double kv : new double[]{0, 0.2}) {
            HardwareSelection.Inputs in = plain();
            in.drivetrain = "tank";
            in.holonomic = false;
            in.projectDriveKv = kv;
            String text = report(in, pinpointRobot(), null).text();
            assertTrue(text, text.contains("It does not use kS, kV, and kA"));
            assertFalse(text, text.contains("Drive kV is 0"));
        }
    }

    /** Without a real top speed the check for a dead odometry wheel is off, so INIT must say so. */
    @Test
    public void aMissingTopSpeedIsAWarning() {
        for (double speed : new double[]{0, 5, 21}) {
            HardwareSelection.Inputs in = plain();
            in.projectMaxWheelSpeedIn = speed;
            in.projectMaxWheelSpeedProvenance = "typed";
            SetupReport r = report(in, pinpointRobot(), null);
            r.requireDriveReady();
            String warning = HardwareFixtures.messages(r.problems(), HardwareValidation.Level.WARNING).get(0);
            assertTrue(warning, warning.contains("far too low") && warning.contains("odometry wheel"));
        }
    }

    @Test
    public void warningsAndInformationArePrintedAndInitGoesOn() {
        HardwareSelection.Inputs in = plain();
        in.projectDriveKv = 0;
        in.driveTicksPerRev = 384.5; // a 435 rpm motor's ticks, typed, with the 312 rpm motor selected
        SetupReport r = report(in, pinpointRobot(), "Claw servo \"claw\": 600-2400 us, the SDK default range.");
        r.requireDriveReady();
        List<String> lines = r.lines();
        assertTrue(lines.toString(), lines.contains("  warn: Drive.TICKS_PER_REV 384.5 typed; derived 537.7 from "
                + "gobilda-5203-312."));
        assertTrue(lines.toString(), lines.get(lines.size() - 2).startsWith("  info: Drive kV is 0"));
        assertEquals("the claw line comes last", "  info: Claw servo \"claw\": 600-2400 us, the SDK default range.",
                lines.get(lines.size() - 1));
    }

    @Test
    public void mechanismRowsWaitForTheirMotorSelectors() {
        HardwareSelection.Inputs in = plain();
        in.turretEnabled = true;
        in.turretTicksPerDeg = 3.0;
        SetupReport r = report(in, pinpointRobot(), null);
        boolean turretProblem = false;
        for (HardwareValidation.Problem p : r.problems()) {
            if (p.part == HardwareValidation.Part.TURRET) turretProblem = true;
        }
        assertTrue("validation still checks the turret", turretProblem);
        for (String line : r.lines()) assertFalse(line, line.contains("Turret"));
    }

    // ------------------------------------------------------------------------------------------------ INIT stops

    @Test
    public void initStopsWithTheWholeList() {
        SetupReport r = report(plain(), Inventory.empty(), null);
        String m = stopMessage(r);
        assertTrue(m, m.startsWith("5 hardware problems stop INIT:\n"));
        assertTrue(m, m.contains("Drive (mecanum): no motor named \"frontLeft\"."));
        assertTrue(m, m.contains("Drive (mecanum): no motor named \"backRight\"."));
        assertTrue(m, m.contains("Odometry (pinpoint): no goBILDA Pinpoint named \"pinpoint\"."));
    }

    @Test
    public void aTankProjectThatIsStillHolonomicStopsInit() {
        HardwareSelection.Inputs in = plain();
        in.drivetrain = "tank";
        in.holonomic = true;
        Inventory inv = Inventory.builder().motors(GOBILDA, "frontLeft", "frontRight").pinpoint("pinpoint").build();
        assertEquals("1 hardware problem stop INIT:\nrobot.drivetrain is tank but kinetic.project.json sets "
                        + "holonomic true. Set the drivetrain in the Auto Builder's Project settings (one setting), or "
                        + "set holonomic to false by hand.",
                stopMessage(report(in, inv, null)));
        in.holonomic = false;
        SetupReport ok = report(in, inv, null);
        ok.requireDriveReady();
        assertEquals("  drivetrain: tank (project)", ok.line(1));
    }

    @Test
    public void xdriveWarnsAndInitGoesOn() {
        HardwareSelection.Inputs in = plain();
        in.drivetrain = "xdrive";
        in.odometry = "driveEncoders";
        SetupReport r = report(in, pinpointRobot(), null);
        r.requireDriveReady();
        List<String> lines = r.lines();
        assertTrue(lines.toString(), lines.contains("  warn: xdrive: TeleOp only until Kinetic's X-drive follower "
                + "kinematics ship; autos plan as mecanum."));
        for (String l : lines) assertFalse(lines.toString(), l.startsWith("  warn: xdrive with driveEncoders:"));
        assertTrue(lines.toString(), lines.contains("  heading: hub IMU \"imu\""));
    }

    @Test
    public void sdkIsRefusedOnTypesTheSdkCannotGive() {
        HardwareSelection.Inputs in = plain();
        in.driveMotor = Catalog.SDK;
        String series = stopMessage(report(in, pinpointRobot(), null));
        assertTrue(series, series.contains("Setup.DRIVE_MOTOR = sdk, but frontLeft is configured as \"GoBILDA "
                + "5202/3/4 series\", one SDK type for every ratio."));
        Inventory.MotorType g5201 = Inventory.MotorType.ofSdkClass(GoBILDA5201Series.class);
        String unsettled = stopMessage(report(in, driveMotors(g5201).pinpoint("pinpoint").build(), null));
        assertTrue(unsettled, unsettled.contains("whose SDK values are not confirmed for one ratio."));
    }

    @Test
    public void sdkOnAnExactTypePrintsTheSdkValues() {
        HardwareSelection.Inputs in = plain();
        in.driveMotor = Catalog.SDK;
        Inventory.MotorType rev20 = Inventory.MotorType.ofSdkClass(RevRobotics20HdHexMotor.class);
        SetupReport r = report(in, driveMotors(rev20).pinpoint("pinpoint").build(), null);
        r.requireDriveReady();
        assertEquals("  drive motor: sdk (typed; sdk " + rev20.label() + ") 560 ticks/rev, 300 rpm", r.line(2));
    }

    @Test
    public void customPrintsTheTypedTicks() {
        HardwareSelection.Inputs in = plain();
        in.driveMotor = Catalog.CUSTOM;
        in.driveTicksPerRev = 450;
        SetupReport r = report(in, pinpointRobot(), null);
        r.requireDriveReady();
        assertEquals("  drive motor: custom (typed) Drive.TICKS_PER_REV 450", r.line(2));
        assertEquals("  wheel: 4.094 in (typed) 34.99 ticks/in", r.line(3));
    }

    @Test
    public void aHubImuHeadingStopsInitWithoutAnImuNamedImu() {
        HardwareSelection.Inputs in = plain();
        in.odometry = "deadWheels2";
        Inventory inv = driveMotors(GOBILDA).motor("parLeft", null).motor("perp", null).build();
        assertEquals("1 hardware problem stop INIT:\nOdometry deadWheels2 needs a heading, and no IMU named \"imu\" is "
                        + "configured. Configure the hub IMU as \"imu\", or use a localizer with its own heading "
                        + "(pinpoint, otos, or deadWheels3).",
                stopMessage(report(in, inv, null)));
    }

    @Test
    public void anUnknownVisionBackendTurnsOnlyVisionOff() {
        HardwareSelection.Inputs in = plain();
        in.visionEnabled = true;
        in.visionBackend = "huskylens";
        SetupReport r = report(in, pinpointRobot(), null);
        r.requireDriveReady();
        assertTrue(r.lines().toString(), r.lines().contains("  vision: off (Vision.BACKEND \"huskylens\" is unknown)"));
        boolean error = false;
        for (String l : r.lines()) error |= l.startsWith("  error: Vision.BACKEND is \"huskylens\"");
        assertTrue(r.lines().toString(), error);
    }

    @Test
    public void theShippedDriveMotorIsReadFromSetup() {
        String saved = RobotConstants.Setup.DRIVE_MOTOR;
        try {
            RobotConstants.Setup.DRIVE_MOTOR = "gobilda-5203-435";
            assertEquals("gobilda-5203-435", HardwareSelection.Inputs.fromConstants(null).driveMotor);
        } finally {
            RobotConstants.Setup.DRIVE_MOTOR = saved;
        }
    }
}
