// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.TemplateAssets;
import org.firstinspires.ftc.teamcode.hardware.HardwareValidation.Level;
import org.junit.Assume;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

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
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

/**
 * The override rule: a non-zero ticks field wins and says typed, 0 resolves to derived, ticks more than 5%
 * apart print both, kV seeds are information with no threshold, a measured project value beats the datasheet value
 * and an estimated one does not, and the Pinpoint rule (the SDK enum only while the field is 0 and the pod is a
 * goBILDA id; otherwise the field in mm, so a measured 19.95 reaches the Pinpoint).
 */
public class OverrideRuleTest {
    /** Typed fields a test sets; 0 means "derive". */
    static final class Fields implements Resolved.Typed {
        double drive;
        double pinpoint;
        double deadWheel;
        double lift;
        double arm;
        double turret;
        double flywheel;

        @Override
        public double driveTicksPerRev() {
            return drive;
        }

        @Override
        public double pinpointPodTicksPerMm() {
            return pinpoint;
        }

        @Override
        public double deadWheelTicksPerIn() {
            return deadWheel;
        }

        @Override
        public double liftTicksPerIn() {
            return lift;
        }

        @Override
        public double armTicksPerDeg() {
            return arm;
        }

        @Override
        public double turretTicksPerDeg() {
            return turret;
        }

        @Override
        public double flywheelTicksPerRev() {
            return flywheel;
        }
    }

    /** Records which Pinpoint call was made. */
    static final class RecordingSink implements Resolved.PinpointSink {
        GoBildaPinpointDriver.GoBildaOdometryPods pods;
        double ticksPerUnit = Double.NaN;
        DistanceUnit unit;
        int calls;

        @Override
        public void setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods pods) {
            this.pods = pods;
            calls++;
        }

        @Override
        public void setEncoderResolution(double ticksPerUnit, DistanceUnit unit) {
            this.ticksPerUnit = ticksPerUnit;
            this.unit = unit;
            calls++;
        }
    }

    private static Resolved resolved(HardwareSelection.Inputs in, Fields fields) {
        Inventory inv = Inventory.empty();
        return new Resolved(Derived.of(HardwareSelection.resolve(in, inv), inv), fields);
    }

    // ------------------------------------------------------------------------------------------------ ticks fields

    @Test
    public void aNonZeroFieldWinsAndSaysTyped() {
        Fields f = new Fields();
        f.drive = 600;
        Resolved r = resolved(plain(), f);
        assertEquals(600, r.driveTicksPerRev(), 0);
        Resolved.Value v = r.values()[0];
        assertEquals("Drive.TICKS_PER_REV", v.field);
        assertSame(Resolved.Source.TYPED, v.source);
        assertEquals(537.7, v.derived, 0);
    }

    @Test
    public void zeroResolvesToDerived() {
        HardwareSelection.Inputs in = plain();
        in.liftSpoolDiameterIn = 1.496;
        Resolved r = resolved(in, new Fields());
        assertEquals(537.7, r.driveTicksPerRev(), 0);
        assertEquals(Catalog.Pod.GOBILDA_4BAR.ticksPerMm, r.pinpointPodTicksPerMm(), 0);
        assertEquals(Catalog.Pod.GOBILDA_4BAR.ticksPerMm * 25.4, r.deadWheelTicksPerIn(), 1e-9);
        assertTrue(HardwareFixtures.near(114.41, r.liftTicksPerIn(), 1e-3));
        assertTrue(HardwareFixtures.near(3.959, r.armTicksPerDeg(), 1e-3));
        assertTrue(HardwareFixtures.near(3.959, r.turretTicksPerDeg(), 1e-3));
        assertEquals(28, r.flywheelTicksPerRev(), 0);
        for (Resolved.Value v : r.values()) assertSame(v.field, Resolved.Source.DERIVED, v.source);
    }

    @Test
    public void zeroWithNothingToDeriveIsMissing() {
        HardwareSelection.Inputs in = plain();
        in.driveMotor = Catalog.CUSTOM;
        Resolved r = resolved(in, new Fields());
        assertEquals(0, r.driveTicksPerRev(), 0);
        assertSame(Resolved.Source.MISSING, r.values()[0].source);
        // The lift has no spool diameter yet, so its ticks cannot be derived either.
        assertSame(Resolved.Source.MISSING, r.values()[3].source);
    }

    @Test
    public void aFieldIsReadAgainOnEachUse() {
        Fields f = new Fields();
        Resolved r = resolved(plain(), f);
        assertEquals(537.7, r.driveTicksPerRev(), 0);
        f.drive = 384.5; // tuned live
        assertEquals(384.5, r.driveTicksPerRev(), 0);
        f.drive = 0;
        assertEquals(537.7, r.driveTicksPerRev(), 0);
    }

    /**
     * The shipped robot resolves to today's numbers: the drive and odometry
     * ticks fields ship as 0 and derive from the example selections, gobilda-5203-312 and gobilda-4bar; the four
     * mechanism fields still ship typed and resolve to themselves. The Pinpoint now takes the
     * SDK's own 4-bar setting, the same float the field sent in mm before.
     */
    @Test
    public void theShippedRobotResolvesToTodaysNumbers() {
        Assume.assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        assertEquals("Drive.TICKS_PER_REV ships as 0 (derive)", 0, RobotConstants.Drive.TICKS_PER_REV, 0);
        assertEquals("PINPOINT_POD_TICKS_PER_MM ships as 0 (derive)", 0,
                RobotConstants.Localizer.PINPOINT_POD_TICKS_PER_MM, 0);
        assertEquals("DEAD_WHEEL_TICKS_PER_IN ships as 0 (derive)", 0,
                RobotConstants.Localizer.DEAD_WHEEL_TICKS_PER_IN, 0);
        assertEquals("gobilda-4bar", RobotConstants.Setup.ODOMETRY_POD);

        Inventory inv = Inventory.empty();
        for (Resolved r : new Resolved[]{
                Resolved.fromConstants(Derived.of(HardwareSelection.resolve(shipped(), inv), inv)),
                Resolved.fromConstants()}) {
            assertEquals("Drive.TICKS_PER_REV: today's 537.7, from gobilda-5203-312", 537.7, r.driveTicksPerRev(), 0);
            assertEquals("PINPOINT_POD_TICKS_PER_MM: today's 19.89436789, the SDK's 4-bar float", 19.89436789f,
                    (float) r.pinpointPodTicksPerMm(), 0f);
            assertTrue("DEAD_WHEEL_TICKS_PER_IN: 505.317 from gobilda-4bar, today's 505.3 rounded: "
                    + r.deadWheelTicksPerIn(), HardwareFixtures.near(505.3, r.deadWheelTicksPerIn(), 1e-3));
            assertTrue("DEAD_WHEEL_TICKS_PER_IN equals Drive Tuning's 4-bar preset 505.316944406: "
                    + r.deadWheelTicksPerIn(), HardwareFixtures.near(505.316944406, r.deadWheelTicksPerIn(), 1e-6));
            assertEquals("Lift.TICKS_PER_IN stays typed", 114.4, r.liftTicksPerIn(), 0);
            assertEquals("Arm.TICKS_PER_DEG stays typed", 3.96, r.armTicksPerDeg(), 0);
            assertEquals("Turret.TICKS_PER_DEG stays typed", 3.0, r.turretTicksPerDeg(), 0);
            assertEquals("Flywheel.TICKS_PER_REV stays typed", 28.0, r.flywheelTicksPerRev(), 0);
            Resolved.Value[] v = r.values();
            for (int i = 0; i < v.length; i++) {
                assertSame(v[i].field, i < 3 ? Resolved.Source.DERIVED : Resolved.Source.TYPED, v[i].source);
            }

            RecordingSink sink = new RecordingSink();
            r.applyPinpoint(sink);
            assertSame(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD, sink.pods);
            assertEquals("one call, the SDK enum only", 1, sink.calls);
        }
    }

    /** A typed field still wins over the selection, read live, and the Pinpoint receives it in mm. */
    @Test
    public void aTypedFieldWinsOverTheShippedSelection() {
        double drive = RobotConstants.Drive.TICKS_PER_REV;
        double pinpoint = RobotConstants.Localizer.PINPOINT_POD_TICKS_PER_MM;
        double deadWheel = RobotConstants.Localizer.DEAD_WHEEL_TICKS_PER_IN;
        try {
            Resolved r = Resolved.fromConstants();
            RobotConstants.Drive.TICKS_PER_REV = 384.5;
            RobotConstants.Localizer.PINPOINT_POD_TICKS_PER_MM = 19.95;
            RobotConstants.Localizer.DEAD_WHEEL_TICKS_PER_IN = 500;
            assertEquals("read live", 384.5, r.driveTicksPerRev(), 0);
            assertEquals(19.95, r.pinpointPodTicksPerMm(), 0);
            assertEquals(500, r.deadWheelTicksPerIn(), 0);
            RecordingSink sink = new RecordingSink();
            r.applyPinpoint(sink);
            assertNull(sink.pods);
            assertEquals(19.95, sink.ticksPerUnit, 0);
            assertSame(DistanceUnit.MM, sink.unit);
        } finally {
            RobotConstants.Drive.TICKS_PER_REV = drive;
            RobotConstants.Localizer.PINPOINT_POD_TICKS_PER_MM = pinpoint;
            RobotConstants.Localizer.DEAD_WHEEL_TICKS_PER_IN = deadWheel;
        }
    }

    @Test
    public void ticksMoreThanFivePercentApartPrintBoth() {
        HardwareSelection.Inputs in = plain();
        in.deadWheelTicksPerIn = 400;
        in.odometry = "deadWheels3";
        Inventory inv = driveMotors(GOBILDA).motor(PAR_LEFT, null).motor(PAR_RIGHT, null).motor(PERP, null)
                .build();
        List<String> warnings = messages(check(in, inv), Level.WARNING);
        assertEquals(1, warnings.size());
        assertEquals("Localizer.DEAD_WHEEL_TICKS_PER_IN 400 typed; derived 505.3 from gobilda-4bar.", warnings.get(0));
    }

    @Test
    public void aKvSeedIsInformationWithNoThreshold() {
        HardwareSelection.Inputs in = plain();
        in.armEnabled = true;
        in.armTicksPerDeg = 3.96;
        Inventory inv = driveMotors(GOBILDA).pinpoint(PINPOINT).build();
        for (double kv : new double[]{0, 0.0171, 0.02, 5}) {
            in.armKv = kv;
            List<HardwareValidation.Problem> problems = check(in, inv);
            assertEquals(String.valueOf(kv), new ArrayList<String>(), messages(problems, Level.WARNING));
            List<String> info = messages(problems, Level.INFO);
            assertEquals(1, info.size());
            assertTrue(info.get(0), info.get(0).contains("datasheet seed 0.01709 from gobilda-5203-117"));
        }
    }

    // ------------------------------------------------------------------------------------------------ project values

    @Test
    public void aMeasuredProjectValueBeatsTheDatasheetAndAnEstimatedOneDoesNot() {
        Resolved r = resolved(plain(), new Fields());
        double derived = r.derived().maxWheelSpeedIn();
        Resolved.Value measured = r.maxWheelSpeedIn(58.2, "measured");
        assertEquals(58.2, measured.value, 0);
        assertSame(Resolved.Source.MEASURED, measured.source);
        Resolved.Value typed = r.maxWheelSpeedIn(60, "typed");
        assertEquals(60, typed.value, 0);
        assertSame(Resolved.Source.TYPED, typed.source);
        for (String loses : new String[]{"estimated", "datasheet", null}) {
            Resolved.Value v = r.maxWheelSpeedIn(70, loses);
            assertEquals(String.valueOf(loses), derived, v.value, 0);
            assertSame(Resolved.Source.DERIVED, v.source);
        }
        HardwareSelection.Inputs custom = plain();
        custom.driveMotor = Catalog.CUSTOM;
        Resolved.Value fallback = resolved(custom, new Fields()).maxWheelSpeedIn(66.88, "estimated");
        assertEquals(66.88, fallback.value, 0);
        assertSame(Resolved.Source.FALLBACK, fallback.source);
    }

    // ------------------------------------------------------------------------------------------------ Pinpoint rule

    @Test
    public void aFourBarPodWithTheFieldAtZeroGetsTheSdkEnum() {
        RecordingSink sink = new RecordingSink();
        resolved(plain(), new Fields()).applyPinpoint(sink);
        assertSame(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD, sink.pods);
        assertEquals(1, sink.calls);
    }

    @Test
    public void aSwingarmPodWithTheFieldAtZeroGetsTheSdkEnum() {
        HardwareSelection.Inputs in = plain();
        in.pod = "gobilda-swingarm";
        RecordingSink sink = new RecordingSink();
        resolved(in, new Fields()).applyPinpoint(sink);
        assertSame(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD, sink.pods);
    }

    /** Drive Tuning's PUSH_FORWARD measured 19.95 on a 4-bar pod: the Pinpoint receives 19.95, not the enum. */
    @Test
    public void aFourBarPodWithAMeasured1995Sends1995InMm() {
        Fields f = new Fields();
        f.pinpoint = 19.95;
        Resolved r = resolved(plain(), f);
        RecordingSink sink = new RecordingSink();
        r.applyPinpoint(sink);
        assertNull(sink.pods);
        assertEquals(19.95, sink.ticksPerUnit, 0);
        assertSame(DistanceUnit.MM, sink.unit);
        assertEquals(1, sink.calls);
        assertSame(Resolved.Source.TYPED, r.pinpoint().source);
    }

    @Test
    public void aCustomPodSendsTheFieldInMm() {
        HardwareSelection.Inputs in = plain();
        in.pod = Catalog.CUSTOM;
        Fields f = new Fields();
        f.pinpoint = 13.0;
        RecordingSink sink = new RecordingSink();
        resolved(in, f).applyPinpoint(sink);
        assertNull(sink.pods);
        assertEquals(13.0, sink.ticksPerUnit, 0);
        assertSame(DistanceUnit.MM, sink.unit);

        f.pinpoint = 0;
        try {
            resolved(in, f).applyPinpoint(new RecordingSink());
            fail("a custom pod with the field at 0 has no resolution");
        } catch (IllegalStateException e) {
            assertTrue(e.getMessage().contains("PINPOINT_POD_TICKS_PER_MM"));
        }
    }
}
