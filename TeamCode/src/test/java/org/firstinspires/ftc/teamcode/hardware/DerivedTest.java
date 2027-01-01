// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.hardware;

import com.kinetic.auto.KineticMecanum;
import com.kinetic.auto.KineticProject;
import com.kinetic.auto.KineticRobotConfig;
import com.qualcomm.hardware.motors.RevRobotics20HdHexMotor;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.TemplateAssets;
import org.junit.Assume;
import org.junit.Test;

import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.GOBILDA;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.driveMotors;
import static org.firstinspires.ftc.teamcode.hardware.HardwareFixtures.plain;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

/**
 * Derived values against known numbers, at a relative tolerance of 1e-3 unless a case says otherwise:
 * shipped literals are rounded, so an absolute tolerance would fail for 505.3169 against 505.3. The pods are compared
 * as float, because the SDK holds them as float.
 */
public class DerivedTest {
    private static final double REL = 1e-3;

    private static void near(String what, double expected, double actual) {
        near(what, expected, actual, REL);
    }

    private static void near(String what, double expected, double actual, double rel) {
        assertTrue(what + ": expected " + expected + ", got " + actual, HardwareFixtures.near(expected, actual, rel));
    }

    private static Derived derive(HardwareSelection.Inputs in) {
        return derive(in, Inventory.empty());
    }

    private static Derived derive(HardwareSelection.Inputs in, Inventory inv) {
        return Derived.of(HardwareSelection.resolve(in, inv), inv);
    }

    /** The shipped constants, with the motors the shipped mechanism numbers were worked out for. */
    private static HardwareSelection.Inputs withExampleMotors() {
        HardwareSelection.Inputs in = HardwareFixtures.shipped();
        in.liftMotor = HardwareSelection.Inputs.DEFAULT_LIFT_MOTOR;
        in.armMotor = HardwareSelection.Inputs.DEFAULT_ARM_MOTOR;
        in.flywheelMotor = HardwareSelection.Inputs.DEFAULT_FLYWHEEL_MOTOR;
        in.turretMotor = HardwareSelection.Inputs.DEFAULT_TURRET_MOTOR;
        return in;
    }

    private static HardwareSelection.Inputs drive(String motor, double wheelIn) {
        HardwareSelection.Inputs in = plain();
        in.driveMotor = motor;
        in.wheelDiameterIn = wheelIn;
        return in;
    }

    // ------------------------------------------------------------------------------------------------ drive

    @Test
    public void drive312WithTyped4094In() {
        Derived d = derive(drive("gobilda-5203-312", 4.094));
        near("ticks/rev", 537.7, d.driveTicksPerRev());
        near("ticks/in", 41.81, d.driveTicksPerIn());
        near("in/tick", 0.02392, d.driveInchesPerTick());
        near("max wheel speed", 66.88, d.maxWheelSpeedIn());
        near("drive kV seed", 0.01495, d.driveKvSeed());
        assertSame(Derived.Origin.DATASHEET, d.driveMotor().origin);
    }

    /** The shipped project's estimated max wheel speed (PJ:15) is this derivation, unrounded. */
    @Test
    public void drive312MatchesTheShippedProjectSpeed() {
        Assume.assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        KineticProject p = HardwareFixtures.shippedProject();
        near("robot.maxWheelSpeedIn", p.robot.maxWheelSpeedIn,
                derive(drive("gobilda-5203-312", 4.094)).maxWheelSpeedIn(), 1e-9);
    }

    @Test
    public void drive435WithTyped4094In() {
        Derived d = derive(drive("gobilda-5203-435", 4.094));
        near("ticks/rev", 384.5, d.driveTicksPerRev());
        near("max wheel speed", 93.25, d.maxWheelSpeedIn());
    }

    @Test
    public void driveUltraPlanetary20WithTyped2953In() {
        Derived d = derive(drive("rev-hd-hex-up-20", 2.953));
        near("ticks/rev", 529.2, d.driveTicksPerRev());
        near("max wheel speed", 49.0, d.maxWheelSpeedIn(), 0.01);
    }

    @Test
    public void driveSdkOnAFakeRev20SpurReadsTheType() {
        Inventory inv = driveMotors(Inventory.MotorType.ofSdkClass(RevRobotics20HdHexMotor.class)).build();
        Derived d = derive(drive(Catalog.SDK, 4.094), inv);
        assertEquals(560, d.driveTicksPerRev(), 0);
        assertEquals(300, d.driveMotor().freeRpm, 0);
        assertEquals(KineticMecanum.NOMINAL_VOLTS, d.driveMotor().nominalVolts, 0);
        assertSame(Derived.Origin.SDK, d.driveMotor().origin);
    }

    @Test
    public void driveSdkOnATypeTheSdkCannotGiveDerivesNothing() {
        Derived d = derive(drive(Catalog.SDK, 4.094), driveMotors(GOBILDA).build());
        assertTrue(Double.isNaN(d.driveTicksPerRev()));
        assertTrue(Double.isNaN(d.maxWheelSpeedIn()));
        assertSame(Derived.Origin.NONE, d.driveMotor().origin);
        assertFalse(d.driveMotor().known());
        assertTrue(Double.isNaN(derive(drive(Catalog.CUSTOM, 4.094)).driveTicksPerRev()));
    }

    @Test
    public void drive312WithTyped3780In() {
        Derived d = derive(drive("gobilda-5203-312", 3.780));
        near("ticks/in", 45.28, d.driveTicksPerIn());
        near("max wheel speed", 61.75, d.maxWheelSpeedIn());
    }

    @Test
    public void anExternalGearRatioScalesTicksAndSpeed() {
        HardwareSelection.Inputs in = drive("gobilda-5203-312", 4.094);
        in.driveGearRatio = 2;
        Derived d = derive(in);
        near("ticks/in", 2 * 41.81, d.driveTicksPerIn());
        near("max wheel speed", 66.88 / 2, d.maxWheelSpeedIn());
    }

    /** X-drive: each wheel moves cos 45 deg of the chassis motion, so the top axis speed is maxWheelSpeed / cos 45. */
    @Test
    public void xdriveAxisSpeedIsMaxWheelSpeedOverCos45() {
        Derived d = derive(drive("gobilda-5203-312", 4.094));
        near("X-drive axis speed", 94.58, d.xdriveAxisSpeedIn());
        near("ratio", Math.sqrt(2), d.xdriveAxisSpeedIn() / d.maxWheelSpeedIn(), 1e-12);
    }

    @Test
    public void theLibrarysWheelSpeedAgreesForEveryCatalogRow() {
        for (Catalog.Motor m : Catalog.motors()) {
            Derived d = derive(drive(m.id, 4.094));
            assertEquals(m.id, KineticRobotConfig.motorWheelSpeedIn(m.freeRpm, 1, 4.094), d.maxWheelSpeedIn(), 0);
            near(m.id, m.freeRpm / 60 * Math.PI * 4.094, d.maxWheelSpeedIn(), 1e-12);
            assertEquals(m.id, m.countsPerRev, d.driveTicksPerRev(), 0);
        }
    }

    // ------------------------------------------------------------------------------------------------ odometry

    @Test
    public void podsAreTheSdkFloatsAndTheirInchFormsMatchDriveTuningsPresets() {
        HardwareSelection.Inputs in = plain();
        Derived fourBar = derive(in);
        assertEquals(19.89436789f, (float) fourBar.pinpointPodTicksPerMm(), 0f);
        // Drive Tuning's pod presets
        near("4-bar ticks/in", 505.316944406, fourBar.deadWheelTicksPerIn(), 1e-6);
        in.pod = "gobilda-swingarm";
        Derived swingarm = derive(in);
        assertEquals(13.26291192f, (float) swingarm.pinpointPodTicksPerMm(), 0f);
        near("swingarm ticks/in", 336.877962768, swingarm.deadWheelTicksPerIn(), 1e-6);
        in.pod = Catalog.CUSTOM;
        assertTrue(Double.isNaN(derive(in).pinpointPodTicksPerMm()));
    }

    // ------------------------------------------------------------------------------------------------ mechanisms

    @Test
    public void mechanismFreeSpeeds() {
        HardwareSelection.Inputs in = plain();
        in.liftSpoolDiameterIn = 1.496;
        Derived d = derive(in);
        near("lift free speed", 24.44, d.liftFreeSpeedInPerS());
        near("arm free speed", 702, d.armFreeSpeedDegPerS());
        near("flywheel free speed", 6000, d.flywheelFreeRpm());
    }

    @Test
    public void aLiftWithNoSpoolDiameterDerivesNoTicks() {
        Derived d = derive(plain());
        assertTrue(Double.isNaN(d.liftTicksPerIn()));
        assertTrue(Double.isNaN(d.liftKvSeed()));
    }

    // ------------------------------------------------------------------------------------------------ shipped

    /**
     * The shipped example selections reproduce the ticks the template typed before 0 meant derive, which are rounded:
     * Drive.TICKS_PER_REV 537.7, PINPOINT_POD_TICKS_PER_MM 19.89436789, and DEAD_WHEEL_TICKS_PER_IN 505.3, each now
     * shipped as 0; the mechanism fields are still typed, so they are compared with the fields.
     */
    @Test
    public void shippedDefaultsReproduceTodaysTypedTicks() {
        Assume.assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        HardwareSelection.Inputs in = withExampleMotors();
        in.liftSpoolDiameterIn = 1.496; // the 38 mm example spool that the shipped 114.4 assumes
        Derived d = derive(in);
        near("Drive.TICKS_PER_REV (was typed 537.7)", 537.7, d.driveTicksPerRev());
        assertEquals("PINPOINT_POD_TICKS_PER_MM (was typed 19.89436789)", 19.89436789f,
                (float) d.pinpointPodTicksPerMm(), 0f);
        near("DEAD_WHEEL_TICKS_PER_IN (was typed 505.3)", 505.3, d.deadWheelTicksPerIn());
        near("Lift.TICKS_PER_IN", RobotConstants.Mechanisms.Lift.TICKS_PER_IN, d.liftTicksPerIn());
        near("Arm.TICKS_PER_DEG", RobotConstants.Mechanisms.Arm.TICKS_PER_DEG, d.armTicksPerDeg());
        near("Flywheel.TICKS_PER_REV", RobotConstants.Mechanisms.Flywheel.TICKS_PER_REV, d.flywheelTicksPerRev());
    }

    /**
     * The turret's shipped 3.0 ticks per degree is a placeholder that matches no hardware: gobilda-5203-117 with gear
     * ratio 1 has 3.959. So a team measures it.
     */
    @Test
    public void turretTicksChangeFromThePlaceholder3ToTheNewExamplePick() {
        Assume.assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        Derived d = derive(withExampleMotors());
        near("Turret ticks/deg", 3.959, d.turretTicksPerDeg());
        assertEquals(3.0, RobotConstants.Mechanisms.Turret.TICKS_PER_DEG, 0);
        near("+90 deg in counts", 356.3, 90 * d.turretTicksPerDeg());
    }

    /** kV seeds are information only; the KV fields keep their shipped values. */
    @Test
    public void kvSeedsAreInfoAndTheKvFieldsAreUnchanged() {
        Assume.assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        HardwareSelection.Inputs in = withExampleMotors();
        in.liftSpoolDiameterIn = 1.496;
        Derived d = derive(in);
        near("Lift seed", 0.491, d.liftKvSeed());
        near("Arm seed", 0.0171, d.armKvSeed());
        near("Turret seed", 0.0171, d.turretKvSeed());
        near("Flywheel seed", 0.002, d.flywheelKvSeed());
        assertEquals(0.3, RobotConstants.Mechanisms.Lift.KV, 0);
        assertEquals(0.02, RobotConstants.Mechanisms.Arm.KV, 0);
        assertEquals(0.002, RobotConstants.Mechanisms.Flywheel.KV, 0);
        assertEquals(0.01, RobotConstants.Mechanisms.Turret.KV, 0);
    }

    /** Nothing derived replaces a measurement, a cap, or a profile limit. */
    @Test
    public void typedMeasurementsAndCapsAreUnchanged() {
        Assume.assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        assertEquals("Drive.WHEEL_DIAMETER_IN" + TemplateAssets.SET_NUMBER, 4.094, RobotConstants.Drive.WHEEL_DIAMETER_IN, 0);
        assertEquals("Flywheel.MAX_RPM" + TemplateAssets.SET_NUMBER, 5000, RobotConstants.Mechanisms.Flywheel.MAX_RPM, 0);
        assertEquals("Lift.MAX_VELOCITY" + TemplateAssets.SET_NUMBER, 25.0, RobotConstants.Mechanisms.Lift.MAX_VELOCITY, 0);
        assertEquals("Arm.MAX_VELOCITY" + TemplateAssets.SET_NUMBER, 180.0, RobotConstants.Mechanisms.Arm.MAX_VELOCITY, 0);
        assertEquals("Turret.MAX_VELOCITY" + TemplateAssets.SET_NUMBER, 180.0, RobotConstants.Mechanisms.Turret.MAX_VELOCITY, 0);
        assertEquals("Lift.MAX_ACCELERATION" + TemplateAssets.SET_NUMBER, 80.0, RobotConstants.Mechanisms.Lift.MAX_ACCELERATION, 0);
        assertEquals("Arm.MAX_ACCELERATION" + TemplateAssets.SET_NUMBER, 360.0, RobotConstants.Mechanisms.Arm.MAX_ACCELERATION, 0);
        assertEquals("Turret.MAX_ACCELERATION" + TemplateAssets.SET_NUMBER, 480.0, RobotConstants.Mechanisms.Turret.MAX_ACCELERATION, 0);
    }
}
