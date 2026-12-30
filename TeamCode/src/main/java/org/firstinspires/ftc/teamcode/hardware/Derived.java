// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.hardware;

import com.kinetic.auto.KineticMecanum;
import com.kinetic.auto.KineticRobotConfig;

import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * Every number that follows from the selection, computed once: ticks, free speeds, the drive's top wheel speed, and
 * the kV seeds. A value that cannot be derived (a {@code custom} id, {@code sdk} on a type the SDK cannot give, or a
 * geometry input not given) is {@code NaN}.
 *
 * <p>Sources only: a motor's counts per output turn, free speed, and nominal voltage come from {@link Catalog}
 * (Kinetic's catalog, labeled {@code datasheet}) or, for {@code sdk}, from the configured motor's SDK type, with
 * {@code KineticMecanum.NOMINAL_VOLTS} as the voltage because the SDK has none. Wheel and spool diameters and gear
 * ratios are the team's typed inputs. The pod resolutions are the SDK's ({@link Catalog.Pod}). The only literals here
 * are unit conversions: 25.4 mm per inch, 60 seconds per minute, 360 degrees per turn, and pi
 * ({@code NoMagicNumbersScanTest} checks it).
 *
 * <p>kV seeds are information only (the INIT report and the Mechanism Tuning prefill): no {@code KV} field reads them.
 */
public final class Derived {
    /** Millimeters per inch. */
    private static final double MM_PER_IN = 25.4;
    /** Seconds per minute. */
    private static final double S_PER_MIN = 60;
    /** Degrees per turn. */
    private static final double DEG_PER_TURN = 360;
    /**
     * cos 45 deg, the X layout's wheel angle: each wheel sits on the diagonal of a square, so it moves cos 45 deg of
     * the chassis motion along either axis. Written as 1 / |(1, 1)| so no new literal enters.
     */
    private static final double X_WHEEL_COS = 1 / Math.hypot(1, 1);

    /** Where a motor's numbers came from. */
    public enum Origin {
        /** Kinetic's motor catalog (vendor datasheet values). */
        DATASHEET("datasheet"),
        /** The configured motor's SDK type ({@code @MotorType}). */
        SDK("sdk"),
        /** Nothing: a {@code custom} or unknown id, or {@code sdk} on a type the SDK cannot give. */
        NONE("none");

        public final String label;

        Origin(String label) {
            this.label = label;
        }
    }

    /** One gearmotor's facts, as derivation uses them. Every number is {@code NaN} when {@link #origin} is NONE. */
    public static final class MotorFacts {
        /** Encoder counts per output-shaft turn. */
        public final double countsPerRev;
        /** Free speed of the output shaft, in rpm. */
        public final double freeRpm;
        /** The voltage the free speed is rated at. */
        public final double nominalVolts;
        public final Origin origin;
        /** The selector id these facts came from. */
        public final String id;

        MotorFacts(double countsPerRev, double freeRpm, double nominalVolts, Origin origin, String id) {
            this.countsPerRev = countsPerRev;
            this.freeRpm = freeRpm;
            this.nominalVolts = nominalVolts;
            this.origin = origin;
            this.id = id;
        }

        /** Whether these facts came from a source. */
        public boolean known() {
            return origin != Origin.NONE;
        }
    }

    private final HardwareSelection selection;
    private final MotorFacts drive;
    private final MotorFacts lift;
    private final MotorFacts arm;
    private final MotorFacts flywheel;
    private final MotorFacts turret;

    private final double driveTicksPerIn;
    private final double maxWheelSpeedIn;
    private final double pinpointPodTicksPerMm;
    private final double deadWheelTicksPerIn;
    private final double liftTicksPerIn;
    private final double liftFreeSpeedInPerS;
    private final double armTicksPerDeg;
    private final double armFreeSpeedDegPerS;
    private final double turretTicksPerDeg;
    private final double turretFreeSpeedDegPerS;
    private final double flywheelFreeRpm;

    private Derived(HardwareSelection s, Inventory inv) {
        selection = s;
        HardwareSelection.Inputs in = s.inputs();
        drive = facts(s.driveMotor(), inv, RobotConstants.Hardware.FRONT_LEFT);
        lift = facts(s.mechanismMotor(HardwareSelection.Mechanism.LIFT), inv,
                HardwareSelection.Mechanism.LIFT.motorName);
        arm = facts(s.mechanismMotor(HardwareSelection.Mechanism.ARM), inv, HardwareSelection.Mechanism.ARM.motorName);
        flywheel = facts(s.mechanismMotor(HardwareSelection.Mechanism.FLYWHEEL), inv,
                HardwareSelection.Mechanism.FLYWHEEL.motorName);
        turret = facts(s.mechanismMotor(HardwareSelection.Mechanism.TURRET), inv,
                HardwareSelection.Mechanism.TURRET.motorName);

        // Drive: ticks per inch = CPR x G / (pi x D); max wheel speed is the library's own formula.
        driveTicksPerIn = positive(in.wheelDiameterIn) && positive(in.driveGearRatio)
                ? drive.countsPerRev * in.driveGearRatio / (Math.PI * in.wheelDiameterIn) : Double.NaN;
        maxWheelSpeedIn = positive(in.wheelDiameterIn) && positive(in.driveGearRatio)
                ? KineticRobotConfig.motorWheelSpeedIn(drive.freeRpm, in.driveGearRatio, in.wheelDiameterIn)
                : Double.NaN;

        // Odometry: the SDK's pod resolution, and the same in ticks per inch for dead wheels.
        HardwareSelection.PodChoice pod = s.pod().value;
        Catalog.Pod sdkPod = pod == null ? null : pod.pod;
        pinpointPodTicksPerMm = sdkPod == null ? Double.NaN : sdkPod.ticksPerMm;
        deadWheelTicksPerIn = sdkPod == null ? Double.NaN : sdkPod.ticksPerMm * MM_PER_IN;

        // Lift: ticks per inch = CPR x G / (pi x d); free speed = RPM / 60 / G x pi x d.
        boolean liftGeometry = positive(in.liftSpoolDiameterIn) && positive(in.liftGearRatio);
        liftTicksPerIn = liftGeometry
                ? lift.countsPerRev * in.liftGearRatio / (Math.PI * in.liftSpoolDiameterIn) : Double.NaN;
        liftFreeSpeedInPerS = liftGeometry
                ? lift.freeRpm / S_PER_MIN / in.liftGearRatio * Math.PI * in.liftSpoolDiameterIn : Double.NaN;

        // Arm and turret: ticks per degree = CPR x G / 360; free speed = RPM x 360 / 60 / G.
        armTicksPerDeg = positive(in.armGearRatio) ? arm.countsPerRev * in.armGearRatio / DEG_PER_TURN : Double.NaN;
        armFreeSpeedDegPerS = positive(in.armGearRatio)
                ? arm.freeRpm * DEG_PER_TURN / S_PER_MIN / in.armGearRatio : Double.NaN;
        turretTicksPerDeg = positive(in.turretGearRatio)
                ? turret.countsPerRev * in.turretGearRatio / DEG_PER_TURN : Double.NaN;
        turretFreeSpeedDegPerS = positive(in.turretGearRatio)
                ? turret.freeRpm * DEG_PER_TURN / S_PER_MIN / in.turretGearRatio : Double.NaN;

        // Flywheel: ticks per motor turn = CPR; free speed = RPM / G.
        flywheelFreeRpm = positive(in.flywheelGearRatio) ? flywheel.freeRpm / in.flywheelGearRatio : Double.NaN;
    }

    /** Derives every value for this selection; {@code sdk} reads motor types from this configuration. */
    public static Derived of(HardwareSelection selection, Inventory inventory) {
        return new Derived(selection, inventory == null ? Inventory.empty() : inventory);
    }

    /** The selection these values follow from. */
    public HardwareSelection selection() {
        return selection;
    }

    // ------------------------------------------------------------------------------------------------ motors

    /** The drive gearmotor's facts. */
    public MotorFacts driveMotor() {
        return drive;
    }

    /** A mechanism gearmotor's facts. */
    public MotorFacts mechanismMotor(HardwareSelection.Mechanism m) {
        switch (m) {
            case LIFT:
                return lift;
            case ARM:
                return arm;
            case FLYWHEEL:
                return flywheel;
            default:
                return turret;
        }
    }

    // ------------------------------------------------------------------------------------------------ drive

    /** Drive encoder counts per motor output turn ({@code Drive.TICKS_PER_REV}). */
    public double driveTicksPerRev() {
        return drive.countsPerRev;
    }

    /** Drive encoder ticks per inch of wheel travel: CPR x G / (pi x D). */
    public double driveTicksPerIn() {
        return driveTicksPerIn;
    }

    /** Inches of wheel travel per drive encoder tick: pi x D / (CPR x G). */
    public double driveInchesPerTick() {
        return 1 / driveTicksPerIn;
    }

    /** Top wheel surface speed in in/s: RPM / 60 x pi x D / G ({@code KineticRobotConfig.motorWheelSpeedIn}). */
    public double maxWheelSpeedIn() {
        return maxWheelSpeedIn;
    }

    /** An X-drive's top chassis speed along either axis: maxWheelSpeed / cos 45 deg. */
    public double xdriveAxisSpeedIn() {
        return maxWheelSpeedIn / X_WHEEL_COS;
    }

    /** The drive's kV seed in power per in/s: 1 / maxWheelSpeed (what the library uses while the project's kV is 0). */
    public double driveKvSeed() {
        return 1 / maxWheelSpeedIn;
    }

    // ------------------------------------------------------------------------------------------------ odometry

    /** The selected pod's resolution in ticks per mm, as the SDK holds it (a float). */
    public double pinpointPodTicksPerMm() {
        return pinpointPodTicksPerMm;
    }

    /** The selected pod's resolution in ticks per inch: the SDK's ticks per mm x 25.4. */
    public double deadWheelTicksPerIn() {
        return deadWheelTicksPerIn;
    }

    // ------------------------------------------------------------------------------------------------ mechanisms

    /** Lift encoder ticks per inch of travel: CPR x G / (pi x spool diameter). */
    public double liftTicksPerIn() {
        return liftTicksPerIn;
    }

    /** The lift's free speed in in/s: RPM / 60 / G x pi x spool diameter. */
    public double liftFreeSpeedInPerS() {
        return liftFreeSpeedInPerS;
    }

    /** The lift's kV seed in V per in/s: nominal volts / free speed (information only). */
    public double liftKvSeed() {
        return lift.nominalVolts / liftFreeSpeedInPerS;
    }

    /** Arm encoder ticks per degree: CPR x G / 360. */
    public double armTicksPerDeg() {
        return armTicksPerDeg;
    }

    /** The arm's free speed in deg/s: RPM x 360 / 60 / G. */
    public double armFreeSpeedDegPerS() {
        return armFreeSpeedDegPerS;
    }

    /** The arm's kV seed in V per deg/s (information only). */
    public double armKvSeed() {
        return arm.nominalVolts / armFreeSpeedDegPerS;
    }

    /** Turret encoder ticks per degree: CPR x G / 360. */
    public double turretTicksPerDeg() {
        return turretTicksPerDeg;
    }

    /** The turret's free speed in deg/s: RPM x 360 / 60 / G. */
    public double turretFreeSpeedDegPerS() {
        return turretFreeSpeedDegPerS;
    }

    /** The turret's kV seed in V per deg/s (information only). */
    public double turretKvSeed() {
        return turret.nominalVolts / turretFreeSpeedDegPerS;
    }

    /** Flywheel encoder ticks per motor turn: CPR. */
    public double flywheelTicksPerRev() {
        return flywheel.countsPerRev;
    }

    /** The flywheel's free speed in rpm: RPM / G. */
    public double flywheelFreeRpm() {
        return flywheelFreeRpm;
    }

    /** The flywheel's kV seed in V per rpm (information only). */
    public double flywheelKvSeed() {
        return flywheel.nominalVolts / flywheelFreeRpm;
    }

    // ------------------------------------------------------------------------------------------------ helpers

    private static final MotorFacts NONE = new MotorFacts(Double.NaN, Double.NaN, Double.NaN, Origin.NONE, null);

    /** A motor selector's facts: the catalog row, or the configured SDK type when it is exact. */
    private static MotorFacts facts(HardwareSelection.Choice<HardwareSelection.MotorChoice> choice, Inventory inv,
            String motorName) {
        HardwareSelection.MotorChoice c = choice.value;
        if (c == null) return NONE;
        switch (c.kind) {
            case CATALOG:
                return new MotorFacts(c.row.countsPerRev, c.row.freeRpm, c.row.nominalVolts, Origin.DATASHEET, c.id);
            case SDK: {
                Inventory.MotorType t = inv.motorType(motorName);
                if (t == null || Catalog.sdkTrust(t.xmlTag) != Catalog.SdkTrust.EXACT) {
                    return new MotorFacts(Double.NaN, Double.NaN, Double.NaN, Origin.NONE, c.id);
                }
                return new MotorFacts(t.ticksPerRev, t.maxRpm, KineticMecanum.NOMINAL_VOLTS, Origin.SDK, c.id);
            }
            default:
                return new MotorFacts(Double.NaN, Double.NaN, Double.NaN, Origin.NONE, c.id);
        }
    }

    private static boolean positive(double v) {
        return v > 0 && !Double.isInfinite(v);
    }
}
