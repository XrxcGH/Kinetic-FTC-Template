// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * The one reader of the derivable ticks fields: a typed non-zero value wins, and a field of {@code 0} takes the
 * derived value. Each call reads the field again, so a value tuned live applies at once; only the derived values are
 * computed once ({@link Derived}). The {@code KV} fields are not read here: {@code 0} already means "no velocity
 * feedforward" there, so they stay plain typed fields.
 *
 * <p>The seven derivable fields: {@code Drive.TICKS_PER_REV}, {@code Localizer.PINPOINT_POD_TICKS_PER_MM},
 * {@code Localizer.DEAD_WHEEL_TICKS_PER_IN}, {@code Lift.TICKS_PER_IN}, {@code Arm.TICKS_PER_DEG},
 * {@code Turret.TICKS_PER_DEG}, and {@code Flywheel.TICKS_PER_REV}. The drive and odometry three ship as 0 and resolve
 * from {@code Setup.DRIVE_MOTOR} and {@code Setup.ODOMETRY_POD}; the four mechanism fields ship typed, so this
 * class returns their typed values unchanged.
 */
public final class Resolved {
    /** Where a resolved value came from, highest precedence first. */
    public enum Source {
        /** A project value Kinetic measured (provenance {@code measured}). */
        MEASURED("measured"),
        /** A non-zero field, or a project value with provenance {@code typed}. */
        TYPED("typed"),
        /** Derived from the selection, the SDK, and the catalog. */
        DERIVED("derived"),
        /** A project value tagged {@code estimated} (or untagged) when nothing could be derived. */
        FALLBACK("fallback"),
        /** The field is 0 and nothing could be derived: validation reports it. */
        MISSING("missing");

        public final String label;

        Source(String label) {
            this.label = label;
        }
    }

    /** The typed fields, read on each use. {@link #CONSTANTS} reads {@code RobotConstants}; tests pass their own. */
    public interface Typed {
        double driveTicksPerRev();

        double pinpointPodTicksPerMm();

        double deadWheelTicksPerIn();

        double liftTicksPerIn();

        double armTicksPerDeg();

        double turretTicksPerDeg();

        double flywheelTicksPerRev();

        /** The live {@code RobotConstants} fields. */
        Typed CONSTANTS = new Typed() {
            @Override
            public double driveTicksPerRev() {
                return RobotConstants.Drive.TICKS_PER_REV;
            }

            @Override
            public double pinpointPodTicksPerMm() {
                return RobotConstants.Localizer.PINPOINT_POD_TICKS_PER_MM;
            }

            @Override
            public double deadWheelTicksPerIn() {
                return RobotConstants.Localizer.DEAD_WHEEL_TICKS_PER_IN;
            }

            @Override
            public double liftTicksPerIn() {
                return RobotConstants.Mechanisms.Lift.TICKS_PER_IN;
            }

            @Override
            public double armTicksPerDeg() {
                return RobotConstants.Mechanisms.Arm.TICKS_PER_DEG;
            }

            @Override
            public double turretTicksPerDeg() {
                return RobotConstants.Mechanisms.Turret.TICKS_PER_DEG;
            }

            @Override
            public double flywheelTicksPerRev() {
                return RobotConstants.Mechanisms.Flywheel.TICKS_PER_REV;
            }
        };
    }

    /** One resolved value with both sides, for the INIT report and validation. */
    public static final class Value {
        /** The field or project key, for example {@code Drive.TICKS_PER_REV}. */
        public final String field;
        /** The field's own value (0 means "derive"). */
        public final double typed;
        /** The derived value, or {@code NaN}. */
        public final double derived;
        /** The value in use. */
        public final double value;
        public final Source source;

        Value(String field, double typed, double derived, double value, Source source) {
            this.field = field;
            this.typed = typed;
            this.derived = derived;
            this.value = value;
            this.source = source;
        }

        @Override
        public String toString() {
            return field + " = " + value + " (" + source.label + ")";
        }
    }

    /** The Pinpoint's resolution: the SDK pod enum while the field is 0, otherwise the field in mm. */
    public static final class PinpointResolution {
        /** The SDK pod to pass, or null when the field is sent in mm. */
        public final Catalog.Pod sdkPod;
        /** The resolution in ticks per mm (the SDK's float for a pod, the field otherwise; 0 when missing). */
        public final double ticksPerMm;
        public final Source source;

        PinpointResolution(Catalog.Pod sdkPod, double ticksPerMm, Source source) {
            this.sdkPod = sdkPod;
            this.ticksPerMm = ticksPerMm;
            this.source = source;
        }
    }

    /** What sets a Pinpoint's resolution: the two {@code GoBildaPinpointDriver} calls (a fake in tests). */
    public interface PinpointSink {
        void setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods pods);

        void setEncoderResolution(double ticksPerUnit, DistanceUnit unit);
    }

    private final Derived derived;
    private final Typed typed;

    /** Resolves against these derived values and these typed fields. */
    public Resolved(Derived derived, Typed typed) {
        this.derived = derived;
        this.typed = typed;
    }

    /** Resolves against these derived values and the live {@code RobotConstants} fields. */
    public static Resolved fromConstants(Derived derived) {
        return new Resolved(derived, Typed.CONSTANTS);
    }

    /**
     * Resolves the live {@code RobotConstants} fields against the selection {@code RobotConstants} gives, with no
     * configuration read: for a part built outside {@code Robot.HardwareParts} (a test, or a team's own OpMode). The
     * robot passes its setup's values instead ({@link SetupReport#resolved()}). A drive motor of {@code sdk} derives
     * nothing here, because no motor type is read.
     */
    public static Resolved fromConstants() {
        Inventory none = Inventory.empty();
        return fromConstants(Derived.of(HardwareSelection.resolve(HardwareSelection.Inputs.fromConstants(null), none),
                none));
    }

    /** The derived values this reads. */
    public Derived derived() {
        return derived;
    }

    // ------------------------------------------------------------------------------------------------ the 7 fields

    /** {@code Drive.TICKS_PER_REV}, or the drive motor's counts per turn while it is 0. */
    public double driveTicksPerRev() {
        return pick(typed.driveTicksPerRev(), derived.driveTicksPerRev());
    }

    /** {@code Localizer.PINPOINT_POD_TICKS_PER_MM}, or the selected pod's while it is 0. */
    public double pinpointPodTicksPerMm() {
        return pick(typed.pinpointPodTicksPerMm(), derived.pinpointPodTicksPerMm());
    }

    /** {@code Localizer.DEAD_WHEEL_TICKS_PER_IN}, or the selected pod's while it is 0. */
    public double deadWheelTicksPerIn() {
        return pick(typed.deadWheelTicksPerIn(), derived.deadWheelTicksPerIn());
    }

    /** {@code Lift.TICKS_PER_IN}, or the derived value while it is 0. */
    public double liftTicksPerIn() {
        return pick(typed.liftTicksPerIn(), derived.liftTicksPerIn());
    }

    /** {@code Arm.TICKS_PER_DEG}, or the derived value while it is 0. */
    public double armTicksPerDeg() {
        return pick(typed.armTicksPerDeg(), derived.armTicksPerDeg());
    }

    /** {@code Turret.TICKS_PER_DEG}, or the derived value while it is 0. */
    public double turretTicksPerDeg() {
        return pick(typed.turretTicksPerDeg(), derived.turretTicksPerDeg());
    }

    /** {@code Flywheel.TICKS_PER_REV}, or the flywheel motor's counts per turn while it is 0. */
    public double flywheelTicksPerRev() {
        return pick(typed.flywheelTicksPerRev(), derived.flywheelTicksPerRev());
    }

    /** All seven fields with both sides, in the order listed above (allocates; for INIT, not the loop). */
    public Value[] values() {
        return new Value[]{
                value("Drive.TICKS_PER_REV", typed.driveTicksPerRev(), derived.driveTicksPerRev()),
                value("Localizer.PINPOINT_POD_TICKS_PER_MM", typed.pinpointPodTicksPerMm(),
                        derived.pinpointPodTicksPerMm()),
                value("Localizer.DEAD_WHEEL_TICKS_PER_IN", typed.deadWheelTicksPerIn(),
                        derived.deadWheelTicksPerIn()),
                value("Mechanisms.Lift.TICKS_PER_IN", typed.liftTicksPerIn(), derived.liftTicksPerIn()),
                value("Mechanisms.Arm.TICKS_PER_DEG", typed.armTicksPerDeg(), derived.armTicksPerDeg()),
                value("Mechanisms.Turret.TICKS_PER_DEG", typed.turretTicksPerDeg(), derived.turretTicksPerDeg()),
                value("Mechanisms.Flywheel.TICKS_PER_REV", typed.flywheelTicksPerRev(),
                        derived.flywheelTicksPerRev()),
        };
    }

    // ------------------------------------------------------------------------------------------------ Pinpoint

    /**
     * The Pinpoint rule: while {@code PINPOINT_POD_TICKS_PER_MM} is 0 and the pod is a goBILDA id, the Pinpoint takes
     * the SDK's own pod enum; otherwise it takes the field in mm, so a typed or measured value always reaches it.
     */
    public PinpointResolution pinpoint() {
        double field = typed.pinpointPodTicksPerMm();
        if (field != 0) return new PinpointResolution(null, field, Source.TYPED);
        HardwareSelection.PodChoice pod = derived.selection().pod().value;
        if (pod != null && pod.pod != null) {
            return new PinpointResolution(pod.pod, pod.pod.ticksPerMm, Source.DERIVED);
        }
        return new PinpointResolution(null, 0, Source.MISSING);
    }

    /**
     * Sets a Pinpoint's resolution by {@link #pinpoint()}.
     *
     * @throws IllegalStateException when the field is 0 and the pod is {@code custom} or an unknown id (validation
     *                               reports it first)
     */
    public void applyPinpoint(PinpointSink sink) {
        PinpointResolution r = pinpoint();
        if (r.source == Source.MISSING) {
            throw new IllegalStateException("Setup.ODOMETRY_POD is \"" + derived.selection().pod().raw
                    + "\", which has no SDK pod, so type RobotConstants.Localizer.PINPOINT_POD_TICKS_PER_MM "
                    + "(ticks per mm).");
        }
        if (r.sdkPod != null) {
            sink.setEncoderResolution(r.sdkPod.sdkPod);
        } else {
            sink.setEncoderResolution(r.ticksPerMm, DistanceUnit.MM);
        }
    }

    /** A sink that sets this Pinpoint driver's resolution. */
    public static PinpointSink sink(final GoBildaPinpointDriver driver) {
        return new PinpointSink() {
            @Override
            public void setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods pods) {
                driver.setEncoderResolution(pods);
            }

            @Override
            public void setEncoderResolution(double ticksPerUnit, DistanceUnit unit) {
                driver.setEncoderResolution(ticksPerUnit, unit);
            }
        };
    }

    // ------------------------------------------------------------------------------------------------ project values

    /**
     * The drive's top wheel speed by the override rule: a project value tagged {@code measured} or {@code typed} wins;
     * otherwise the derived value (which replaces one tagged {@code datasheet} or {@code estimated}); otherwise the
     * project value as a fallback.
     */
    public Value maxWheelSpeedIn(double projectValue, String provenance) {
        String key = "robot.maxWheelSpeedIn";
        double d = derived.maxWheelSpeedIn();
        if ("measured".equals(provenance)) return new Value(key, projectValue, d, projectValue, Source.MEASURED);
        if ("typed".equals(provenance)) return new Value(key, projectValue, d, projectValue, Source.TYPED);
        if (usable(d)) return new Value(key, projectValue, d, d, Source.DERIVED);
        return new Value(key, projectValue, d, projectValue, Source.FALLBACK);
    }

    // ------------------------------------------------------------------------------------------------ helpers

    private static double pick(double typedValue, double derivedValue) {
        if (typedValue != 0) return typedValue;
        return usable(derivedValue) ? derivedValue : typedValue;
    }

    private static Value value(String field, double typedValue, double derivedValue) {
        if (typedValue != 0) return new Value(field, typedValue, derivedValue, typedValue, Source.TYPED);
        if (usable(derivedValue)) return new Value(field, typedValue, derivedValue, derivedValue, Source.DERIVED);
        return new Value(field, typedValue, derivedValue, typedValue, Source.MISSING);
    }

    private static boolean usable(double v) {
        return v > 0 && !Double.isInfinite(v);
    }
}
