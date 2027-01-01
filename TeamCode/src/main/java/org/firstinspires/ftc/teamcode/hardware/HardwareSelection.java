// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.hardware;

import com.kinetic.auto.KineticProject;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.localization.Localizers;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Which hardware backs each axis of the robot, resolved once at INIT: every selector parsed from its String id into an
 * enum, with where the choice came from ({@link Source}). A selector left at {@code auto} takes what the active
 * configuration ({@link Inventory}) has, in a fixed detection order; an explicit id always wins.
 *
 * <p>Built from {@link Inputs}, a plain copy of the selector values and typed fields, so tests pass any combination.
 * {@link Inputs#fromConstants(KineticProject)} reads today's {@code RobotConstants} and project; a selector constant
 * that does not exist (the light and the mechanisms' motors) has a fixed value here. An unknown id parses to a
 * null value, which {@link HardwareValidation} reports with the list of valid ids; parsing never throws.
 *
 * <p>The resolved selection is never written back into {@code RobotConstants}.
 */
public final class HardwareSelection {
    /** The selector value that asks the configuration. */
    public static final String AUTO = "auto";

    /** Where a choice came from. */
    public enum Source {
        /** An explicit id in a selector constant. */
        TYPED("typed"),
        /** Found in the active configuration for a selector left at {@code auto}. */
        DETECTED("detected"),
        /** The project file ({@code kinetic.project.json}). */
        PROJECT("project"),
        /** Nothing was found for {@code auto}, so the template's default applies. */
        FALLBACK("fallback");

        public final String label;

        Source(String label) {
            this.label = label;
        }
    }

    /** The drivetrain, from the project's {@code robot.drivetrain}; ids are {@code KineticRobotConfig.DRIVETRAINS}. */
    public enum Drivetrain {
        MECANUM("mecanum"),
        XDRIVE("xdrive"),
        TANK("tank"),
        /** Reserved: no FTC runtime yet, so validation refuses it. */
        SWERVE("swerve");

        public final String id;

        Drivetrain(String id) {
            this.id = id;
        }
    }

    /** The localizer; ids are the ones Kinetic's Drive Tuning uses, so it maps them with no table. */
    public enum Odometry {
        PINPOINT(Localizers.PINPOINT, false),
        OTOS(Localizers.OTOS, false),
        DEAD_WHEELS_3(Localizers.DEAD_WHEELS_3, false),
        DEAD_WHEELS_2(Localizers.DEAD_WHEELS_2, true),
        /** The drive motors' own encoders and the hub IMU. */
        DRIVE_ENCODERS(Localizers.DRIVE_ENCODERS, true);

        public final String id;
        /** Whether the heading comes from the hub IMU (otherwise the localizer has its own). */
        public final boolean usesHubImu;

        Odometry(String id, boolean usesHubImu) {
            this.id = id;
            this.usesHubImu = usesHubImu;
        }
    }

    /** The vision backend; ids are {@code Vision}'s. */
    public enum VisionBackend {
        WEBCAM(Vision.WEBCAM),
        LIMELIGHT(Vision.LIMELIGHT);

        public final String id;

        VisionBackend(String id) {
            this.id = id;
        }
    }

    /** The indicator light. */
    public enum Leds {
        /** The goBILDA RGB Indicator Light, driven as a {@code Servo} (today's light). */
        GOBILDA_RGB("gobildaRgb"),
        /** A REV Blinkin LED driver. */
        BLINKIN("blinkin"),
        NONE("none");

        public final String id;

        Leds(String id) {
            this.id = id;
        }
    }

    /** The odometry pod: one of the SDK's goBILDA pods, or {@code custom} (the typed resolution fields). */
    public enum PodChoice {
        GOBILDA_4BAR(Catalog.Pod.GOBILDA_4BAR),
        GOBILDA_SWINGARM(Catalog.Pod.GOBILDA_SWINGARM),
        CUSTOM(null);

        /** The SDK pod, or null for {@code custom}. */
        public final Catalog.Pod pod;
        public final String id;

        PodChoice(Catalog.Pod pod) {
            this.pod = pod;
            this.id = pod == null ? Catalog.CUSTOM : pod.id;
        }
    }

    /** A motor selector's value: a catalog row, {@code sdk}, or {@code custom}. */
    public static final class MotorChoice {
        public enum Kind {
            /** A catalog row ({@link Catalog#motor(String)}). */
            CATALOG,
            /** Ticks and free speed from the configured motor's SDK type. */
            SDK,
            /** The typed ticks field only. */
            CUSTOM
        }

        public final Kind kind;
        /** The catalog row, or null for {@code sdk} and {@code custom}. */
        public final Catalog.Motor row;
        public final String id;

        private MotorChoice(Kind kind, Catalog.Motor row, String id) {
            this.kind = kind;
            this.row = row;
            this.id = id;
        }

        /** The choice for an id, or null for an unknown id. */
        public static MotorChoice parse(String id) {
            if (Catalog.SDK.equals(id)) return new MotorChoice(Kind.SDK, null, id);
            if (Catalog.CUSTOM.equals(id)) return new MotorChoice(Kind.CUSTOM, null, id);
            Catalog.Motor row = Catalog.motor(id);
            return row == null ? null : new MotorChoice(Kind.CATALOG, row, id);
        }

        @Override
        public String toString() {
            return id;
        }
    }

    /** The example mechanisms with a motor selector, and the configured name of each one's (first) motor. */
    public enum Mechanism {
        LIFT("Lift", RobotConstants.Hardware.LIFT_LEFT),
        ARM("Arm", RobotConstants.Hardware.ARM),
        FLYWHEEL("Flywheel", RobotConstants.Hardware.FLYWHEEL),
        TURRET("Turret", RobotConstants.Hardware.TURRET);

        /** The {@code RobotConstants.Mechanisms} block name. */
        public final String label;
        /** The configuration name of the motor whose type {@code sdk} reads. */
        public final String motorName;

        Mechanism(String label, String motorName) {
            this.label = label;
            this.motorName = motorName;
        }
    }

    /** One resolved axis: the constant, its raw id, the parsed value (null for an unknown id), and the source. */
    public static final class Choice<T> {
        /** The constant a team edits, for example {@code Setup.DRIVE_MOTOR}. */
        public final String constant;
        /** The id as written. */
        public final String raw;
        /** The parsed value, or null when {@link #raw} is not a valid id. */
        public final T value;
        public final Source source;
        /** Every id the constant accepts, in order. */
        public final List<String> validIds;

        Choice(String constant, String raw, T value, Source source, List<String> validIds) {
            this.constant = constant;
            this.raw = raw;
            this.value = value;
            this.source = source;
            this.validIds = validIds;
        }

        /** Whether the id parsed. */
        public boolean known() {
            return value != null;
        }
    }

    // ------------------------------------------------------------------------------------------------ inputs

    /**
     * Every value the selection and its derivations read, copied once: the selector ids, the project's drivetrain
     * facts, the typed geometry and ticks fields, and the gamepad bindings validation compares. Public and mutable so
     * tests can set any combination.
     */
    public static final class Inputs {
        /** {@code Setup.DRIVE_MOTOR}'s shipped value, for inputs not read from it; reproduces Drive.TICKS_PER_REV. */
        public static final String DEFAULT_DRIVE_MOTOR = "gobilda-5203-312";
        /** {@code Setup.ODOMETRY_POD}'s shipped value, for inputs not read from it; reproduces today's pod ticks. */
        public static final String DEFAULT_POD = "gobilda-4bar";
        /** The light has no constant: it is the device named {@code Hardware.LED}, whatever its type is. */
        public static final String DEFAULT_LEDS = AUTO;
        /**
         * The mechanisms' motors have no constant, so {@link #fromConstants} says {@code custom} (nothing is derived from
         * the motor). These are the example motors for inputs that are set by hand, as the unit tests do.
         */
        public static final String DEFAULT_LIFT_MOTOR = "gobilda-5203-312";
        public static final String DEFAULT_ARM_MOTOR = "gobilda-5203-117";
        public static final String DEFAULT_FLYWHEEL_MOTOR = "gobilda-5203-6000";
        public static final String DEFAULT_TURRET_MOTOR = "gobilda-5203-117";

        // Project (kinetic.project.json)
        /** True when the robot has no such file, so the library's defaults are in use. */
        public boolean projectMissing;
        public String drivetrain = Drivetrain.MECANUM.id;
        public boolean holonomic = true;
        /** {@code robot.maxWheelSpeedIn}, in/s; "not a number" when no project was read. */
        public double projectMaxWheelSpeedIn = Double.NaN;
        /** The provenance tag of {@code robot.maxWheelSpeedIn} ("measured", "datasheet", "typed", "estimated"), or null. */
        public String projectMaxWheelSpeedProvenance;
        /** {@code controller.feedforward.kV}; 0 means the follower uses speed / maxWheelSpeed. */
        public double projectDriveKv;

        // Selectors
        public String driveMotor = DEFAULT_DRIVE_MOTOR;
        public String odometry = Localizers.PINPOINT;
        public String pod = DEFAULT_POD;
        public boolean visionEnabled;
        public String visionBackend = Vision.WEBCAM;
        public String leds = DEFAULT_LEDS;
        public String liftMotor = DEFAULT_LIFT_MOTOR;
        public String armMotor = DEFAULT_ARM_MOTOR;
        public String flywheelMotor = DEFAULT_FLYWHEEL_MOTOR;
        public String turretMotor = DEFAULT_TURRET_MOTOR;

        // Drive and odometry (typed; a ticks field of 0 means "derive")
        public double wheelDiameterIn;
        public double driveGearRatio = 1;
        public double driveTicksPerRev;
        public double pinpointPodTicksPerMm;
        public double deadWheelTicksPerIn;
        public RobotConstants.HubFacing imuLogoFacing = RobotConstants.HubFacing.UP;
        public RobotConstants.HubFacing imuUsbFacing = RobotConstants.HubFacing.FORWARD;

        // Mechanisms (typed). A spool diameter of 0 means "not given": the lift's ticks then cannot be derived.
        public boolean liftEnabled;
        public double liftSpoolDiameterIn;
        public double liftGearRatio = 1;
        public double liftTicksPerIn;
        public double liftKv;
        /** The lift's planned cruise speed, in in/s ({@code Lift.MAX_VELOCITY}). */
        public double liftMaxVelocity;
        /** The lift's power cap, from 0 to 1 ({@code Lift.MAX_POWER}). */
        public double liftMaxPower;
        public boolean armEnabled;
        public double armGearRatio = 1;
        public double armTicksPerDeg;
        public double armKv;
        public boolean flywheelEnabled;
        public double flywheelGearRatio = 1;
        public double flywheelTicksPerRev;
        public double flywheelKv;
        public double flywheelMaxRpm;
        public boolean turretEnabled;
        public double turretGearRatio = 1;
        public double turretTicksPerDeg;
        public double turretKv;

        // Controls: the operator's gamepad (1 shares the driver's) and each binding, as shipped by default
        public int operatorGamepad = 2;
        public RobotConstants.Button driverSlowMode = RobotConstants.Button.RIGHT_TRIGGER;
        public RobotConstants.Button driverResetHeading = RobotConstants.Button.BACK;
        public RobotConstants.Button driverToggleFieldCentric = RobotConstants.Button.LEFT_STICK_BUTTON;
        public RobotConstants.Button operatorIntake = RobotConstants.Button.RIGHT_BUMPER;
        public RobotConstants.Button operatorEject = RobotConstants.Button.LEFT_BUMPER;
        public RobotConstants.Button operatorScore = RobotConstants.Button.Y;
        public RobotConstants.Button operatorStow = RobotConstants.Button.A;
        public RobotConstants.Button operatorRehome = RobotConstants.Button.DPAD_DOWN;
        public RobotConstants.Button operatorTurretZero = RobotConstants.Button.DPAD_UP;

        /**
         * Today's values: {@code RobotConstants} as it is now (saved tunables already applied, {@code Setup}
         * included), and the project's drivetrain facts (the library's defaults when {@code project} is null). The
         * template does not know which motors a team's mechanisms have, so their ticks are always the typed ones.
         */
        public static Inputs fromConstants(KineticProject project) {
            KineticProject p = project != null ? project : KineticProject.defaults();
            Inputs in = new Inputs();
            in.drivetrain = p.robot.drivetrain;
            in.holonomic = p.holonomic;
            in.projectMaxWheelSpeedIn = p.robot.maxWheelSpeedIn;
            in.projectMaxWheelSpeedProvenance = p.robot.provenance("maxWheelSpeedIn");
            in.projectDriveKv = p.controller.kV;

            in.driveMotor = RobotConstants.Setup.DRIVE_MOTOR;
            in.pod = RobotConstants.Setup.ODOMETRY_POD;
            in.odometry = RobotConstants.Localizer.TYPE;
            in.visionEnabled = RobotConstants.Vision.ENABLED;
            in.visionBackend = RobotConstants.Vision.BACKEND;

            in.wheelDiameterIn = RobotConstants.Drive.WHEEL_DIAMETER_IN;
            in.driveGearRatio = RobotConstants.Drive.GEAR_RATIO;
            in.driveTicksPerRev = RobotConstants.Drive.TICKS_PER_REV;
            in.pinpointPodTicksPerMm = RobotConstants.Localizer.PINPOINT_POD_TICKS_PER_MM;
            in.deadWheelTicksPerIn = RobotConstants.Localizer.DEAD_WHEEL_TICKS_PER_IN;
            in.imuLogoFacing = RobotConstants.Localizer.IMU_LOGO_FACING;
            in.imuUsbFacing = RobotConstants.Localizer.IMU_USB_FACING;

            in.liftMotor = Catalog.CUSTOM;
            in.armMotor = Catalog.CUSTOM;
            in.flywheelMotor = Catalog.CUSTOM;
            in.turretMotor = Catalog.CUSTOM;
            in.liftEnabled = RobotConstants.Mechanisms.Lift.ENABLED;
            in.liftTicksPerIn = RobotConstants.Mechanisms.Lift.TICKS_PER_IN;
            in.liftKv = RobotConstants.Mechanisms.Lift.KV;
            in.liftMaxVelocity = RobotConstants.Mechanisms.Lift.MAX_VELOCITY;
            in.liftMaxPower = RobotConstants.Mechanisms.Lift.MAX_POWER;
            in.armEnabled = RobotConstants.Mechanisms.Arm.ENABLED;
            in.armTicksPerDeg = RobotConstants.Mechanisms.Arm.TICKS_PER_DEG;
            in.armKv = RobotConstants.Mechanisms.Arm.KV;
            in.flywheelEnabled = RobotConstants.Mechanisms.Flywheel.ENABLED;
            in.flywheelGearRatio = RobotConstants.Mechanisms.Flywheel.GEAR_RATIO;
            in.flywheelTicksPerRev = RobotConstants.Mechanisms.Flywheel.TICKS_PER_REV;
            in.flywheelKv = RobotConstants.Mechanisms.Flywheel.KV;
            in.flywheelMaxRpm = RobotConstants.Mechanisms.Flywheel.MAX_RPM;
            in.turretEnabled = RobotConstants.Mechanisms.Turret.ENABLED;
            in.turretTicksPerDeg = RobotConstants.Mechanisms.Turret.TICKS_PER_DEG;
            in.turretKv = RobotConstants.Mechanisms.Turret.KV;

            in.operatorGamepad = RobotConstants.Controls.OPERATOR_GAMEPAD;
            in.driverSlowMode = RobotConstants.Controls.DRIVER_SLOW_MODE;
            in.driverResetHeading = RobotConstants.Controls.DRIVER_RESET_HEADING;
            in.driverToggleFieldCentric = RobotConstants.Controls.DRIVER_TOGGLE_FIELD_CENTRIC;
            in.operatorIntake = RobotConstants.Controls.OPERATOR_INTAKE;
            in.operatorEject = RobotConstants.Controls.OPERATOR_EJECT;
            in.operatorScore = RobotConstants.Controls.OPERATOR_SCORE;
            in.operatorStow = RobotConstants.Controls.OPERATOR_STOW;
            in.operatorRehome = RobotConstants.Controls.OPERATOR_REHOME;
            in.operatorTurretZero = RobotConstants.Controls.OPERATOR_TURRET_ZERO;
            return in;
        }

        /** Whether this mechanism is switched on. */
        public boolean enabled(Mechanism m) {
            switch (m) {
                case LIFT:
                    return liftEnabled;
                case ARM:
                    return armEnabled;
                case FLYWHEEL:
                    return flywheelEnabled;
                default:
                    return turretEnabled;
            }
        }
    }

    // ------------------------------------------------------------------------------------------------ the selection

    private final Inputs inputs;
    private final Choice<Drivetrain> drivetrain;
    private final Choice<MotorChoice> driveMotor;
    private final Choice<Odometry> odometry;
    private final Choice<PodChoice> pod;
    private final Choice<VisionBackend> vision;
    private final Choice<Leds> leds;
    private final Choice<MotorChoice> liftMotor;
    private final Choice<MotorChoice> armMotor;
    private final Choice<MotorChoice> flywheelMotor;
    private final Choice<MotorChoice> turretMotor;

    private HardwareSelection(Inputs in, Inventory inv) {
        inputs = in;
        drivetrain = new Choice<Drivetrain>("kinetic.project.json robot.drivetrain", in.drivetrain,
                parseDrivetrain(in.drivetrain), Source.PROJECT, ids(Drivetrain.values()));
        driveMotor = motor("Setup.DRIVE_MOTOR", in.driveMotor);
        odometry = resolveOdometry(in.odometry, inv);
        pod = new Choice<PodChoice>("Setup.ODOMETRY_POD", in.pod, parsePod(in.pod), Source.TYPED,
                ids(PodChoice.values()));
        vision = resolveVision(in.visionBackend, inv);
        leds = resolveLeds(in.leds, inv);
        liftMotor = motor("Mechanisms.Lift.MOTOR", in.liftMotor);
        armMotor = motor("Mechanisms.Arm.MOTOR", in.armMotor);
        flywheelMotor = motor("Mechanisms.Flywheel.MOTOR", in.flywheelMotor);
        turretMotor = motor("Mechanisms.Turret.MOTOR", in.turretMotor);
    }

    /** Resolves every axis from these inputs and this configuration. Never throws. */
    public static HardwareSelection resolve(Inputs inputs, Inventory inventory) {
        return new HardwareSelection(inputs, inventory == null ? Inventory.empty() : inventory);
    }

    /** The inputs this selection was resolved from. */
    public Inputs inputs() {
        return inputs;
    }

    public Choice<Drivetrain> drivetrain() {
        return drivetrain;
    }

    public Choice<MotorChoice> driveMotor() {
        return driveMotor;
    }

    public Choice<Odometry> odometry() {
        return odometry;
    }

    public Choice<PodChoice> pod() {
        return pod;
    }

    /** The vision backend; it matters only while {@code Vision.ENABLED} ({@link Inputs#visionEnabled}). */
    public Choice<VisionBackend> vision() {
        return vision;
    }

    public Choice<Leds> leds() {
        return leds;
    }

    /** A mechanism's motor selector. */
    public Choice<MotorChoice> mechanismMotor(Mechanism m) {
        switch (m) {
            case LIFT:
                return liftMotor;
            case ARM:
                return armMotor;
            case FLYWHEEL:
                return flywheelMotor;
            default:
                return turretMotor;
        }
    }

    // ------------------------------------------------------------------------------------------------ parsing

    private static Choice<MotorChoice> motor(String constant, String raw) {
        return new Choice<MotorChoice>(constant, raw, MotorChoice.parse(raw), Source.TYPED,
                Catalog.motorSelectorIds());
    }

    private static Choice<Odometry> resolveOdometry(String raw, Inventory inv) {
        List<String> valid = new ArrayList<String>();
        valid.add(AUTO);
        valid.addAll(ids(Odometry.values()));
        valid = Collections.unmodifiableList(valid);
        String constant = "Localizer.TYPE";
        if (!AUTO.equals(raw)) {
            return new Choice<Odometry>(constant, raw, parseOdometry(raw), Source.TYPED, valid);
        }
        // Detection order: a Pinpoint, an OTOS, three dead-wheel encoders, two plus an IMU, then the
        // drive encoders, which need nothing more than the drive motors and the hub IMU.
        Odometry found = null;
        if (!inv.pinpoints().isEmpty()) {
            found = Odometry.PINPOINT;
        } else if (!inv.otos().isEmpty()) {
            found = Odometry.OTOS;
        } else if (inv.hasMotor(RobotConstants.Hardware.PAR_LEFT) && inv.hasMotor(RobotConstants.Hardware.PAR_RIGHT)
                && inv.hasMotor(RobotConstants.Hardware.PERP)) {
            found = Odometry.DEAD_WHEELS_3;
        } else if (inv.hasMotor(RobotConstants.Hardware.PAR_LEFT) && inv.hasMotor(RobotConstants.Hardware.PERP)
                && !inv.imus().isEmpty()) {
            found = Odometry.DEAD_WHEELS_2;
        }
        return found != null
                ? new Choice<Odometry>(constant, raw, found, Source.DETECTED, valid)
                : new Choice<Odometry>(constant, raw, Odometry.DRIVE_ENCODERS, Source.FALLBACK, valid);
    }

    private static Choice<VisionBackend> resolveVision(String raw, Inventory inv) {
        List<String> valid = new ArrayList<String>();
        valid.add(AUTO);
        valid.addAll(ids(VisionBackend.values()));
        valid = Collections.unmodifiableList(valid);
        String constant = "Vision.BACKEND";
        if (!AUTO.equals(raw)) {
            VisionBackend v = null;
            for (VisionBackend b : VisionBackend.values()) {
                if (b.id.equals(raw)) v = b;
            }
            return new Choice<VisionBackend>(constant, raw, v, Source.TYPED, valid);
        }
        // Detection order: a Limelight 3A, then a webcam; the shipped default (webcam) otherwise.
        if (!inv.limelights().isEmpty()) {
            return new Choice<VisionBackend>(constant, raw, VisionBackend.LIMELIGHT, Source.DETECTED, valid);
        }
        if (!inv.webcams().isEmpty()) {
            return new Choice<VisionBackend>(constant, raw, VisionBackend.WEBCAM, Source.DETECTED, valid);
        }
        return new Choice<VisionBackend>(constant, raw, VisionBackend.WEBCAM, Source.FALLBACK, valid);
    }

    private static Choice<Leds> resolveLeds(String raw, Inventory inv) {
        List<String> valid = new ArrayList<String>();
        valid.add(AUTO);
        valid.addAll(ids(Leds.values()));
        valid = Collections.unmodifiableList(valid);
        String constant = "Setup.LEDS";
        if (!AUTO.equals(raw)) {
            Leds v = null;
            for (Leds l : Leds.values()) {
                if (l.id.equals(raw)) v = l;
            }
            return new Choice<Leds>(constant, raw, v, Source.TYPED, valid);
        }
        // Detection order: a Blinkin named "led", then a servo named "led", then none.
        String name = RobotConstants.Hardware.LED;
        if (inv.blinkins().contains(name)) {
            return new Choice<Leds>(constant, raw, Leds.BLINKIN, Source.DETECTED, valid);
        }
        if (inv.servos().contains(name)) {
            return new Choice<Leds>(constant, raw, Leds.GOBILDA_RGB, Source.DETECTED, valid);
        }
        return new Choice<Leds>(constant, raw, Leds.NONE, Source.FALLBACK, valid);
    }

    private static Drivetrain parseDrivetrain(String raw) {
        for (Drivetrain d : Drivetrain.values()) {
            if (d.id.equals(raw)) return d;
        }
        return null;
    }

    private static Odometry parseOdometry(String raw) {
        for (Odometry o : Odometry.values()) {
            if (o.id.equals(raw)) return o;
        }
        return null;
    }

    private static PodChoice parsePod(String raw) {
        for (PodChoice p : PodChoice.values()) {
            if (p.id.equals(raw)) return p;
        }
        return null;
    }

    private static List<String> ids(Enum<?>[] values) {
        List<String> out = new ArrayList<String>();
        for (Enum<?> e : values) {
            if (e instanceof Drivetrain) out.add(((Drivetrain) e).id);
            else if (e instanceof Odometry) out.add(((Odometry) e).id);
            else if (e instanceof PodChoice) out.add(((PodChoice) e).id);
            else if (e instanceof VisionBackend) out.add(((VisionBackend) e).id);
            else if (e instanceof Leds) out.add(((Leds) e).id);
        }
        return Collections.unmodifiableList(out);
    }
}
