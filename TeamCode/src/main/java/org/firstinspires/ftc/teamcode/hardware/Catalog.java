package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.motors.GoBILDA5201Series;
import com.qualcomm.hardware.motors.GoBILDA5202Series;
import com.qualcomm.hardware.motors.Matrix12vMotor;
import com.qualcomm.hardware.motors.NeveRest20Gearmotor;
import com.qualcomm.hardware.motors.NeveRest3_7GearmotorV1;
import com.qualcomm.hardware.motors.NeveRest40Gearmotor;
import com.qualcomm.hardware.motors.NeveRest60Gearmotor;
import com.qualcomm.hardware.motors.RevRobotics20HdHexMotor;
import com.qualcomm.hardware.motors.RevRobotics40HdHexMotor;
import com.qualcomm.hardware.motors.RevRoboticsCoreHexMotor;
import com.qualcomm.hardware.motors.RevRoboticsUltraPlanetaryHdHexMotor;
import com.qualcomm.hardware.motors.StudicaMaverickMotor;
import com.qualcomm.hardware.motors.TetrixMotor;
import com.qualcomm.robotcore.hardware.configuration.UnspecifiedMotor;
import com.qualcomm.robotcore.hardware.configuration.annotations.DeviceProperties;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Data only: the gearmotors a selector can name, the goBILDA odometry pods, and how far each FTC SDK motor type can be
 * trusted for ticks and free speed. A team never edits this class.
 *
 * <p>The motor rows are a copy of Kinetic's FTC motor catalog ({@code app/shared/motorCatalog.json}, owned by
 * Kinetic's Mechanism Tools spec, D15; every row is a vendor datasheet value with its source URL there). The copy is
 * checked against the catalog that Kinetic's test kit bundles ({@code com/kinetic/testkit/motorCatalog.json} in
 * {@code TeamCode/libs/kinetic-testkit.jar}) by {@code CatalogAgreementTest}, so there is no unchecked third copy. It
 * is replaced by the library's generated catalog class when that ships.
 */
public final class Catalog {
    /** The motor id that reads ticks and free speed from the configured motor's SDK type. */
    public static final String SDK = "sdk";
    /** The motor or pod id that uses the typed ticks field instead of a catalog value. */
    public static final String CUSTOM = "custom";

    private Catalog() {
    }

    // ------------------------------------------------------------------------------------------------ motors

    /** One gearmotor as sold (motor plus gearbox): its output-shaft counts, free speed, and nominal voltage. */
    public static final class Motor {
        /** The catalog id, for example {@code gobilda-5203-312}. */
        public final String id;
        /** Free speed of the output shaft, in rpm. */
        public final double freeRpm;
        /** Encoder counts per output-shaft turn. */
        public final double countsPerRev;
        /** The voltage the free speed is rated at. */
        public final double nominalVolts;
        /** The SDK motor type a team configures this gearmotor as, or null when the SDK has none for it. */
        final Class<?> sdkType;

        Motor(String id, double freeRpm, double countsPerRev, double nominalVolts, Class<?> sdkType) {
            this.id = id;
            this.freeRpm = freeRpm;
            this.countsPerRev = countsPerRev;
            this.nominalVolts = nominalVolts;
            this.sdkType = sdkType;
        }

        /** The xmlTag of the SDK type a team configures this gearmotor as, or null when the SDK has none for it. */
        public String sdkTypeTag() {
            return tagOf(sdkType);
        }

        @Override
        public String toString() {
            return id;
        }
    }

    /**
     * The catalog rows, in the catalog's order. Numbers: {@code app/shared/motorCatalog.json} ({@code freeRpm},
     * {@code encoderCountsPerRev}, and {@code nominalVolts}). The SDK type is the one each line is configured as in the
     * Robot Controller: the goBILDA 5203 line as "GoBILDA 5202/3/4 series", the REV spur gearboxes as their own types,
     * and the UltraPlanetary stacks as "REV Robotics UltraPlanetary HD Hex Motor". The bare HD Hex motor has no type
     * of its own.
     */
    private static final Motor[] MOTORS = {
            new Motor("gobilda-5203-6000", 6000, 28, 12, GoBILDA5202Series.class),
            new Motor("gobilda-5203-1150", 1150, 145.1, 12, GoBILDA5202Series.class),
            new Motor("gobilda-5203-435", 435, 384.5, 12, GoBILDA5202Series.class),
            new Motor("gobilda-5203-312", 312, 537.7, 12, GoBILDA5202Series.class),
            new Motor("gobilda-5203-223", 223, 751.8, 12, GoBILDA5202Series.class),
            new Motor("gobilda-5203-117", 117, 1425.1, 12, GoBILDA5202Series.class),
            new Motor("gobilda-5203-60", 60, 2786.2, 12, GoBILDA5202Series.class),
            new Motor("rev-hd-hex", 6000, 28, 12, null),
            new Motor("rev-hd-hex-20-spur", 300, 560, 12, RevRobotics20HdHexMotor.class),
            new Motor("rev-hd-hex-40-spur", 150, 1120, 12, RevRobotics40HdHexMotor.class),
            new Motor("rev-hd-hex-up-5", 1147, 146.44, 12, RevRoboticsUltraPlanetaryHdHexMotor.class),
            new Motor("rev-hd-hex-up-20", 317, 529.2, 12, RevRoboticsUltraPlanetaryHdHexMotor.class),
            new Motor("rev-hd-hex-up-60", 109.5, 1534.4, 12, RevRoboticsUltraPlanetaryHdHexMotor.class),
    };

    private static final List<Motor> MOTOR_LIST;
    private static final Map<String, Motor> MOTOR_BY_ID = new HashMap<String, Motor>();

    static {
        List<Motor> list = new ArrayList<Motor>();
        for (Motor m : MOTORS) {
            list.add(m);
            MOTOR_BY_ID.put(m.id, m);
        }
        MOTOR_LIST = Collections.unmodifiableList(list);
    }

    /** Every catalog row, in the catalog's order (unmodifiable). */
    public static List<Motor> motors() {
        return MOTOR_LIST;
    }

    /** The row with this id, or null (ids are case-sensitive). */
    public static Motor motor(String id) {
        return id == null ? null : MOTOR_BY_ID.get(id);
    }

    /** Every catalog id, then {@link #SDK} and {@link #CUSTOM}: the values a motor selector accepts. */
    public static List<String> motorSelectorIds() {
        List<String> ids = new ArrayList<String>();
        for (Motor m : MOTORS) ids.add(m.id);
        ids.add(SDK);
        ids.add(CUSTOM);
        return Collections.unmodifiableList(ids);
    }

    // ------------------------------------------------------------------------------------------------ pods

    /**
     * The goBILDA odometry pods the Pinpoint driver knows ({@code GoBildaPinpointDriver.GoBildaOdometryPods}). Each
     * resolution is a verbatim copy of the driver's own constant ({@code GoBildaPinpointDriver.java:103-104} in FTC SDK
     * 12.0.0), which the SDK keeps {@code private static final float} with no getter; the copy keeps the same float
     * type, and {@code CatalogAgreementTest} pins it.
     */
    public enum Pod {
        /** goBILDA 4-Bar Odometry Pod: {@code goBILDA_4_BAR_POD}. */
        GOBILDA_4BAR("gobilda-4bar", 19.89436789f, GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD),
        /** goBILDA Swingarm Odometry Pod: {@code goBILDA_SWINGARM_POD}. */
        GOBILDA_SWINGARM("gobilda-swingarm", 13.26291192f,
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);

        /** The selector id. */
        public final String id;
        /** Encoder ticks per millimeter of pod travel, as the SDK holds it. */
        public final float ticksPerMm;
        /** The SDK enum the Pinpoint takes for this pod. */
        public final GoBildaPinpointDriver.GoBildaOdometryPods sdkPod;

        Pod(String id, float ticksPerMm, GoBildaPinpointDriver.GoBildaOdometryPods sdkPod) {
            this.id = id;
            this.ticksPerMm = ticksPerMm;
            this.sdkPod = sdkPod;
        }

        /** The pod with this id, or null. */
        public static Pod of(String id) {
            for (Pod p : values()) {
                if (p.id.equals(id)) return p;
            }
            return null;
        }
    }

    // ------------------------------------------------------------------------------------------------ SDK motor types

    /** How far an SDK motor type's {@code getTicksPerRev()} and {@code getMaxRPM()} can be trusted. */
    public enum SdkTrust {
        /** The type names one gearbox, so its ticks and free speed are exact: {@code sdk} is valid. */
        EXACT,
        /** One type for every goBILDA 5202, 5203, and 5204 ratio, fixed at one ratio's values: {@code sdk} is refused. */
        SERIES,
        /** One type for every UltraPlanetary stack; its own comment says the numbers are not exact: refused. */
        ULTRAPLANETARY,
        /** The "Unspecified Motor" default, which reports the Tetrix motor's values: refused. */
        UNSPECIFIED,
        /**
         * goBILDA 5201 series: the SDK links a series page, and nothing in it says the line had one ratio. Refused
         * until that is confirmed (design 11.1, S1).
         */
        UNSETTLED,
        /** A type this template does not know (a team's own {@code @MotorType}, or a newer SDK's): refused. */
        UNKNOWN
    }

    private static final Map<String, SdkTrust> TRUST = new HashMap<String, SdkTrust>();

    static {
        // The SDK types with one gearbox each (FTC SDK 12.0.0, com/qualcomm/hardware/motors, design 1.6).
        Class<?>[] exact = {RevRobotics20HdHexMotor.class, RevRobotics40HdHexMotor.class,
                RevRoboticsCoreHexMotor.class, NeveRest20Gearmotor.class, NeveRest40Gearmotor.class,
                NeveRest60Gearmotor.class, NeveRest3_7GearmotorV1.class, StudicaMaverickMotor.class, TetrixMotor.class,
                Matrix12vMotor.class};
        for (Class<?> c : exact) trust(c, SdkTrust.EXACT);
        trust(GoBILDA5202Series.class, SdkTrust.SERIES);
        trust(RevRoboticsUltraPlanetaryHdHexMotor.class, SdkTrust.ULTRAPLANETARY);
        trust(UnspecifiedMotor.class, SdkTrust.UNSPECIFIED);
        trust(GoBILDA5201Series.class, SdkTrust.UNSETTLED);
    }

    private static void trust(Class<?> type, SdkTrust trust) {
        String tag = tagOf(type);
        if (tag != null) TRUST.put(tag, trust);
    }

    /** How far the SDK motor type with this xmlTag can be trusted; {@link SdkTrust#UNKNOWN} for any other tag. */
    public static SdkTrust sdkTrust(String xmlTag) {
        SdkTrust t = xmlTag == null ? null : TRUST.get(xmlTag);
        return t == null ? SdkTrust.UNKNOWN : t;
    }

    /** The xmlTag of the "NeveRest 20 Gearmotor" type, which teams also pick for a NeveRest Orbital 20 (11.1, S2). */
    public static String neveRest20Tag() {
        return tagOf(NeveRest20Gearmotor.class);
    }

    /** The configuration xmlTag an SDK motor type declares in its {@code @DeviceProperties}, or null. */
    static String tagOf(Class<?> sdkType) {
        if (sdkType == null) return null;
        DeviceProperties p = sdkType.getAnnotation(DeviceProperties.class);
        return p == null ? null : p.xmlTag();
    }
}
