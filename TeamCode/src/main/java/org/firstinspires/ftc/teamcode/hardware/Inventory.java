// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.configuration.annotations.DeviceProperties;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import java.util.Collections;
import java.util.HashMap;
import java.util.Map;
import java.util.SortedSet;
import java.util.TreeSet;

/**
 * What the robot's active configuration has: the configured names by SDK device type, and each motor's configured
 * motor type. It is the only part of the hardware package that touches the SDK's {@link HardwareMap}; everything that
 * reads it is pure, so unit tests build an inventory by hand with {@link #builder()}.
 *
 * <p>{@link #of(HardwareMap)} opens only motors and servos ({@code getAll}, which initializes each match). Every other
 * device is listed by name with {@code getAllNames}, which opens nothing, so listing the configuration initializes no
 * I2C device the robot does not use and, in Kinetic's simulator, fires no "not simulated yet" notice for one. A
 * servo's configuration type is not recorded: {@code ServoImplEx} does not expose it.
 */
public final class Inventory {
    /** A configured motor's SDK type, as the Robot Controller configuration chose it. */
    public static final class MotorType {
        /** The configuration xmlTag, for example {@code RevRobotics20HDHexMotor}. */
        public final String xmlTag;
        /** The type's display name, for example "GoBILDA 5202/3/4 series". */
        public final String name;
        /** The SDK's encoder counts per output turn for this type. */
        public final double ticksPerRev;
        /** The SDK's free speed for this type, in rpm. */
        public final double maxRpm;

        public MotorType(String xmlTag, String name, double ticksPerRev, double maxRpm) {
            this.xmlTag = xmlTag;
            this.name = name;
            this.ticksPerRev = ticksPerRev;
            this.maxRpm = maxRpm;
        }

        /** A configured motor's type, read through the SDK. */
        static MotorType of(MotorConfigurationType type) {
            if (type == null) return null;
            return new MotorType(type.getXmlTag(), type.getName(), type.getTicksPerRev(), type.getMaxRPM());
        }

        /**
         * The type an SDK motor class declares in its {@code @MotorType} and {@code @DeviceProperties} annotations,
         * for example {@code RevRobotics20HdHexMotor.class}: what a motor configured as that type reports. Tests use
         * it to configure a fake motor with the SDK's own numbers.
         *
         * @throws IllegalArgumentException when the class has no {@code @MotorType}
         */
        public static MotorType ofSdkClass(Class<?> sdkType) {
            com.qualcomm.robotcore.hardware.configuration.annotations.MotorType m = sdkType.getAnnotation(
                    com.qualcomm.robotcore.hardware.configuration.annotations.MotorType.class);
            DeviceProperties p = sdkType.getAnnotation(DeviceProperties.class);
            if (m == null || p == null) {
                throw new IllegalArgumentException(sdkType.getName() + " is not an SDK motor type.");
            }
            return new MotorType(p.xmlTag(), p.name(), m.ticksPerRev(), m.maxRPM());
        }

        /** The name to print: the display name, or the xmlTag when the name is an unresolved Android resource. */
        public String label() {
            return name == null || name.isEmpty() || name.startsWith("@") ? xmlTag : name;
        }

        @Override
        public String toString() {
            return label();
        }
    }

    private final SortedSet<String> motors;
    private final Map<String, MotorType> motorTypes;
    private final SortedSet<String> servos;
    private final SortedSet<String> pinpoints;
    private final SortedSet<String> otos;
    private final SortedSet<String> imus;
    private final SortedSet<String> limelights;
    private final SortedSet<String> webcams;
    private final SortedSet<String> blinkins;

    private Inventory(Builder b) {
        motors = Collections.unmodifiableSortedSet(new TreeSet<String>(b.motors));
        motorTypes = Collections.unmodifiableMap(new HashMap<String, MotorType>(b.motorTypes));
        servos = Collections.unmodifiableSortedSet(new TreeSet<String>(b.servos));
        pinpoints = Collections.unmodifiableSortedSet(new TreeSet<String>(b.pinpoints));
        otos = Collections.unmodifiableSortedSet(new TreeSet<String>(b.otos));
        imus = Collections.unmodifiableSortedSet(new TreeSet<String>(b.imus));
        limelights = Collections.unmodifiableSortedSet(new TreeSet<String>(b.limelights));
        webcams = Collections.unmodifiableSortedSet(new TreeSet<String>(b.webcams));
        blinkins = Collections.unmodifiableSortedSet(new TreeSet<String>(b.blinkins));
    }

    /** An inventory with nothing configured. */
    public static Inventory empty() {
        return builder().build();
    }

    /** A builder for an inventory, for unit tests and fakes. */
    public static Builder builder() {
        return new Builder();
    }

    /**
     * The active configuration of this hardware map. Motors and servos are listed with {@code getAll} and
     * {@code getNamesOf}; the Pinpoint, OTOS, IMU, Limelight, webcam, and Blinkin with {@code getAllNames}, which
     * opens no device. Call it once, at INIT.
     */
    public static Inventory of(HardwareMap hardwareMap) {
        Builder b = builder();
        for (DcMotor m : hardwareMap.getAll(DcMotor.class)) {
            MotorType type;
            try {
                type = MotorType.of(m.getMotorType());
            } catch (RuntimeException e) {
                type = null;
            }
            for (String name : hardwareMap.getNamesOf(m)) b.motor(name, type);
        }
        for (Servo s : hardwareMap.getAll(Servo.class)) {
            for (String name : hardwareMap.getNamesOf(s)) b.servo(name);
        }
        b.pinpoints.addAll(hardwareMap.getAllNames(GoBildaPinpointDriver.class));
        b.otos.addAll(hardwareMap.getAllNames(SparkFunOTOS.class));
        b.imus.addAll(hardwareMap.getAllNames(IMU.class));
        b.limelights.addAll(hardwareMap.getAllNames(Limelight3A.class));
        b.webcams.addAll(hardwareMap.getAllNames(WebcamName.class));
        b.blinkins.addAll(hardwareMap.getAllNames(RevBlinkinLedDriver.class));
        return b.build();
    }

    /** Configured motor names (every {@code DcMotor}, including dead-wheel encoder ports), sorted. */
    public SortedSet<String> motors() {
        return motors;
    }

    /** Whether a motor is configured under this name. */
    public boolean hasMotor(String name) {
        return motors.contains(name);
    }

    /** The configured type of the motor with this name, or null when it is not configured or has no type. */
    public MotorType motorType(String name) {
        return motorTypes.get(name);
    }

    /** Configured servo names, sorted. */
    public SortedSet<String> servos() {
        return servos;
    }

    /** Configured goBILDA Pinpoint names, sorted. */
    public SortedSet<String> pinpoints() {
        return pinpoints;
    }

    /** Configured SparkFun OTOS names, sorted. */
    public SortedSet<String> otos() {
        return otos;
    }

    /** Configured IMU names (the hub IMU and any other device the SDK lists as an {@code IMU}), sorted. */
    public SortedSet<String> imus() {
        return imus;
    }

    /** Configured Limelight 3A names, sorted. */
    public SortedSet<String> limelights() {
        return limelights;
    }

    /** Configured webcam names, sorted. */
    public SortedSet<String> webcams() {
        return webcams;
    }

    /** Configured REV Blinkin names, sorted. */
    public SortedSet<String> blinkins() {
        return blinkins;
    }

    /** Builds an {@link Inventory}. */
    public static final class Builder {
        private final SortedSet<String> motors = new TreeSet<String>();
        private final Map<String, MotorType> motorTypes = new HashMap<String, MotorType>();
        private final SortedSet<String> servos = new TreeSet<String>();
        private final SortedSet<String> pinpoints = new TreeSet<String>();
        private final SortedSet<String> otos = new TreeSet<String>();
        private final SortedSet<String> imus = new TreeSet<String>();
        private final SortedSet<String> limelights = new TreeSet<String>();
        private final SortedSet<String> webcams = new TreeSet<String>();
        private final SortedSet<String> blinkins = new TreeSet<String>();

        private Builder() {
        }

        /** A motor with this configured type (null for none). */
        public Builder motor(String name, MotorType type) {
            motors.add(name);
            if (type != null) motorTypes.put(name, type);
            return this;
        }

        /** Motors with one configured type. */
        public Builder motors(MotorType type, String... names) {
            for (String n : names) motor(n, type);
            return this;
        }

        public Builder servo(String name) {
            servos.add(name);
            return this;
        }

        public Builder pinpoint(String name) {
            pinpoints.add(name);
            return this;
        }

        public Builder otos(String name) {
            otos.add(name);
            return this;
        }

        public Builder imu(String name) {
            imus.add(name);
            return this;
        }

        public Builder limelight(String name) {
            limelights.add(name);
            return this;
        }

        public Builder webcam(String name) {
            webcams.add(name);
            return this;
        }

        public Builder blinkin(String name) {
            blinkins.add(name);
            return this;
        }

        public Inventory build() {
            return new Inventory(this);
        }
    }
}
