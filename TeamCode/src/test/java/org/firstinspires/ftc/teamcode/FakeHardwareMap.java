// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.SortedSet;
import java.util.TreeSet;

/**
 * Test helper: a {@code HardwareMap} of fake devices, so a test can build the parts that take one, or a whole robot. It
 * looks devices up itself, because the SDK's own lookup loads a library that only a Control Hub has. A fake motor flips
 * its encoder with its direction, as the SDK's motors do.
 */
public final class FakeHardwareMap {
    /** The connection of the hub that every fake device is plugged into. */
    public static final String HUB = "a fake hub; module 2";

    private final Map<String, Object> devices = new LinkedHashMap<String, Object>();

    public final HardwareMap map = new HardwareMap(null, null) {
        @Override
        public <T> T get(Class<? extends T> type, String name) {
            T device = tryGet(type, name);
            if (device == null) throw new IllegalArgumentException("No " + type.getSimpleName() + " named " + name);
            return device;
        }

        @Override
        public <T> T tryGet(Class<? extends T> type, String name) {
            Object device = devices.get(name);
            return type.isInstance(device) ? type.cast(device) : null;
        }

        @Override
        public <T> List<T> getAll(Class<? extends T> type) {
            List<T> out = new ArrayList<T>();
            for (Object device : devices.values()) if (type.isInstance(device)) out.add(type.cast(device));
            return out;
        }

        @Override
        public SortedSet<String> getAllNames(Class<? extends HardwareDevice> type) {
            SortedSet<String> out = new TreeSet<String>();
            for (Map.Entry<String, Object> e : devices.entrySet()) {
                if (type.isInstance(e.getValue())) out.add(e.getKey());
            }
            return out;
        }

        @Override
        public Set<String> getNamesOf(HardwareDevice device) {
            Set<String> out = new TreeSet<String>();
            for (Map.Entry<String, Object> e : devices.entrySet()) if (e.getValue() == device) out.add(e.getKey());
            return out;
        }
    };

    /** A motor: {@link #rawTicks} and {@link #rawTicksPerS} are what the encoder counts with the direction FORWARD. */
    public static final class Motor implements InvocationHandler {
        public double rawTicks;
        public double rawTicksPerS;
        public double power;
        /** Every read of the encoder throws. */
        public boolean throwing;
        public DcMotorSimple.Direction direction = DcMotorSimple.Direction.FORWARD;
        /** Null until the code sets them. */
        public DcMotor.ZeroPowerBehavior zeroPower;
        public DcMotor.RunMode mode;

        private int sign() {
            return direction == DcMotorSimple.Direction.REVERSE ? -1 : 1;
        }

        @Override
        public Object invoke(Object proxy, Method method, Object[] args) {
            String name = method.getName();
            if (throwing && (name.equals("getCurrentPosition") || name.equals("getVelocity"))) {
                throw new IllegalStateException("broken on purpose");
            }
            if (name.equals("getCurrentPosition")) return sign() * (int) Math.round(rawTicks);
            if (name.equals("getVelocity") && args == null) return sign() * rawTicksPerS;
            if (name.equals("getPower")) return power;
            if (name.equals("getDirection")) return direction;
            if (name.equals("setPower")) power = (Double) args[0];
            if (name.equals("setDirection")) direction = (DcMotorSimple.Direction) args[0];
            if (name.equals("setZeroPowerBehavior")) zeroPower = (DcMotor.ZeroPowerBehavior) args[0];
            if (name.equals("setMode")) mode = (DcMotor.RunMode) args[0];
            return plain(proxy, method, args);
        }
    }

    /** A hub IMU, {@link #yawRad} counterclockwise. */
    public static final class Imu implements InvocationHandler {
        public double yawRad;
        /** Reads fail: the SDK then gives zeros, with an acquisition time of 0. */
        public boolean failing;

        @Override
        public Object invoke(Object proxy, Method method, Object[] args) {
            if (method.getName().equals("initialize")) return true;
            if (method.getName().equals("getRobotYawPitchRollAngles")) {
                return new YawPitchRollAngles(AngleUnit.RADIANS, failing ? 0 : yawRad, 0, 0, failing ? 0 : 1);
            }
            return plain(proxy, method, args);
        }
    }

    /** A servo: {@link #position} is what it was sent last. */
    public static final class FakeServo implements InvocationHandler {
        public double position = Double.NaN;
        public Servo.Direction direction = Servo.Direction.FORWARD;

        @Override
        public Object invoke(Object proxy, Method method, Object[] args) {
            if (method.getName().equals("setPosition")) position = (Double) args[0];
            if (method.getName().equals("setDirection")) direction = (Servo.Direction) args[0];
            return plain(proxy, method, args);
        }
    }

    /** A continuous servo. */
    public static final class FakeCrServo implements InvocationHandler {
        public double power;
        public DcMotorSimple.Direction direction = DcMotorSimple.Direction.FORWARD;

        @Override
        public Object invoke(Object proxy, Method method, Object[] args) {
            if (method.getName().equals("setPower")) power = (Double) args[0];
            if (method.getName().equals("setDirection")) direction = (DcMotorSimple.Direction) args[0];
            return plain(proxy, method, args);
        }
    }

    /** Adds a continuous servo under this configuration name. */
    public FakeCrServo crServo(String name) {
        FakeCrServo servo = new FakeCrServo();
        devices.put(name, device(CRServo.class, servo));
        return servo;
    }

    /** Adds a servo under this configuration name. */
    public FakeServo servo(String name) {
        FakeServo servo = new FakeServo();
        devices.put(name, device(Servo.class, servo));
        return servo;
    }

    /** A digital input, such as a limit switch: {@link #state} is what it reads. */
    public static final class Input implements InvocationHandler {
        public boolean state;
        /** The hub it is plugged into. */
        public String hub = HUB;

        @Override
        public Object invoke(Object proxy, Method method, Object[] args) {
            if (method.getName().equals("getConnectionInfo")) return hub + "; port 0";
            return method.getName().equals("getState") ? (Object) state : plain(proxy, method, args);
        }
    }

    /** Adds a device that the test made itself. */
    public void add(String name, HardwareDevice device) {
        devices.put(name, device);
    }

    /** Adds a digital input under this configuration name. */
    public Input input(String name) {
        Input input = new Input();
        devices.put(name, device(DigitalChannel.class, input));
        return input;
    }

    /** Adds a hub's voltage sensor that reads this many volts. */
    public void battery(double volts) {
        battery("Control Hub", volts);
    }

    /** Adds another hub's voltage sensor. */
    public void battery(String hub, final double volts) {
        devices.put(hub, device(VoltageSensor.class, new InvocationHandler() {
            @Override
            public Object invoke(Object proxy, Method method, Object[] args) {
                return method.getName().equals("getVoltage") ? (Object) volts : plain(proxy, method, args);
            }
        }));
    }

    /** Adds a Pinpoint (the SDK's own driver on a fake I2C bus) under this configuration name. */
    public FakePinpoint pinpoint(String name) {
        FakePinpoint fake = new FakePinpoint();
        devices.put(name, fake.driver);
        return fake;
    }

    /** Adds an OTOS (the SDK's own driver on a fake I2C bus) under this configuration name. */
    public FakeOtos otos(String name) {
        FakeOtos fake = new FakeOtos();
        devices.put(name, fake.driver);
        return fake;
    }

    /** Adds a motor under this configuration name. */
    public Motor motor(String name) {
        Motor m = new Motor();
        devices.put(name, device(DcMotorEx.class, m));
        return m;
    }

    /** The fake motor with this name, or a new one: a dead wheel can be plugged into a drive motor's port. */
    public Motor motorOrNew(String name) {
        Object device = devices.get(name);
        if (device != null && Proxy.isProxyClass(device.getClass())
                && Proxy.getInvocationHandler(device) instanceof Motor) {
            return (Motor) Proxy.getInvocationHandler(device);
        }
        return motor(name);
    }

    /** Adds a hub IMU under this configuration name. */
    public Imu imu(String name) {
        Imu imu = new Imu();
        devices.put(name, device(IMU.class, imu));
        return imu;
    }

    private static Object device(Class<?> type, InvocationHandler handler) {
        return Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[]{type}, handler);
    }

    /** Object's own methods, and nothing for every other call with no result. */
    private static Object plain(Object proxy, Method method, Object[] args) {
        String name = method.getName();
        if (name.equals("equals")) return proxy == args[0];
        if (name.equals("hashCode")) return System.identityHashCode(proxy);
        if (name.equals("toString") || name.equals("getDeviceName")) return "fake device";
        if (name.equals("getConnectionInfo")) return HUB + "; port 0";
        if (method.getReturnType() == void.class) return null;
        throw new UnsupportedOperationException("The fake device has no " + name);
    }
}