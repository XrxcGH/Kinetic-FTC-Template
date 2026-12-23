package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.HashMap;
import java.util.Map;

/**
 * Test helper: a {@code HardwareMap} of fake motors and a fake hub IMU, so a test can build the parts that take one. It
 * looks devices up itself, because the SDK's own lookup loads a library that only a Control Hub has. A fake motor flips
 * its encoder with its direction, as the SDK's motors do.
 */
public final class FakeHardwareMap {
    private final Map<String, Object> devices = new HashMap<String, Object>();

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
    };

    /** A motor: {@link #rawTicks} and {@link #rawTicksPerS} are what the encoder counts with the direction FORWARD. */
    public static final class Motor implements InvocationHandler {
        public double rawTicks;
        public double rawTicksPerS;
        public double power;
        public DcMotorSimple.Direction direction = DcMotorSimple.Direction.FORWARD;

        private int sign() {
            return direction == DcMotorSimple.Direction.REVERSE ? -1 : 1;
        }

        @Override
        public Object invoke(Object proxy, Method method, Object[] args) {
            String name = method.getName();
            if (name.equals("getCurrentPosition")) return sign() * (int) Math.round(rawTicks);
            if (name.equals("getVelocity") && args == null) return sign() * rawTicksPerS;
            if (name.equals("getPower")) return power;
            if (name.equals("getDirection")) return direction;
            if (name.equals("setPower")) power = (Double) args[0];
            if (name.equals("setDirection")) direction = (DcMotorSimple.Direction) args[0];
            return plain(proxy, method, args);
        }
    }

    /** A hub IMU, {@link #yawRad} counterclockwise. */
    public static final class Imu implements InvocationHandler {
        public double yawRad;

        @Override
        public Object invoke(Object proxy, Method method, Object[] args) {
            if (method.getName().equals("initialize")) return true;
            if (method.getName().equals("getRobotYawPitchRollAngles")) {
                return new YawPitchRollAngles(AngleUnit.RADIANS, yawRad, 0, 0, 1);
            }
            return plain(proxy, method, args);
        }
    }

    /** Adds a motor under this configuration name. */
    public Motor motor(String name) {
        Motor m = new Motor();
        devices.put(name, device(DcMotorEx.class, m));
        return m;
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
        if (method.getReturnType() == void.class) return null;
        throw new UnsupportedOperationException("The fake device has no " + name);
    }
}