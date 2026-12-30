// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.I2cDeviceSynch;

import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;

/**
 * Test helper: an I2C device behind the SDK's own driver, so a test runs the driver code the robot runs. A subclass says
 * what the registers hold. {@link #unplugged} reads all zeros and ignores writes, as the SDK does for a device that does
 * not answer; {@link #throwing} makes every read fail with an exception.
 */
abstract class FakeI2c implements InvocationHandler {
    public boolean unplugged;
    public boolean throwing;

    abstract byte[] readRegisters(int register, int count);

    abstract void writeRegisters(int register, byte[] data);

    final I2cDeviceSynch client() {
        return (I2cDeviceSynch) Proxy.newProxyInstance(I2cDeviceSynch.class.getClassLoader(),
                new Class<?>[]{I2cDeviceSynch.class}, this);
    }

    @Override
    public final Object invoke(Object proxy, Method method, Object[] args) {
        String name = method.getName();
        if (name.equals("read") && args.length == 2) return read((Integer) args[0], (Integer) args[1]);
        if (name.equals("read8") && args.length == 1) return read((Integer) args[0], 1)[0];
        if (name.startsWith("write") && args.length >= 2) {
            byte[] data = args[1] instanceof byte[] ? (byte[]) args[1] : new byte[]{((Integer) args[1]).byteValue()};
            if (!unplugged) writeRegisters((Integer) args[0], data);
            return null;
        }
        if (name.equals("hashCode")) return System.identityHashCode(proxy);
        if (name.equals("equals")) return proxy == args[0];
        if (method.getReturnType() == boolean.class) return false;
        if (method.getReturnType() == int.class) return 0;
        return null;
    }

    private byte[] read(int register, int count) {
        if (throwing) throw new IllegalStateException("the I2C read failed");
        return unplugged ? new byte[count] : readRegisters(register, count);
    }
}
