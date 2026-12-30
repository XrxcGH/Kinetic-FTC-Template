// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.sparkfun.SparkFunOTOS;

/** Test helper: a SparkFun OTOS's registers behind the SDK's own driver. */
public final class FakeOtos extends FakeI2c {
    private static final int SCALAR_LINEAR = 0x04;
    private static final int SCALAR_ANGULAR = 0x05;
    private static final int IMU_CALIBRATION = 0x06;
    private static final int RESET = 0x07;
    private static final int OFFSET = 0x10;
    private static final int STATUS = 0x1F;
    private static final int POSE = 0x20;

    private final byte[] registers = new byte[128];
    public final SparkFunOTOS driver;

    FakeOtos() {
        registers[0] = 0x5F; // the product ID
        driver = new SparkFunOTOS(client());
        driver.initialize();
    }

    /** Inches and radians, as the OTOS measures them. */
    public void pose(double xIn, double yIn, double rad) {
        put(0, xIn * 0.0254 * 32768 / 10);
        put(2, yIn * 0.0254 * 32768 / 10);
        put(4, rad * 32768 / Math.PI);
    }

    private void put(int at, double raw) {
        short v = (short) Math.round(raw);
        registers[POSE + at] = (byte) v;
        registers[POSE + at + 1] = (byte) (v >> 8);
    }

    public void status(int bits) {
        registers[STATUS] = (byte) bits;
    }

    /** The scalars and the offset's x the robot code sent, as the OTOS stores them. */
    public int linearScalar() {
        return registers[SCALAR_LINEAR];
    }

    public int angularScalar() {
        return registers[SCALAR_ANGULAR];
    }

    public int offsetX() {
        return (short) ((registers[OFFSET] & 0xff) | registers[OFFSET + 1] << 8);
    }

    /** A power blip: the OTOS starts again at zero and forgets its settings. */
    public void restart() {
        pose(0, 0, 0);
        registers[SCALAR_LINEAR] = 0;
        registers[SCALAR_ANGULAR] = 0;
        for (int i = 0; i < 6; i++) registers[OFFSET + i] = 0;
    }

    @Override
    byte[] readRegisters(int register, int count) {
        byte[] out = new byte[count];
        System.arraycopy(registers, register, out, 0, count);
        return out;
    }

    @Override
    void writeRegisters(int register, byte[] data) {
        if (register == RESET) pose(0, 0, 0);
        if (register == IMU_CALIBRATION || register == RESET) return; // done at once
        System.arraycopy(data, 0, registers, register, data.length);
    }
}
