// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;

/** Test helper: a goBILDA Pinpoint's registers (millimeters and radians) behind the SDK's own driver. */
public final class FakePinpoint extends FakeI2c {
    public static final int READY = 1;
    public static final int CALIBRATING = 2;
    public static final int NO_X_POD = 4;

    public int firmware = 3;
    public int status = READY;
    public float xMm;
    public float yMm;
    public float headingRad;
    public float xVelMm;
    public float yVelMm;
    /** The Pinpoint still calibrates (no pose) for this many reads. */
    public int calibratingReads;
    /** After the pose is set, this many reads still give the old pose. */
    public int staleReads;
    /** Writing the X pod offset moves the pose this far in x, as a new offset can. */
    public float offsetMovesXMm;
    private int staleLeft;
    private final float[] old = new float[3];
    /** What the robot code sent: the pod offsets, the pod resolution, and the last encoder direction commands. */
    public float xPodOffsetMm = Float.NaN;
    public float yPodOffsetMm = Float.NaN;
    public float ticksPerMm = Float.NaN;
    public int directions;
    public final GoBildaPinpointDriver driver = new GoBildaPinpointDriver(client(), true);

    public void pose(double xIn, double yIn, double rad) {
        xMm = (float) (xIn * 25.4);
        yMm = (float) (yIn * 25.4);
        headingRad = (float) rad;
    }

    /** A power blip: the Pinpoint starts again at zero and forgets its settings. */
    public void restart() {
        pose(0, 0, 0);
        xPodOffsetMm = 0;
        yPodOffsetMm = 0;
        ticksPerMm = 0;
        directions = 0;
    }

    @Override
    byte[] readRegisters(int register, int count) {
        ByteBuffer b = ByteBuffer.allocate(Math.max(40, count)).order(ByteOrder.LITTLE_ENDIAN);
        if (register == 2) b.putInt(firmware);
        if (register == 18) {
            boolean stale = staleLeft > 0;
            if (stale) staleLeft--;
            boolean calibrating = calibratingReads > 0;
            if (calibrating) calibratingReads--;
            b.putInt(calibrating ? CALIBRATING : status).putInt(500).putInt(0).putInt(0)
                    .putFloat(stale ? old[0] : xMm).putFloat(stale ? old[1] : yMm).putFloat(stale ? old[2] : headingRad)
                    .putFloat(xVelMm).putFloat(yVelMm).putFloat(0);
        }
        byte[] out = new byte[count];
        System.arraycopy(b.array(), 0, out, 0, count);
        return out;
    }

    @Override
    void writeRegisters(int register, byte[] data) {
        ByteBuffer b = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN);
        if (register == 4) {
            int control = b.getInt(0);
            if ((control & 2) != 0) pose(0, 0, 0);
            if ((control & 0x3c) != 0) directions |= control;
        } else if (register == 8) {
            old[0] = xMm;
            old[1] = yMm;
            old[2] = headingRad;
            staleLeft = staleReads;
            xMm = b.getFloat(0);
        } else if (register == 9) {
            yMm = b.getFloat(0);
        } else if (register == 10) {
            headingRad = b.getFloat(0);
        } else if (register == 14) {
            ticksPerMm = b.getFloat(0);
        } else if (register == 15) {
            xPodOffsetMm = b.getFloat(0);
            xMm += offsetMovesXMm;
        } else if (register == 16) {
            yPodOffsetMm = b.getFloat(0);
        }
    }
}
