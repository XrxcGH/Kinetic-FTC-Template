// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.usb.RobotArmingStateNotifier;

import org.firstinspires.ftc.teamcode.Robot;

import java.util.List;
import java.util.Set;

/**
 * Reads everything on one hub at once, and knows whether the hub answered. When a hub loses power or its cable comes
 * loose, the SDK does not say so to the code that asks: every encoder reads 0, every speed 0, and every switch false. A
 * lift would then believe that it is at the bottom, on its switch.
 *
 * <pre>
 *   HubReads[] hubs = HubReads.open(hardwareMap);   // Robot, at INIT
 *   for (HubReads h : hubs) h.read();               // Robot, once per loop, before anything reads a sensor
 *   HubReads hub = HubReads.of(motor);              // a part, when it is built: the hub this motor is plugged into
 *   double ticks = hub.orNaN(motor.getCurrentPosition());   // "not a number" while the hub does not answer
 * </pre>
 *
 * <p>The answer comes from the bulk data itself ({@code BulkData.isFake()}), because those are the same numbers the
 * motors and switches give. {@code LynxModule.isNotResponding()} is not used: any later answer of the hub clears it, also
 * in the middle of a loop, while the zeros of the failed read are still there.
 *
 * <p>Without Robot (your own OpMode that builds a Lift, for example) no hub is open here, and every read counts as good.
 */
public final class HubReads implements Robot.Hub {
    /** One bulk read of a hub. */
    public interface Source {
        /** Reads the whole hub now; false when it did not answer. */
        boolean read();
    }

    /** For a device on none of the open hubs. */
    private static final HubReads UNKNOWN = new HubReads("", "", null);
    private static HubReads[] open = new HubReads[0];

    private final String name;
    private final String connection;
    private final Source source;
    private boolean answers = true;

    /** A hub by its name for the Driver Station and its {@code getConnectionInfo()} (tests pass their own source). */
    public HubReads(String name, String connection, Source source) {
        this.name = name;
        this.connection = connection;
        this.source = source;
    }

    /** Every hub of this robot, with bulk reads on, read once. */
    public static HubReads[] open(HardwareMap hardwareMap) {
        List<LynxModule> modules = hardwareMap.getAll(LynxModule.class);
        HubReads[] hubs = new HubReads[modules.size()];
        for (int i = 0; i < hubs.length; i++) {
            final LynxModule module = modules.get(i);
            module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            Set<String> names = hardwareMap.getNamesOf(module);
            String connection = module.getConnectionInfo();
            hubs[i] = new HubReads(names.isEmpty() ? connection : names.iterator().next(), connection, new Source() {
                @Override
                public boolean read() {
                    // this one read also fills the cache that every motor and switch of the hub answers from
                    return isReal(module.getBulkData().isFake(), module.getArmingState());
                }
            });
        }
        return open(hubs);
    }

    /**
     * Whether a bulk read has numbers from the hub. A read that failed is a fake one, all zeros. After the hub's USB cable
     * came out, the SDK plays a hub that answers 0, and that hub is not armed.
     */
    static boolean isReal(boolean fake, RobotArmingStateNotifier.ARMINGSTATE state) {
        return !fake && state == RobotArmingStateNotifier.ARMINGSTATE.ARMED;
    }

    /** Makes these the robot's hubs, and reads each one once. */
    public static HubReads[] open(HubReads... hubs) {
        open = hubs;
        for (HubReads h : hubs) h.read();
        return hubs;
    }

    /** At the end of the OpMode: nobody reads the hubs any more, so what the last read said means nothing. */
    public static void close() {
        open = new HubReads[0];
    }

    /** The hub this device is plugged into. */
    public static HubReads of(HardwareDevice device) {
        if (open.length == 0) return UNKNOWN;
        String at = device.getConnectionInfo(); // the hub's own text, then "; port 2"
        for (HubReads h : open) if (at.startsWith(h.connection + ";")) return h;
        return UNKNOWN;
    }

    @Override
    public void read() {
        if (source != null) answers = source.read();
    }

    /** False while the last read failed: the numbers of its devices are then made up. */
    @Override
    public boolean answers() {
        return answers;
    }

    @Override
    public String name() {
        return name;
    }

    /** {@code value} read from a device of this hub, or "not a number" while the hub does not answer. */
    public double orNaN(double value) {
        return answers ? value : Double.NaN;
    }
}