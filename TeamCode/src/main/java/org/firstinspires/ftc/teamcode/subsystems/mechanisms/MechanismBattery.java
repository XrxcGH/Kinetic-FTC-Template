// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import com.kinetic.auto.KineticCommands;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.List;

/**
 * The battery voltage for the mechanisms' hardware IO: the lowest positive reading among the hubs' voltage sensors
 * (the battery sags most at the busiest hub), read at most every {@link #READ_EVERY_S} seconds and kept between reads,
 * because each hub's voltage is a separate bus read that is not part of the bulk cache.
 */
final class MechanismBattery {
    /** Reads are at least this far apart (the spacing Kinetic's generated mechanism code uses). */
    static final double READ_EVERY_S = 0.1;
    /** The volts assumed before the first good reading (Kinetic's mechanism controller assumes the same). */
    static final double NOMINAL_VOLTS = 12.0;

    private final List<VoltageSensor> sensors;
    private double volts = Double.NaN;
    private double readAtS = Double.NEGATIVE_INFINITY;

    MechanismBattery(HardwareMap hardwareMap) {
        sensors = hardwareMap.getAll(VoltageSensor.class);
    }

    /** The battery volts, or NaN before the first good reading. */
    double volts() {
        double now = KineticCommands.nowS();
        if (now - readAtS >= READ_EVERY_S) {
            readAtS = now;
            double lowest = Double.NaN;
            for (VoltageSensor sensor : sensors) {
                double v = sensor.getVoltage();
                if (v > 0 && (Double.isNaN(lowest) || v < lowest)) lowest = v;
            }
            if (!Double.isNaN(lowest)) volts = lowest;
        }
        return volts;
    }

    /** {@code v} when it is a usable reading, else {@link #NOMINAL_VOLTS}. */
    static double orNominal(double v) {
        return v > 0 && !Double.isInfinite(v) ? v : NOMINAL_VOLTS;
    }

    /** {@code v} clamped to ±limit (NaN becomes 0). */
    static double clamp(double v, double limit) {
        if (Double.isNaN(v)) return 0;
        double l = Math.abs(limit);
        return Math.max(-l, Math.min(l, v));
    }
}
