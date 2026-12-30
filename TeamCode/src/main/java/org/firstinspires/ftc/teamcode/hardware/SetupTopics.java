// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.hardware;

import com.kinetic.Kinetic;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * The resolved selection as Kinetic topics, so the app reads what {@code auto} and a ticks field of 0 run as, and
 * keeps the last resolution when the robot is off. One topic per selector and one per
 * derivable ticks field, each named {@code Setup/<target id>}:
 * <ul>
 *   <li>a selector's resolved id, never {@code auto} (for example {@code Setup/Localizer.TYPE} = "pinpoint"); a
 *       selector whose id is not valid publishes nothing, since validation reports it;</li>
 *   <li>a ticks field's resolved number ({@link Resolved}: the typed value when it is not 0, else the derived one; 0
 *       when nothing could be derived, which validation reports).</li>
 * </ul>
 * The selectors are the ones with a constant today: {@code Setup.DRIVE_MOTOR}, {@code Setup.ODOMETRY_POD},
 * {@code Localizer.TYPE}, and {@code Vision.BACKEND}. {@code Setup.LEDS} and each {@code Mechanisms.<Name>.MOTOR} join
 * when their constants do (each is a {@link HardwareSelection.Choice} already, named by its constant).
 *
 * <p>{@link #publish()} sends every topic (once, after the setup report is built). The selection is resolved once per
 * INIT, so its ids do not change until the next INIT; a ticks field read live may, so {@link #update()} (once per
 * loop) sends a ticks topic again when its value changed. No allocation in {@link #update()}.
 */
public final class SetupTopics {
    /** Every topic's name starts with this, then the target id. */
    public static final String PREFIX = "Setup/";

    /** Where the topics go: Kinetic's own {@code put} calls ({@link #KINETIC}); tests record them. */
    public interface Sink {
        void put(String name, String value);

        void put(String name, double value);
    }

    /** Publishes through {@code Kinetic.put}, which never throws and does nothing in competition mode. */
    public static final Sink KINETIC = new Sink() {
        @Override
        public void put(String name, String value) {
            Kinetic.put(name, value);
        }

        @Override
        public void put(String name, double value) {
            Kinetic.put(name, value);
        }
    };

    // The derivable ticks fields, in Resolved.values()'s order (each topic name built once).
    private static final String[] TICKS_TOPICS = {
            PREFIX + "Drive.TICKS_PER_REV",
            PREFIX + "Localizer.PINPOINT_POD_TICKS_PER_MM",
            PREFIX + "Localizer.DEAD_WHEEL_TICKS_PER_IN",
            PREFIX + "Mechanisms.Lift.TICKS_PER_IN",
            PREFIX + "Mechanisms.Arm.TICKS_PER_DEG",
            PREFIX + "Mechanisms.Turret.TICKS_PER_DEG",
            PREFIX + "Mechanisms.Flywheel.TICKS_PER_REV",
    };

    private final Resolved resolved;
    private final Sink sink;
    private final String[] selectorTopics;
    private final String[] selectorIds;
    private final double[] published = new double[TICKS_TOPICS.length];

    /** The topics of this report's selection, with these typed fields, sent to this sink. */
    public SetupTopics(SetupReport report, Resolved.Typed typed, Sink sink) {
        if (report == null) throw new IllegalArgumentException("SetupTopics needs the setup report");
        HardwareSelection s = report.selection();
        resolved = new Resolved(Derived.of(s, report.inventory()), typed == null ? Resolved.Typed.CONSTANTS : typed);
        this.sink = sink == null ? KINETIC : sink;
        List<String> topics = new ArrayList<String>();
        List<String> ids = new ArrayList<String>();
        addSelector(s.driveMotor(), s.driveMotor().known() ? s.driveMotor().value.id : null, topics, ids);
        addSelector(s.pod(), s.pod().known() ? s.pod().value.id : null, topics, ids);
        addSelector(s.odometry(), s.odometry().known() ? s.odometry().value.id : null, topics, ids);
        addSelector(s.vision(), s.vision().known() ? s.vision().value.id : null, topics, ids);
        selectorTopics = topics.toArray(new String[0]);
        selectorIds = ids.toArray(new String[0]);
    }

    /** The topics of this report's selection, with the live {@code RobotConstants} fields, sent to Kinetic. */
    public static SetupTopics of(SetupReport report) {
        return new SetupTopics(report, Resolved.Typed.CONSTANTS, KINETIC);
    }

    /** Sends every topic. */
    public void publish() {
        for (int i = 0; i < selectorTopics.length; i++) sink.put(selectorTopics[i], selectorIds[i]);
        for (int i = 0; i < TICKS_TOPICS.length; i++) {
            published[i] = ticks(i);
            sink.put(TICKS_TOPICS[i], published[i]);
        }
    }

    /** Sends each ticks topic whose resolved value changed since it was last sent (a field tuned live). */
    public void update() {
        for (int i = 0; i < TICKS_TOPICS.length; i++) {
            double v = ticks(i);
            if (Double.doubleToLongBits(v) == Double.doubleToLongBits(published[i])) continue;
            published[i] = v;
            sink.put(TICKS_TOPICS[i], v);
        }
    }

    /** Every topic name, selectors first, in the order {@link #publish()} sends them. */
    public List<String> names() {
        List<String> out = new ArrayList<String>();
        Collections.addAll(out, selectorTopics);
        Collections.addAll(out, TICKS_TOPICS);
        return out;
    }

    private double ticks(int i) {
        switch (i) {
            case 0:
                return resolved.driveTicksPerRev();
            case 1:
                return resolved.pinpointPodTicksPerMm();
            case 2:
                return resolved.deadWheelTicksPerIn();
            case 3:
                return resolved.liftTicksPerIn();
            case 4:
                return resolved.armTicksPerDeg();
            case 5:
                return resolved.turretTicksPerDeg();
            default:
                return resolved.flywheelTicksPerRev();
        }
    }

    private static void addSelector(HardwareSelection.Choice<?> c, String id, List<String> topics, List<String> ids) {
        if (id == null || HardwareSelection.AUTO.equals(id)) return;
        topics.add(PREFIX + c.constant);
        ids.add(id);
    }
}
