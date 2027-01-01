// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.hardware;

import org.firstinspires.ftc.teamcode.RobotConstants;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Map;

/**
 * The resolved {@link HardwareSelection}, its {@link HardwareValidation} problems, and the "Setup" section of the INIT
 * report, built once at INIT by {@code Robot.HardwareParts} (after the saved tunables apply, before any part is built)
 * and written to the Driver Station by the OpModes. Pure, so tests build one from any inputs and a fake inventory.
 *
 * <p>Each line is one Driver Station line, built once (no allocation per loop):
 * <pre>
 *   Setup:
 *     drivetrain: mecanum (project)
 *     drive motor: gobilda-5203-312 (typed; datasheet) 537.7 ticks/rev, 312 rpm
 *     wheel: 4.094 in (typed) 41.81 ticks/in, 66.88 in/s max (project: 66.88 in/s, estimated)
 *     odometry: pinpoint (typed) pod gobilda-4bar 19.89 ticks/mm (SDK pod, field is 0)
 *     heading: pinpoint (the localizer's own)
 *     vision: off (Vision.ENABLED = false)
 *     info: Drive kV is 0 in kinetic.project.json; ...
 * </pre>
 * The problem lines are the drive's, the odometry's, vision's, and the gamepad bindings'. The mechanisms' rows (ticks,
 * kV seeds, and speeds) are left out: RobotConstants has no motor choice for a mechanism, only its measured
 * numbers. A device's status (for example the Pinpoint's) is not here: the device must be built first, so the OpModes add
 * a "Device status" section after the build.
 */
public final class SetupReport {
    /** The Kinetic log source of the report's one log entry. */
    public static final String LOG_SOURCE = "Setup";
    /** The first line. */
    public static final String HEADER = "Setup:";
    private static final String INDENT = "  ";
    /** Where the project's values come from when kinetic.project.json is not on the robot. */
    private static final String DEFAULT = "default";

    private final HardwareSelection selection;
    private final Inventory inventory;
    private final List<HardwareValidation.Problem> problems;
    private final String[] lines;
    private final Resolved resolved;

    private SetupReport(HardwareSelection selection, Inventory inventory, String clawLine, Map<String, String> names) {
        this.selection = selection;
        this.inventory = inventory;
        problems = HardwareValidation.check(selection, inventory, names);
        List<String> out = new ArrayList<String>();
        out.add(HEADER);
        Derived d = Derived.of(selection, inventory);
        resolved = Resolved.fromConstants(d);
        HardwareSelection.Inputs in = selection.inputs();
        addDrive(d, in, out);
        addOdometry(d, in, out);
        addVision(in, out);
        for (HardwareValidation.Problem p : problems) {
            // the light has no "Mechanisms off" line, so its name clash shows here
            if (shown(p.part) || p.nameClash && p.part == HardwareValidation.Part.LEDS) out.add(INDENT + p);
        }
        if (clawLine != null) out.add(INDENT + HardwareValidation.Level.INFO.label + ": " + clawLine);
        lines = out.toArray(new String[0]);
    }

    /**
     * Validates this selection on this configuration and builds the report's lines.
     *
     * @param clawLine the claw servo's pulse-range line ({@code Claw.pwmRangeReport}), or null for none
     */
    public static SetupReport build(HardwareSelection selection, Inventory inventory, String clawLine) {
        return build(selection, inventory, clawLine, Collections.<String, String>emptyMap());
    }

    /** As {@link #build}, with some RobotConstants.Hardware constants holding other names (for tests). */
    public static SetupReport build(HardwareSelection selection, Inventory inventory, String clawLine,
            Map<String, String> renamed) {
        if (selection == null) throw new IllegalArgumentException("SetupReport needs a selection");
        Map<String, String> names = HardwareValidation.hardwareNames();
        names.putAll(renamed);
        return new SetupReport(selection, inventory == null ? Inventory.empty() : inventory, clawLine, names);
    }

    /** The selection the report describes. */
    public HardwareSelection selection() {
        return selection;
    }

    /** The configuration it was checked against. */
    public Inventory inventory() {
        return inventory;
    }

    /**
     * The ticks the robot's parts use: the live {@code RobotConstants} fields, and this selection's derived values for
     * a field of 0. {@code Robot.HardwareParts} passes it to the drive and the localizer.
     */
    public Resolved resolved() {
        return resolved;
    }

    /** Every problem {@link HardwareValidation#check} found, in its order (unmodifiable). */
    public List<HardwareValidation.Problem> problems() {
        return problems;
    }

    /** How many lines the report has. */
    public int lineCount() {
        return lines.length;
    }

    /** One line of the report, from 0. */
    public String line(int i) {
        return lines[i];
    }

    /** Every line, in order (a copy). */
    public List<String> lines() {
        List<String> out = new ArrayList<String>(lines.length);
        Collections.addAll(out, lines);
        return out;
    }

    /** The whole report as one text, one line each, for the Kinetic log. */
    public String text() {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < lines.length; i++) {
            if (i > 0) sb.append('\n');
            sb.append(lines[i]);
        }
        return sb.toString();
    }

    /**
     * Throws one exception whose message lists every drive and localizer error, so INIT stops with the whole list
     * instead of the SDK's first missing device. Does nothing when there is none.
     *
     * @throws IllegalStateException when any problem stops INIT
     */
    public void requireDriveReady() {
        HardwareValidation.requireDriveReady(problems);
    }

    // ------------------------------------------------------------------------------------------------ lines

    /** The parts whose problems the report shows (a mechanism's reason shows on the Mechanisms off line). */
    private static boolean shown(HardwareValidation.Part part) {
        return part == HardwareValidation.Part.DRIVE || part == HardwareValidation.Part.ODOMETRY
                || part == HardwareValidation.Part.VISION || part == HardwareValidation.Part.CONTROLS;
    }

    private void addDrive(Derived d, HardwareSelection.Inputs in, List<String> out) {
        HardwareSelection.Choice<HardwareSelection.Drivetrain> dt = selection.drivetrain();
        out.add(INDENT + "drivetrain: " + dt.raw + " (" + (in.projectMissing ? DEFAULT : dt.source.label) + ")");

        HardwareSelection.Choice<HardwareSelection.MotorChoice> motor = selection.driveMotor();
        Derived.MotorFacts facts = d.driveMotor();
        StringBuilder m = new StringBuilder(INDENT + "drive motor: " + motor.raw + " (" + motor.source.label);
        if (facts.known()) {
            m.append("; ").append(facts.origin.label);
            if (facts.origin == Derived.Origin.SDK) {
                Inventory.MotorType t = inventory.motorType(RobotConstants.Hardware.FRONT_LEFT);
                if (t != null) m.append(' ').append(t.label());
            }
            m.append(") ").append(HardwareValidation.num(facts.countsPerRev)).append(" ticks/rev, ")
                    .append(HardwareValidation.num(facts.freeRpm)).append(" rpm");
        } else {
            m.append(") Drive.TICKS_PER_REV ").append(HardwareValidation.num(in.driveTicksPerRev));
        }
        out.add(m.toString());

        // The ticks the drive uses: the typed field while it is not 0, else the motor's.
        double ticksPerRev = in.driveTicksPerRev != 0 ? in.driveTicksPerRev : d.driveTicksPerRev();
        StringBuilder w = new StringBuilder(INDENT + "wheel: " + HardwareValidation.num(in.wheelDiameterIn)
                + " in (typed)");
        if (usable(ticksPerRev) && usable(in.wheelDiameterIn) && usable(in.driveGearRatio)) {
            w.append(' ').append(HardwareValidation.num(ticksPerRev * in.driveGearRatio
                    / (Math.PI * in.wheelDiameterIn))).append(" ticks/in");
            if (usable(d.maxWheelSpeedIn())) {
                w.append(", ").append(HardwareValidation.num(d.maxWheelSpeedIn())).append(" in/s max");
            }
        }
        if (usable(in.projectMaxWheelSpeedIn)) {
            w.append(" (").append(in.projectMissing ? DEFAULT : "project").append(": ").append(HardwareValidation.num(in.projectMaxWheelSpeedIn)).append(" in/s");
            if (in.projectMaxWheelSpeedProvenance != null) w.append(", ").append(in.projectMaxWheelSpeedProvenance);
            w.append(')');
        }
        out.add(w.toString());
    }

    private void addOdometry(Derived d, HardwareSelection.Inputs in, List<String> out) {
        HardwareSelection.Choice<HardwareSelection.Odometry> odo = selection.odometry();
        if (!odo.known()) {
            out.add(INDENT + "odometry: " + odo.raw + " (unknown)");
            return;
        }
        StringBuilder o = new StringBuilder(INDENT + "odometry: " + odo.value.id + " (" + odo.source.label + ")");
        HardwareSelection.PodChoice pod = selection.pod().value;
        String podId = pod == null ? selection.pod().raw : pod.id;
        switch (odo.value) {
            case PINPOINT:
                if (in.pinpointPodTicksPerMm != 0) {
                    o.append(' ').append(HardwareValidation.num(in.pinpointPodTicksPerMm))
                            .append(" ticks/mm (Localizer.PINPOINT_POD_TICKS_PER_MM, typed)");
                } else if (usable(d.pinpointPodTicksPerMm())) {
                    o.append(" pod ").append(podId).append(' ')
                            .append(HardwareValidation.num(d.pinpointPodTicksPerMm()))
                            .append(" ticks/mm (SDK pod, field is 0)");
                }
                break;
            case DEAD_WHEELS_3:
            case DEAD_WHEELS_2:
                if (in.deadWheelTicksPerIn != 0) {
                    o.append(' ').append(HardwareValidation.num(in.deadWheelTicksPerIn))
                            .append(" ticks/in (Localizer.DEAD_WHEEL_TICKS_PER_IN, typed)");
                } else if (usable(d.deadWheelTicksPerIn())) {
                    o.append(" pod ").append(podId).append(' ').append(HardwareValidation.num(d.deadWheelTicksPerIn()))
                            .append(" ticks/in (SDK pod, field is 0)");
                }
                break;
            default:
                break;
        }
        out.add(o.toString());
        out.add(INDENT + "heading: " + (odo.value.usesHubImu
                ? "hub IMU \"" + RobotConstants.Hardware.IMU + "\""
                : odo.value.id + " (the localizer's own)"));
    }

    private void addVision(HardwareSelection.Inputs in, List<String> out) {
        HardwareSelection.Choice<HardwareSelection.VisionBackend> v = selection.vision();
        if (!in.visionEnabled) {
            out.add(INDENT + "vision: off (Vision.ENABLED = false)");
        } else if (!v.known()) {
            out.add(INDENT + "vision: off (" + v.constant + " \"" + v.raw + "\" is unknown)");
        } else {
            out.add(INDENT + "vision: " + v.value.id + " (" + v.source.label + ")");
        }
    }

    private static boolean usable(double v) {
        return v > 0 && !Double.isInfinite(v) && !Double.isNaN(v);
    }
}
