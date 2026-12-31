// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.hardware;

import org.firstinspires.ftc.teamcode.RobotConstants;

import java.lang.reflect.Field;
import java.math.BigDecimal;
import java.math.MathContext;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collection;
import java.util.Collections;
import java.util.HashMap;
import java.util.Iterator;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Fail-fast validation of a {@link HardwareSelection} against the active configuration ({@link Inventory}): every
 * problem at once, each naming the constant to change and what the configuration actually has. Pure, so every rule
 * has a unit test with a fake inventory.
 *
 * <p>An error on the drive or the localizer stops INIT ({@link Problem#stopsInit()}); an error on vision, the light,
 * or a mechanism turns only that part off, as a missing mechanism device does today. Warnings and information lines
 * go in the INIT report.
 *
 * <p>Two INIT report rows are not here, because they read a device: the claw servo's pulse range
 * ({@code Claw.pwmRangeReport}, in {@link SetupReport}) and each device's status (after the build, in the OpModes).
 * The gamepad collision check is a warning on the controls: with {@code Controls.OPERATOR_GAMEPAD = 1} the operator's
 * buttons are on the driver's gamepad, so each operator button the driver also uses is named. The
 * rows that compare a mechanism's numbers with its motor need to know the motor, which RobotConstants does not name.
 */
public final class HardwareValidation {
    /**
     * Typed ticks may differ this much from the derived ones, the same share as in Kinetic's Drive Tuning. Used for ticks
     * only; kV seeds print with no threshold.
     */
    static final double TICKS_TOLERANCE = 0.05;
    /** Significant digits in a number printed in a message. */
    private static final MathContext PRINT = new MathContext(4);

    /** How serious a problem is. */
    public enum Level {
        ERROR("error"),
        WARNING("warn"),
        INFO("info");

        public final String label;

        Level(String label) {
            this.label = label;
        }
    }

    /** The part of the robot a problem belongs to. */
    public enum Part {
        DRIVE, ODOMETRY, VISION, LEDS, LIFT, ARM, FLYWHEEL, TURRET, INTAKE, CLAW,
        /** The gamepad bindings ({@code RobotConstants.Controls}). */
        CONTROLS;

        static Part of(HardwareSelection.Mechanism m) {
            switch (m) {
                case LIFT:
                    return LIFT;
                case ARM:
                    return ARM;
                case FLYWHEEL:
                    return FLYWHEEL;
                default:
                    return TURRET;
            }
        }
    }

    /** One problem: its level, its part, and a message that names the fix. */
    public static final class Problem {
        public final Level level;
        public final Part part;
        public final String message;
        /** Whether this part's device has another device's name, so Robot leaves the part off. */
        public final boolean nameClash;

        Problem(Level level, Part part, String message) {
            this(level, part, message, false);
        }

        private Problem(Level level, Part part, String message, boolean nameClash) {
            this.level = level;
            this.part = part;
            this.message = message;
            this.nameClash = nameClash;
        }

        /** Whether this problem stops INIT: an error on the drive or the localizer. */
        public boolean stopsInit() {
            return level == Level.ERROR && (part == Part.DRIVE || part == Part.ODOMETRY);
        }

        @Override
        public String toString() {
            return level.label + ": " + message;
        }
    }

    private HardwareValidation() {
    }

    // ------------------------------------------------------------------------------------------------ results

    /** Only the problems at this level, in order. */
    public static List<Problem> at(List<Problem> problems, Level level) {
        List<Problem> out = new ArrayList<Problem>();
        for (Problem p : problems) {
            if (p.level == level) out.add(p);
        }
        return out;
    }

    /**
     * Throws one exception whose message lists every problem that stops INIT, one per line, so the Driver Station
     * shows the whole list. Does nothing when none does.
     *
     * @throws IllegalStateException when any problem stops INIT
     */
    public static void requireDriveReady(List<Problem> problems) {
        StringBuilder sb = new StringBuilder();
        int n = 0;
        for (Problem p : problems) {
            if (!p.stopsInit()) continue;
            sb.append('\n').append(p.message);
            n++;
        }
        if (n == 0) return;
        throw new IllegalStateException((n == 1 ? "1 hardware problem stops" : n + " hardware problems stop")
                + " INIT:" + sb);
    }

    // ------------------------------------------------------------------------------------------------ check

    /** Every problem with this selection on this configuration, in a stable order: drive, odometry, then the rest. */
    public static List<Problem> check(HardwareSelection s, Inventory inv) {
        return check(s, inv, hardwareNames());
    }

    /** As {@link #check(HardwareSelection, Inventory)}, with these configuration names (tests pass their own). */
    static List<Problem> check(HardwareSelection s, Inventory inv, Map<String, String> names) {
        if (inv == null) inv = Inventory.empty();
        List<Problem> out = new ArrayList<Problem>();
        Derived d = Derived.of(s, inv);
        HardwareSelection.Inputs in = s.inputs();
        checkDrive(s, inv, d, in, out);
        checkOdometry(s, inv, d, in, out);
        checkVisionAndLeds(s, in, out);
        for (HardwareSelection.Mechanism m : HardwareSelection.Mechanism.values()) {
            if (in.enabled(m)) checkMechanism(m, s, inv, d, in, out);
        }
        checkControls(in, out);
        checkWheelSpeed(d, in, out);
        checkNames(s, inv, names, out);
        if (in.projectMissing) {
            out.add(new Problem(Level.WARNING, Part.DRIVE, "kinetic.project.json is not on the robot, so your drivetrain, "
                    + "robot size, and gains are NOT in use: the code drives as " + in.drivetrain + ". Save the project in "
                    + "the Auto Builder, check that the file is in TeamCode/src/main/assets/kinetic, and deploy."));
        } else if (s.drivetrain().value == HardwareSelection.Drivetrain.TANK) {
            out.add(new Problem(Level.INFO, Part.DRIVE, "A tank drive follows autos with speed / top wheel speed. It does "
                    + "not use kS, kV, and kA, so the top speed test of Drive Tuning is the one that matters."));
        } else if (in.projectDriveKv == 0) {
            out.add(new Problem(Level.INFO, Part.DRIVE, "Drive kV is 0 in kinetic.project.json; the follower uses "
                    + "speed / maxWheelSpeed, and kA and kStatic are ignored. Run Drive Tuning."));
        }
        return Collections.unmodifiableList(out);
    }

    // ------------------------------------------------------------------------------------------------ names

    private static final List<String> MECHANISM_MOTORS = Arrays.asList("LIFT_LEFT", "LIFT_RIGHT", "ARM", "FLYWHEEL",
            "FLYWHEEL_FOLLOWER", "TURRET", "INTAKE");
    /** The motors whose own encoder is read, so no dead wheel can be on their port. */
    private static final List<String> COUNTED_MOTORS = Arrays.asList("LIFT_LEFT", "ARM", "FLYWHEEL", "TURRET");

    /** Every constant of RobotConstants.Hardware and the configuration name that it holds. */
    static Map<String, String> hardwareNames() {
        Map<String, String> names = new HashMap<String, String>();
        for (Field f : RobotConstants.Hardware.class.getFields()) {
            try {
                names.put(f.getName(), String.valueOf(f.get(null)));
            } catch (IllegalAccessException e) {
                throw new IllegalStateException(e); // getFields gives public fields only
            }
        }
        return names;
    }

    /**
     * Two devices of this robot with one name would be one device that does two jobs. When both are of the drive or the
     * odometry, INIT stops, and also when a drive motor or a dead wheel has the name of a mechanism's motor: the code
     * cannot know which constant is wrong, and the drive would move that motor even with the mechanism off. So there
     * the motors of the mechanisms that are off count too. Otherwise the mechanism, the light, or the camera is left
     * off, so the rest still runs, and only the devices that this robot uses count. A dead wheel may share the name of
     * a motor whose own encoder nothing reads, and a one-servo intake gives both servo constants one name.
     */
    private static void checkNames(HardwareSelection s, Inventory inv, Map<String, String> names, List<Problem> out) {
        HardwareSelection.Inputs in = s.inputs();
        List<String> used = new ArrayList<String>();
        List<String> pods = new ArrayList<String>();
        Collections.addAll(used, "FRONT_LEFT", "FRONT_RIGHT");
        boolean tank = s.drivetrain().value == HardwareSelection.Drivetrain.TANK;
        // a tank drive may have no back motors; with only one of them configured, the name can be the reason
        if (!tank || inv.hasMotor(names.get("BACK_LEFT")) || inv.hasMotor(names.get("BACK_RIGHT"))) {
            Collections.addAll(used, "BACK_LEFT", "BACK_RIGHT");
        }
        HardwareSelection.Odometry odometry = s.odometry().value;
        if (odometry == HardwareSelection.Odometry.PINPOINT) used.add("PINPOINT");
        if (odometry == HardwareSelection.Odometry.OTOS) used.add("OTOS");
        if (odometry != null && odometry.usesHubImu) used.add("IMU");
        if (odometry == HardwareSelection.Odometry.DEAD_WHEELS_3) {
            Collections.addAll(pods, "PAR_LEFT", "PAR_RIGHT", "PERP");
        }
        if (odometry == HardwareSelection.Odometry.DEAD_WHEELS_2) Collections.addAll(pods, "PAR_LEFT", "PERP");
        if (in.visionEnabled && s.vision().known()) used.add(s.vision().value.id.toUpperCase(Locale.US));
        if (s.leds().known() && s.leds().value != HardwareSelection.Leds.NONE) used.add("LED");
        if (in.enabled(HardwareSelection.Mechanism.LIFT)) {
            used.add("LIFT_LEFT");
            if (RobotConstants.Mechanisms.Lift.HAS_RIGHT_MOTOR) used.add("LIFT_RIGHT");
            if (RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH) used.add("LIFT_LIMIT");
        }
        if (in.enabled(HardwareSelection.Mechanism.ARM)) {
            used.add("ARM");
            if (RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH) used.add("ARM_LIMIT");
        }
        if (in.enabled(HardwareSelection.Mechanism.FLYWHEEL)) {
            used.add("FLYWHEEL");
            if (RobotConstants.Mechanisms.Flywheel.HAS_FOLLOWER) used.add("FLYWHEEL_FOLLOWER");
        }
        if (in.enabled(HardwareSelection.Mechanism.TURRET)) used.add("TURRET");
        if (RobotConstants.Mechanisms.Intake.ENABLED) {
            if (RobotConstants.Mechanisms.Intake.USE_SERVOS) {
                Collections.addAll(used, "INTAKE_SERVO_LEFT", "INTAKE_SERVO_RIGHT");
            } else {
                used.add("INTAKE");
            }
            if (RobotConstants.Mechanisms.Intake.HAS_SENSOR) used.add("INTAKE_SENSOR");
        }
        if (RobotConstants.Mechanisms.Claw.ENABLED) used.add("CLAW");
        for (int i = 0; i < used.size(); i++) {
            for (int j = i + 1; j < used.size(); j++) sameName(used.get(i), used.get(j), names, tank, out);
            if (partOf(used.get(i)) != Part.DRIVE) continue;
            for (String motor : MECHANISM_MOTORS) {
                if (!used.contains(motor)) sameName(used.get(i), motor, names, tank, out);
            }
        }
        for (int i = 0; i < pods.size(); i++) {
            for (int j = i + 1; j < pods.size(); j++) sameName(pods.get(i), pods.get(j), names, tank, out);
            for (String motor : COUNTED_MOTORS) sameName(pods.get(i), motor, names, tank, out);
        }
    }

    private static void sameName(String a, String b, Map<String, String> names, boolean tank, List<Problem> out) {
        if (!names.get(a).trim().equals(names.get(b).trim())) return; // the SDK ignores spaces around a name too
        if (a.equals("INTAKE_SERVO_LEFT") && b.equals("INTAKE_SERVO_RIGHT")) return;
        Part pa = partOf(a);
        Part pb = partOf(b);
        boolean stopA = pa == Part.DRIVE || pa == Part.ODOMETRY;
        boolean stopB = pb == Part.DRIVE || pb == Part.ODOMETRY;
        // the drive and the dead wheels come first in every pair
        boolean mechanismMotor = (pa == Part.DRIVE || a.startsWith("PAR_") || a.equals("PERP"))
                && MECHANISM_MOTORS.contains(b);
        boolean tankBack = tank && (a.startsWith("BACK_") || b.startsWith("BACK_"));
        String message = "RobotConstants.Hardware." + a + " and RobotConstants.Hardware." + b + " are both "
                + quote(names.get(a)) + ". ";
        if (mechanismMotor) {
            // the port decides which constant is wrong: renaming only the mechanism's could let the drive move it
            if (tankBack) {
                message += "With only two drive motors, keep the back names and give the mechanism's motor another name, "
                        + "in " + b + " and in the Driver Station configuration. With four: ";
            }
            message += "In the Driver Station configuration, look what is plugged into the port with this name. "
                    + (pa == Part.DRIVE
                    ? "If it is the drive motor, correct " + b + ". If it is the mechanism's motor, correct " + a
                    + ". Turning the mechanism off does not help: the drive motor would still use its motor."
                    : "If only the dead wheel is, correct " + b + ". If the mechanism's motor is, plug the dead wheel into "
                    + "another port and correct " + a + ". Turning the mechanism off does not help: the dead wheel would "
                    + "still use its port.");
        } else {
            message += "Each device needs its own name, in RobotConstants and in the Driver Station configuration.";
        }
        if (stopA && stopB || mechanismMotor) {
            if (tankBack && !mechanismMotor) {
                message += " A tank drive with two motors keeps the default back names and leaves them out of the "
                        + "configuration.";
            }
            out.add(new Problem(Level.ERROR, Part.DRIVE, message));
            return;
        }
        if (!stopA) out.add(new Problem(Level.ERROR, pa, message, true));
        if (!stopB && pb != pa) out.add(new Problem(Level.ERROR, pb, message, true));
    }

    /** The part that uses the device of this RobotConstants.Hardware constant. */
    private static Part partOf(String constant) {
        if (constant.startsWith("FRONT_") || constant.startsWith("BACK_")) return Part.DRIVE;
        if (constant.startsWith("LIFT_")) return Part.LIFT;
        if (constant.startsWith("ARM")) return Part.ARM;
        if (constant.startsWith("FLYWHEEL")) return Part.FLYWHEEL;
        if (constant.startsWith("TURRET")) return Part.TURRET;
        if (constant.startsWith("INTAKE")) return Part.INTAKE;
        if (constant.equals("CLAW")) return Part.CLAW;
        if (constant.equals("LED")) return Part.LEDS;
        if (constant.equals("LIMELIGHT") || constant.equals("WEBCAM")) return Part.VISION;
        return Part.ODOMETRY;
    }

    // ------------------------------------------------------------------------------------------------ drive

    private static void checkDrive(HardwareSelection s, Inventory inv, Derived d, HardwareSelection.Inputs in,
            List<Problem> out) {
        HardwareSelection.Choice<HardwareSelection.Drivetrain> dt = s.drivetrain();
        HardwareSelection.Drivetrain drivetrain = dt.value;
        if (drivetrain == null) {
            out.add(new Problem(Level.ERROR, Part.DRIVE, dt.constant + " is " + quote(dt.raw)
                    + "; use mecanum, tank, or xdrive."));
        } else if (drivetrain == HardwareSelection.Drivetrain.SWERVE) {
            out.add(new Problem(Level.ERROR, Part.DRIVE, dt.constant
                    + " is swerve, which has no FTC runtime yet. Use mecanum, tank, or xdrive."));
        } else {
            if (drivetrain == HardwareSelection.Drivetrain.TANK && in.holonomic) {
                out.add(new Problem(Level.ERROR, Part.DRIVE, "robot.drivetrain is tank but kinetic.project.json sets "
                        + "holonomic true. Set the drivetrain in the Auto Builder's Project settings (one setting), "
                        + "or set holonomic to false by hand."));
            }
            if (drivetrain == HardwareSelection.Drivetrain.XDRIVE) {
                // the drive and the drive-encoder localizer measure an X-drive with its own wheel angle, but the follower
                // still plans as mecanum
                out.add(new Problem(Level.WARNING, Part.DRIVE, "xdrive: TeleOp only until Kinetic's X-drive "
                        + "follower kinematics ship; autos plan as mecanum."));
            }
            checkDriveMotors(drivetrain, inv, out);
        }

        List<String> driveNames = configured(inv, RobotConstants.Hardware.FRONT_LEFT,
                RobotConstants.Hardware.FRONT_RIGHT, RobotConstants.Hardware.BACK_LEFT,
                RobotConstants.Hardware.BACK_RIGHT);
        checkMotorSelector(s.driveMotor(), driveNames, inv, Part.DRIVE, out);
        HardwareSelection.MotorChoice choice = s.driveMotor().value;
        if (choice != null && choice.kind == HardwareSelection.MotorChoice.Kind.CUSTOM && in.driveTicksPerRev == 0) {
            out.add(new Problem(Level.ERROR, Part.DRIVE, s.driveMotor().constant
                    + " = custom: type Drive.TICKS_PER_REV (counts per output turn)."));
        }
        checkTicks("Drive.TICKS_PER_REV", in.driveTicksPerRev, d.driveTicksPerRev(), d.driveMotor().id, "",
                Part.DRIVE, out);
    }

    private static void checkDriveMotors(HardwareSelection.Drivetrain drivetrain, Inventory inv, List<Problem> out) {
        String label = "Drive (" + drivetrain.id + ")";
        String[][] required = drivetrain == HardwareSelection.Drivetrain.TANK
                ? new String[][]{{RobotConstants.Hardware.FRONT_LEFT, "FRONT_LEFT"},
                {RobotConstants.Hardware.FRONT_RIGHT, "FRONT_RIGHT"}}
                : new String[][]{{RobotConstants.Hardware.FRONT_LEFT, "FRONT_LEFT"},
                {RobotConstants.Hardware.FRONT_RIGHT, "FRONT_RIGHT"},
                {RobotConstants.Hardware.BACK_LEFT, "BACK_LEFT"}, {RobotConstants.Hardware.BACK_RIGHT, "BACK_RIGHT"}};
        for (String[] r : required) {
            if (inv.hasMotor(r[0])) continue;
            out.add(new Problem(Level.ERROR, Part.DRIVE, label + ": no motor named " + quote(r[0])
                    + ". Configured motors: " + listOrNone(inv.motors()) + ". Rename them in the Driver Station "
                    + "configuration, or change RobotConstants.Hardware." + r[1] + "."));
        }
        if (drivetrain == HardwareSelection.Drivetrain.TANK) {
            boolean bl = inv.hasMotor(RobotConstants.Hardware.BACK_LEFT);
            boolean br = inv.hasMotor(RobotConstants.Hardware.BACK_RIGHT);
            if (bl != br) {
                String has = bl ? RobotConstants.Hardware.BACK_LEFT : RobotConstants.Hardware.BACK_RIGHT;
                String lacks = bl ? RobotConstants.Hardware.BACK_RIGHT : RobotConstants.Hardware.BACK_LEFT;
                out.add(new Problem(Level.ERROR, Part.DRIVE, label + ": " + has + " is configured but " + lacks
                        + " is not. Configure both or neither."));
            }
        }
    }

    /**
     * The follower turns a speed into motor power with the project file's top wheel speed. Changing the motor, the gearing,
     * or the wheel in RobotConstants does not change that file, so an auto would drive too fast or too slowly. A speed
     * that was measured or typed is the team's own and is left alone, unless no such drive can reach it.
     */
    private static void checkWheelSpeed(Derived d, HardwareSelection.Inputs in, List<Problem> out) {
        double project = in.projectMaxWheelSpeedIn;
        double derived = d.maxWheelSpeedIn();
        // both the follower and the check for a dead odometry wheel (PodWatch) need this number
        if (project < (usable(derived) ? derived / 3 : SLOWEST_TOP_SPEED_IN)) {
            out.add(new Problem(Level.WARNING, Part.DRIVE, "kinetic.project.json has a top wheel speed of " + num(project)
                    + " in/s, which is far too low" + (usable(derived) ? " (this motor, gear ratio, and wheel give "
                    + num(derived) + " in/s)" : "") + ". Autos cannot drive well with it, and they do not notice an odometry "
                    + "wheel that stops counting. Set it in the Auto Builder, Project settings, Robot tab, and deploy."));
            return;
        }
        String from = in.projectMaxWheelSpeedProvenance;
        boolean calculated = "estimated".equals(from) || "datasheet".equals(from);
        if (!calculated && usable(derived) && project > FASTEST_SHARE * derived) {
            out.add(new Problem(Level.WARNING, Part.DRIVE, "kinetic.project.json has a top wheel speed of " + num(project)
                    + " in/s, but this motor, gear ratio, and wheel give only " + num(derived) + " in/s. Autos would drive too "
                    + "slowly, and they notice a wrong drive encoder late or not at all. Run Drive Tuning, or correct the "
                    + "motor speed, gear ratio, and wheel diameter in the Auto Builder, Project settings, Robot tab, and deploy."));
            return;
        }
        if (!calculated || !usable(project) || !usable(derived)) return;
        if (Math.abs(project - derived) <= TICKS_TOLERANCE * derived) return;
        out.add(new Problem(Level.WARNING, Part.DRIVE, "Autos would drive too " + (derived > project ? "fast" : "slowly")
                + ": kinetic.project.json has a top wheel speed of " + num(project) + " in/s, but this motor, gear ratio, "
                + "and wheel give " + num(derived) + " in/s. In the Auto Builder, open Project settings, then the Robot "
                + "tab, set the motor speed, gear ratio, and wheel diameter, and deploy. Or run Drive Tuning."));
    }

    // ------------------------------------------------------------------------------------------------ odometry

    private static void checkOdometry(HardwareSelection s, Inventory inv, Derived d, HardwareSelection.Inputs in,
            List<Problem> out) {
        HardwareSelection.Choice<HardwareSelection.Odometry> odo = s.odometry();
        if (odo.value == null) {
            out.add(new Problem(Level.ERROR, Part.ODOMETRY, unknownId(odo)));
            return;
        }
        String label = "Odometry (" + odo.value.id + ")";
        switch (odo.value) {
            case PINPOINT:
                checkI2c(label, "goBILDA Pinpoint", RobotConstants.Hardware.PINPOINT, "PINPOINT", inv.pinpoints(),
                        inv, out);
                break;
            case OTOS:
                checkI2c(label, "SparkFun OTOS", RobotConstants.Hardware.OTOS, "OTOS", inv.otos(), inv, out);
                break;
            case DEAD_WHEELS_3:
                checkEncoder(label, RobotConstants.Hardware.PAR_LEFT, "PAR_LEFT", inv, out);
                checkEncoder(label, RobotConstants.Hardware.PAR_RIGHT, "PAR_RIGHT", inv, out);
                checkEncoder(label, RobotConstants.Hardware.PERP, "PERP", inv, out);
                break;
            case DEAD_WHEELS_2:
                checkEncoder(label, RobotConstants.Hardware.PAR_LEFT, "PAR_LEFT", inv, out);
                checkEncoder(label, RobotConstants.Hardware.PERP, "PERP", inv, out);
                break;
            default:
                checkDriveEncoders(label, odo.source, inv, in, out);
                break;
        }
        if (odo.value.usesHubImu) checkHubImu(odo.value, inv, in, out);

        boolean pinpoint = odo.value == HardwareSelection.Odometry.PINPOINT;
        boolean deadWheels = odo.value == HardwareSelection.Odometry.DEAD_WHEELS_3
                || odo.value == HardwareSelection.Odometry.DEAD_WHEELS_2;
        if (!pinpoint && !deadWheels) return;
        HardwareSelection.Choice<HardwareSelection.PodChoice> pod = s.pod();
        if (pod.value == null) {
            out.add(new Problem(Level.ERROR, Part.ODOMETRY, unknownId(pod)));
            return;
        }
        String field = pinpoint ? "Localizer.PINPOINT_POD_TICKS_PER_MM" : "Localizer.DEAD_WHEEL_TICKS_PER_IN";
        double typed = pinpoint ? in.pinpointPodTicksPerMm : in.deadWheelTicksPerIn;
        if (pod.value == HardwareSelection.PodChoice.CUSTOM && typed == 0) {
            out.add(new Problem(Level.ERROR, Part.ODOMETRY, pod.constant + " = custom: type " + field + "."));
        }
        checkTicks(field, typed, pinpoint ? d.pinpointPodTicksPerMm() : d.deadWheelTicksPerIn(), pod.value.id, "",
                Part.ODOMETRY, out);
    }

    private static void checkI2c(String label, String kind, String name, String constant, Collection<String> found,
            Inventory inv, List<Problem> out) {
        if (found.contains(name)) return;
        if (!found.isEmpty()) {
            out.add(new Problem(Level.ERROR, Part.ODOMETRY, "Found a " + kind + " named "
                    + quote(found.iterator().next()) + ". Rename it to " + quote(name)
                    + " in the configuration, or change RobotConstants.Hardware." + constant + "."));
            return;
        }
        List<String> devices = new ArrayList<String>(inv.pinpoints());
        devices.addAll(inv.otos());
        String fix;
        if (!inv.pinpoints().isEmpty() && !"PINPOINT".equals(constant)) {
            fix = "Set Localizer.TYPE = \"" + HardwareSelection.Odometry.PINPOINT.id + "\".";
        } else if (!inv.otos().isEmpty() && !"OTOS".equals(constant)) {
            fix = "Set Localizer.TYPE = \"" + HardwareSelection.Odometry.OTOS.id + "\".";
        } else {
            fix = "Configure it, or set Localizer.TYPE to the odometry the robot has (\""
                    + HardwareSelection.Odometry.DRIVE_ENCODERS.id + "\" when it has no odometry sensor).";
        }
        out.add(new Problem(Level.ERROR, Part.ODOMETRY, label + ": no " + kind + " named " + quote(name)
                + ". Configured odometry devices: " + listOrNone(devices) + ". " + fix));
    }

    private static void checkEncoder(String label, String name, String constant, Inventory inv, List<Problem> out) {
        if (inv.hasMotor(name)) return;
        out.add(new Problem(Level.ERROR, Part.ODOMETRY, label + ": no encoder port named " + quote(name)
                + ". Configured motors: " + listOrNone(inv.motors()) + ". Name the port in the configuration, or "
                + "change RobotConstants.Hardware." + constant + "."));
    }

    /**
     * The drive encoders need the wheel's size (the drive checks the motors and their ticks). They are the least exact
     * choice, so an odometry sensor that is configured but not used is named: as a warning when {@code auto} could not
     * use it (a set of dead wheels with one missing), and as information when the team typed {@code driveEncoders}.
     */
    private static void checkDriveEncoders(String label, HardwareSelection.Source source, Inventory inv,
            HardwareSelection.Inputs in, List<Problem> out) {
        if (!(in.wheelDiameterIn > 0)) {
            out.add(new Problem(Level.ERROR, Part.ODOMETRY, label + ": Drive.WHEEL_DIAMETER_IN is "
                    + num(in.wheelDiameterIn) + ". Measure a drive wheel and type its diameter in inches."));
        }
        if (!(in.driveGearRatio > 0)) {
            out.add(new Problem(Level.ERROR, Part.ODOMETRY, label + ": Drive.GEAR_RATIO is " + num(in.driveGearRatio)
                    + ". Type the motor turns per wheel turn (1 for a wheel on the motor)."));
        }
        List<String> unused = new ArrayList<String>(inv.pinpoints());
        unused.addAll(inv.otos());
        List<String> drive = configured(inv, RobotConstants.Hardware.FRONT_LEFT, RobotConstants.Hardware.FRONT_RIGHT,
                RobotConstants.Hardware.BACK_LEFT, RobotConstants.Hardware.BACK_RIGHT);
        for (String pod : configured(inv, RobotConstants.Hardware.PAR_LEFT, RobotConstants.Hardware.PAR_RIGHT,
                RobotConstants.Hardware.PERP)) {
            if (!drive.contains(pod)) unused.add(pod); // a dead wheel may share a drive motor's port
        }
        if (unused.isEmpty()) return;
        if (source == HardwareSelection.Source.FALLBACK) {
            out.add(new Problem(Level.WARNING, Part.ODOMETRY, "Localizer.TYPE = auto found only part of a dead-wheel "
                    + "set (" + listOrNone(unused) + "), so it uses the drive encoders, which drift more. Configure "
                    + RobotConstants.Hardware.PAR_LEFT + ", " + RobotConstants.Hardware.PAR_RIGHT + ", and "
                    + RobotConstants.Hardware.PERP + ", or " + RobotConstants.Hardware.PAR_LEFT + ", "
                    + RobotConstants.Hardware.PERP + ", and the hub IMU."));
        } else {
            out.add(new Problem(Level.INFO, Part.ODOMETRY, "Localizer.TYPE is driveEncoders, but the configuration "
                    + "has " + listOrNone(unused) + ", which drifts less. Set Localizer.TYPE to use it."));
        }
    }

    private static void checkHubImu(HardwareSelection.Odometry odo, Inventory inv, HardwareSelection.Inputs in,
            List<Problem> out) {
        String name = RobotConstants.Hardware.IMU;
        if (!inv.imus().contains(name)) {
            if (!inv.imus().isEmpty()) {
                out.add(new Problem(Level.ERROR, Part.ODOMETRY, "Found an IMU named "
                        + quote(inv.imus().iterator().next()) + ". Rename it to " + quote(name)
                        + " in the configuration, or change RobotConstants.Hardware.IMU."));
            } else {
                out.add(new Problem(Level.ERROR, Part.ODOMETRY, "Odometry " + odo.id + " needs a heading, and no "
                        + "IMU named " + quote(name) + " is configured. Configure the hub IMU as " + quote(name)
                        + ", or use a localizer with its own heading (pinpoint, otos, or deadWheels3)."));
            }
        }
        if (parallel(in.imuLogoFacing, in.imuUsbFacing)) {
            out.add(new Problem(Level.ERROR, Part.ODOMETRY, "RobotConstants.Localizer.IMU_LOGO_FACING ("
                    + in.imuLogoFacing + ") and IMU_USB_FACING (" + in.imuUsbFacing
                    + ") must be at right angles to each other."));
        }
    }

    /** Whether two hub faces are the same or opposite (the SDK refuses such an orientation). */
    private static boolean parallel(RobotConstants.HubFacing a, RobotConstants.HubFacing b) {
        return a != null && b != null && axis(a) == axis(b);
    }

    private static int axis(RobotConstants.HubFacing f) {
        switch (f) {
            case UP:
            case DOWN:
                return 0;
            case FORWARD:
            case BACKWARD:
                return 1;
            default:
                return 2;
        }
    }

    // ------------------------------------------------------------------------------------------------ vision, leds

    private static void checkVisionAndLeds(HardwareSelection s, HardwareSelection.Inputs in, List<Problem> out) {
        if (in.visionEnabled && !s.vision().known()) {
            out.add(new Problem(Level.ERROR, Part.VISION, unknownId(s.vision()) + " Vision stays off."));
        }
        if (!s.leds().known()) {
            out.add(new Problem(Level.ERROR, Part.LEDS, unknownId(s.leds()) + " The light stays off."));
        }
    }

    // ------------------------------------------------------------------------------------------------ controls

    /**
     * With {@code Controls.OPERATOR_GAMEPAD = 1}, one gamepad carries both sets of buttons: each operator button that
     * is also a driver button would run both actions at once. So would two actions of one person on the same button.
     * {@code NONE} is no button, so it never collides.
     */
    private static void checkControls(HardwareSelection.Inputs in, List<Problem> out) {
        String[] driverNames = {"DRIVER_SLOW_MODE", "DRIVER_RESET_HEADING", "DRIVER_TOGGLE_FIELD_CENTRIC"};
        RobotConstants.Button[] driver = {in.driverSlowMode, in.driverResetHeading, in.driverToggleFieldCentric};
        String[] operatorNames = {"OPERATOR_INTAKE", "OPERATOR_EJECT", "OPERATOR_SCORE", "OPERATOR_STOW",
                "OPERATOR_REHOME", "OPERATOR_TURRET_ZERO"};
        RobotConstants.Button[] operator = {in.operatorIntake, in.operatorEject, in.operatorScore, in.operatorStow,
                in.operatorRehome, in.turretEnabled ? in.operatorTurretZero : RobotConstants.Button.NONE};
        checkTwice(driverNames, driver, "gamepad 1", out);
        checkTwice(operatorNames, operator, "the operator's gamepad", out);
        if (in.operatorGamepad != 1) return;
        for (int i = 0; i < operator.length; i++) {
            if (operator[i] == null || operator[i] == RobotConstants.Button.NONE) continue;
            for (int j = 0; j < driver.length; j++) {
                if (operator[i] != driver[j]) continue;
                out.add(new Problem(Level.WARNING, Part.CONTROLS, "Controls.OPERATOR_GAMEPAD = 1: " + operatorNames[i]
                        + " and " + driverNames[j] + " are both " + operator[i] + " on gamepad 1."));
            }
        }
    }

    /** Two actions of the same person on one button run both at once. */
    private static void checkTwice(String[] names, RobotConstants.Button[] buttons, String gamepad, List<Problem> out) {
        for (int i = 0; i < buttons.length; i++) {
            if (buttons[i] == null || buttons[i] == RobotConstants.Button.NONE) continue;
            for (int j = 0; j < i; j++) {
                if (buttons[i] != buttons[j]) continue;
                out.add(new Problem(Level.WARNING, Part.CONTROLS, "Controls: " + names[j] + " and " + names[i]
                        + " are both " + buttons[i] + " on " + gamepad + ". Give one of them another button, or NONE."));
            }
        }
    }

    // ------------------------------------------------------------------------------------------------ mechanisms

    private static void checkMechanism(HardwareSelection.Mechanism m, HardwareSelection s, Inventory inv, Derived d,
            HardwareSelection.Inputs in, List<Problem> out) {
        Part part = Part.of(m);
        HardwareSelection.Choice<HardwareSelection.MotorChoice> motor = s.mechanismMotor(m);
        checkMotorSelector(motor, configured(inv, m.motorName), inv, part, out);
        if (!motor.known()) return;

        String field;
        double typed;
        double derived;
        String geometry;
        switch (m) {
            case LIFT:
                field = "Mechanisms.Lift.TICKS_PER_IN";
                typed = in.liftTicksPerIn;
                derived = d.liftTicksPerIn();
                geometry = in.liftSpoolDiameterIn > 0 ? ", spool " + num(in.liftSpoolDiameterIn) + " in" : "";
                break;
            case ARM:
                field = "Mechanisms.Arm.TICKS_PER_DEG";
                typed = in.armTicksPerDeg;
                derived = d.armTicksPerDeg();
                geometry = "";
                break;
            case FLYWHEEL:
                field = "Mechanisms.Flywheel.TICKS_PER_REV";
                typed = in.flywheelTicksPerRev;
                derived = d.flywheelTicksPerRev();
                geometry = "";
                break;
            default:
                field = "Mechanisms.Turret.TICKS_PER_DEG";
                typed = in.turretTicksPerDeg;
                derived = d.turretTicksPerDeg();
                geometry = "";
                break;
        }
        if (typed == 0 && !usable(derived)) {
            String why = motor.value.kind == HardwareSelection.MotorChoice.Kind.CUSTOM
                    ? field + " is 0: measure it and type it."
                    : field + " is 0 and cannot be derived" + (m == HardwareSelection.Mechanism.LIFT
                    && !(in.liftSpoolDiameterIn > 0) ? " without the spool diameter" : "") + ": type it.";
            out.add(new Problem(Level.ERROR, part, why + " " + m.label + " stays off."));
        }
        checkTicks(field, typed, derived, motor.value.id, geometry, part, out);

        double seed;
        double kv;
        switch (m) {
            case LIFT:
                seed = d.liftKvSeed();
                kv = in.liftKv;
                break;
            case ARM:
                seed = d.armKvSeed();
                kv = in.armKv;
                break;
            case FLYWHEEL:
                seed = d.flywheelKvSeed();
                kv = in.flywheelKv;
                break;
            default:
                seed = d.turretKvSeed();
                kv = in.turretKv;
                break;
        }
        if (usable(seed)) {
            out.add(new Problem(Level.INFO, part, "Mechanisms." + m.label + ".KV " + num(kv) + " typed; "
                    + d.mechanismMotor(m).origin.label + " seed " + num(seed) + " from " + motor.value.id + geometry
                    + "."));
        }
        if (m == HardwareSelection.Mechanism.FLYWHEEL && usable(d.flywheelFreeRpm())
                && in.flywheelMaxRpm > d.flywheelFreeRpm()) {
            out.add(new Problem(Level.WARNING, part, "Mechanisms.Flywheel.MAX_RPM " + num(in.flywheelMaxRpm)
                    + " is above the free speed " + num(d.flywheelFreeRpm()) + " rpm from " + motor.value.id
                    + "; the target cannot be reached."));
        }
        if (m == HardwareSelection.Mechanism.LIFT && usable(d.liftFreeSpeedInPerS()) && in.liftMaxPower > 0) {
            // Reachable cruise: the derived free speed at the power cap (the typed speed stays; this only warns)
            double reachable = d.liftFreeSpeedInPerS() * in.liftMaxPower;
            if (in.liftMaxVelocity > reachable) {
                out.add(new Problem(Level.WARNING, part, "Mechanisms.Lift.MAX_VELOCITY " + num(in.liftMaxVelocity)
                        + " in/s is above the reachable " + num(reachable) + " in/s (free speed "
                        + num(d.liftFreeSpeedInPerS()) + " in/s x Mechanisms.Lift.MAX_POWER " + num(in.liftMaxPower)
                        + ", from " + motor.value.id + geometry + "); the profile cannot be followed. Run Mechanism "
                        + "Tuning's Tune step for a suggested limit."));
            }
        }
    }

    // ------------------------------------------------------------------------------------------------ shared rows

    /**
     * A motor selector against the configured motor types of its motors: an unknown id; {@code sdk} on a type the SDK
     * cannot give, or on motors of different types; the NeveRest 20 note; a configured exact type that is not the
     * selected gearmotor; and a catalog row whose own SDK type reports other numbers.
     */
    private static void checkMotorSelector(HardwareSelection.Choice<HardwareSelection.MotorChoice> choice,
            List<String> names, Inventory inv, Part part, List<Problem> out) {
        if (choice.value == null) {
            out.add(new Problem(Level.ERROR, part, unknownId(choice)));
            return;
        }
        HardwareSelection.MotorChoice c = choice.value;
        if (c.kind == HardwareSelection.MotorChoice.Kind.SDK) {
            Inventory.MotorType first = null;
            String firstName = null;
            boolean refused = false;
            for (String name : names) {
                Inventory.MotorType t = inv.motorType(name);
                if (t == null) continue;
                if (first == null) {
                    first = t;
                    firstName = name;
                }
                Catalog.SdkTrust trust = Catalog.sdkTrust(t.xmlTag);
                if (trust != Catalog.SdkTrust.EXACT && !refused) {
                    refused = true;
                    out.add(new Problem(Level.ERROR, part, choice.constant + " = sdk, but " + name
                            + " is configured as " + quote(t.label()) + why(trust) + " Set the catalog id, or custom "
                            + "with the ticks field."));
                }
            }
            for (String name : names) {
                Inventory.MotorType t = inv.motorType(name);
                if (first != null && t != null && !t.xmlTag.equals(first.xmlTag)) {
                    out.add(new Problem(Level.ERROR, part, choice.constant + " = sdk: " + firstName + " is "
                            + first.label() + " but " + name + " is " + t.label() + "."));
                    break;
                }
            }
            if (first != null && !refused && first.xmlTag.equals(Catalog.neveRest20Tag())) {
                out.add(new Problem(Level.INFO, part, firstName + " is configured as " + quote(first.label())
                        + ": using the SDK's " + num(first.ticksPerRev) + " ticks and " + num(first.maxRpm)
                        + " rpm, which are AndyMark am-3102's. An Orbital 20 has no SDK type; if that is the motor, "
                        + "set custom and type its counts."));
            }
            return;
        }
        if (c.kind != HardwareSelection.MotorChoice.Kind.CATALOG) return;
        String rowTag = c.row.sdkTypeTag();
        for (String name : names) {
            Inventory.MotorType t = inv.motorType(name);
            if (t == null) continue;
            Catalog.SdkTrust trust = Catalog.sdkTrust(t.xmlTag);
            if (trust == Catalog.SdkTrust.EXACT && !t.xmlTag.equals(rowTag)) {
                out.add(new Problem(Level.WARNING, part, name + " is configured as " + t.label() + ", but "
                        + choice.constant + " is " + c.id + "."));
                return;
            }
            if (trust == Catalog.SdkTrust.ULTRAPLANETARY && t.xmlTag.equals(rowTag)
                    && (t.ticksPerRev != c.row.countsPerRev || t.maxRpm != c.row.freeRpm)) {
                out.add(new Problem(Level.INFO, part, c.id + ": catalog " + num(c.row.countsPerRev) + " ticks/rev, "
                        + num(c.row.freeRpm) + " rpm; the SDK's " + t.label() + " type says " + num(t.ticksPerRev)
                        + ", " + num(t.maxRpm) + ". Using the catalog; Drive Tuning measures the truth."));
                return;
            }
        }
    }

    /** A typed non-zero ticks value more than {@link #TICKS_TOLERANCE} from the derived one prints both. */
    private static void checkTicks(String field, double typed, double derived, String from, String geometry,
            Part part, List<Problem> out) {
        if (typed == 0 || !usable(derived)) return;
        if (Math.abs(typed - derived) <= TICKS_TOLERANCE * derived) return;
        out.add(new Problem(Level.WARNING, part, field + " " + num(typed) + " typed; derived " + num(derived)
                + " from " + from + geometry + "."));
    }

    private static String why(Catalog.SdkTrust trust) {
        switch (trust) {
            case SERIES:
                return ", one SDK type for every ratio.";
            case ULTRAPLANETARY:
                return ", one SDK type for every UltraPlanetary stack.";
            case UNSPECIFIED:
                return ", which has no motor data of its own.";
            case UNSETTLED:
                return ", whose SDK values are not confirmed for one ratio.";
            default:
                return ", a type this template does not know.";
        }
    }

    private static String unknownId(HardwareSelection.Choice<?> c) {
        return c.constant + " is " + quote(c.raw) + "; use " + (c.validIds.size() > 2 ? "one of " : "")
                + joinOr(c.validIds) + ".";
    }

    // ------------------------------------------------------------------------------------------------ text

    private static List<String> configured(Inventory inv, String... names) {
        List<String> out = new ArrayList<String>();
        for (String n : names) {
            if (inv.hasMotor(n)) out.add(n);
        }
        return out;
    }

    /** Hardly any FTC drive has a lower top wheel speed than this (in/s). Used when the motor is not known. */
    private static final double SLOWEST_TOP_SPEED_IN = 20;
    /** No drive is this many times as fast as its motor, gear ratio, and wheel say. */
    private static final double FASTEST_SHARE = 1.5;

    private static boolean usable(double v) {
        return v > 0 && !Double.isInfinite(v);
    }

    private static String quote(String s) {
        return "\"" + s + "\"";
    }

    /** A number with 4 significant digits and no trailing zeros, independent of the device's locale. */
    static String num(double v) {
        if (Double.isNaN(v) || Double.isInfinite(v)) return String.valueOf(v);
        return new BigDecimal(v).round(PRINT).stripTrailingZeros().toPlainString();
    }

    private static String listOrNone(Collection<String> names) {
        if (names.isEmpty()) return "none";
        StringBuilder sb = new StringBuilder();
        for (Iterator<String> it = names.iterator(); it.hasNext(); ) {
            sb.append(it.next());
            if (it.hasNext()) sb.append(", ");
        }
        return sb.toString();
    }

    /** "a", "a or b", or "a, b, or c" (the Oxford comma). */
    static String joinOr(List<String> items) {
        int n = items.size();
        if (n == 0) return "";
        if (n == 1) return items.get(0);
        if (n == 2) return items.get(0) + " or " + items.get(1);
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < n; i++) {
            if (i > 0) sb.append(", ");
            if (i == n - 1) sb.append("or ");
            sb.append(items.get(i));
        }
        return sb.toString();
    }
}
