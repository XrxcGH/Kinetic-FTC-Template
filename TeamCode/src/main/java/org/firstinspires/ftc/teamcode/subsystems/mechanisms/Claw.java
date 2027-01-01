// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import com.kinetic.Kinetic;
import com.kinetic.KineticMechanism;
import com.kinetic.KineticMechanismView;
import com.kinetic.auto.KineticCommand;
import com.kinetic.auto.KineticCommands;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.configuration.annotations.ServoType;

import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * A servo claw with an open and a closed position. Every number comes from {@code RobotConstants.Mechanisms.Claw}
 * (the configuration name from {@code RobotConstants.Hardware}).
 *
 * <pre>
 *   Claw claw = new Claw(hardwareMap);        // once, at INIT (Robot builds it when Claw.ENABLED is true)
 *   claw.set(Claw.Setpoint.CLOSED);           // grab
 *   claw.update();                            // every loop: sends the position
 *   if (claw.atTarget()) ...                  // MOVE_TIME_S after the last change
 * </pre>
 *
 * <p>A servo reports no position, so the claw counts as there {@code MOVE_TIME_S} after it was last sent a new one.
 * Every position is clamped to {@code MIN_POSITION} to {@code MAX_POSITION}, so the claw never strains against its
 * stops. The setpoints are read every loop (tunable live: a tuned position is sent at once).
 *
 * <p>No feedback loop runs here, so there are no gains; the claw publishes the same readouts the controlled mechanisms
 * do through Kinetic's {@link KineticMechanism} ("Claw/Setpoint", "Claw/Output", and "Claw/AtTarget", with type
 * "servo"), and the drawing "Claw/State" ({@link KineticMechanismView}, the servo horn across a half turn). The
 * hardware is behind {@link ClawIO}, so unit tests drive this class with a fake.
 */
public class Claw {
    /** The Kinetic topic group and mechanism name. */
    public static final String NAME = "Claw";

    /** The named positions; each reads its value from {@code RobotConstants.Mechanisms.Claw} when used. */
    public enum Setpoint {
        OPEN, CLOSED;

        /** This servo position from 0 to 1, from RobotConstants (tunable live). */
        public double position() {
            return this == OPEN ? RobotConstants.Mechanisms.Claw.OPEN_POSITION
                    : RobotConstants.Mechanisms.Claw.CLOSED_POSITION;
        }
    }

    /** The claw's hardware: one servo. */
    public interface ClawIO {
        /** Sends the servo to this position, from 0 to 1. */
        void setPosition(double position);
    }

    /** The claw's servo on the robot. Throws if the configured name is missing. */
    public static final class ClawIOHardware implements ClawIO {
        private final Servo servo;

        /** Finds and sets up the claw's servo from RobotConstants. */
        public ClawIOHardware(HardwareMap hardwareMap) {
            servo = hardwareMap.get(Servo.class, RobotConstants.Hardware.CLAW);
            servo.setDirection(RobotConstants.Mechanisms.Claw.REVERSED ? Servo.Direction.REVERSE
                    : Servo.Direction.FORWARD);
        }

        @Override
        public void setPosition(double position) {
            servo.setPosition(position);
        }
    }

    // ------------------------------------------------------------------------------------------------ drawing

    /** Size of the square drawing canvas in inches. */
    private static final double DRAW_SIZE_IN = 6;
    /** Drawn servo horn length in inches. */
    private static final double DRAW_LENGTH_IN = 2.5;
    /** The drawing turns the horn this many degrees over the servo's 0 to 1 range. */
    private static final double DRAW_RANGE_DEG = 180;

    // ------------------------------------------------------------------------------------------------ state

    private final ClawIO io;
    private final KineticMechanism mechanism;
    private final KineticMechanismView view;
    private final KineticMechanismView.Ligament horn;
    private Setpoint setpoint;
    private double targetPosition = Double.NaN;
    private double sentPosition = Double.NaN;
    private double sentAtS = Double.NaN;

    /** The claw on the robot (Robot builds it only when {@code Claw.ENABLED} is true). */
    public Claw(HardwareMap hardwareMap) {
        this(new ClawIOHardware(hardwareMap));
    }

    /** The claw on any {@link ClawIO} (tests use a fake). */
    public Claw(ClawIO io) {
        if (io == null) throw new IllegalArgumentException("Claw needs a ClawIO");
        this.io = io;
        mechanism = Kinetic.mechanism(NAME).units("position").describe("servo", "position",
                RobotConstants.Mechanisms.Claw.MIN_POSITION, RobotConstants.Mechanisms.Claw.MAX_POSITION);
        view = Kinetic.mechanismView(NAME, DRAW_SIZE_IN, DRAW_SIZE_IN);
        horn = view.root("Servo", DRAW_SIZE_IN / 2, DRAW_SIZE_IN / 2).ligament("Horn", DRAW_LENGTH_IN, 0).weight(4);
    }

    // ------------------------------------------------------------------------------------------------ commands

    /** Sends the claw to a named position (followed live when its value is tuned). update() sends it. */
    public void set(Setpoint s) {
        setpoint = s;
        targetPosition = Double.NaN;
    }

    /** Opens the claw. */
    public void open() {
        set(Setpoint.OPEN);
    }

    /** Closes the claw. */
    public void close() {
        set(Setpoint.CLOSED);
    }

    /** Sends the claw to a servo position from 0 to 1, clamped to the claw's limits. NaN is ignored. */
    public void setPosition(double position) {
        if (Double.isNaN(position) || Double.isInfinite(position)) return;
        setpoint = null;
        targetPosition = position;
    }

    /**
     * Forgets the target: update() sends nothing more, and the servo holds the last position it was sent (a servo has
     * no "off" here).
     */
    public void stop() {
        setpoint = null;
        targetPosition = Double.NaN;
    }

    /** For autos: moves the claw and finishes {@code MOVE_TIME_S} later (register it with KineticNamedCommands). */
    public KineticCommand command(final Setpoint s) {
        return new KineticCommand() {
            @Override
            public void initialize() {
                set(s);
                update(); // send now, so the wait starts with the command
            }

            @Override
            public void execute() {
                // the OpMode loop calls update()
            }

            @Override
            public boolean isFinished() {
                return atTarget();
            }

            @Override
            public void end(boolean interrupted) {
                // the servo holds its position
            }
        };
    }

    // ------------------------------------------------------------------------------------------------ every loop

    /** Sends the target position and publishes. Call every loop. */
    public void update() {
        double target = target();
        if (!Double.isNaN(target)) {
            // sent every loop: the SDK skips repeats by itself, and sends again after a hub lost power for a moment
            io.setPosition(target);
            if (target != sentPosition) sentAtS = KineticCommands.nowS(); // the move starts now
            sentPosition = target;
        }
        boolean at = atTarget();
        if (!Double.isNaN(sentPosition)) mechanism.setpoint(sentPosition).output(sentPosition).atTarget(at).send();
        horn.angle(drawAngle(sentPosition)).targetAngle(drawAngle(target));
        view.send();
    }

    /** The target servo position after the limits, or NaN with none. */
    public double target() {
        double p = setpoint != null ? setpoint.position() : targetPosition;
        if (Double.isNaN(p)) return p;
        double lo = RobotConstants.Mechanisms.Claw.MIN_POSITION;
        double hi = RobotConstants.Mechanisms.Claw.MAX_POSITION;
        if (lo > hi) {
            double t = lo;
            lo = hi;
            hi = t;
        }
        return Math.max(lo, Math.min(hi, p));
    }

    private static double drawAngle(double position) {
        return Double.isNaN(position) ? Double.NaN : position * DRAW_RANGE_DEG;
    }

    // ------------------------------------------------------------------------------------------------ readouts

    /**
     * True once {@code MOVE_TIME_S} passed since the last new position was sent and the target has been sent (false
     * before the first position).
     */
    public boolean atTarget() {
        if (Double.isNaN(sentPosition)) return false;
        double target = target();
        if (!Double.isNaN(target) && !(target == sentPosition)) return false;
        return KineticCommands.nowS() - sentAtS >= RobotConstants.Mechanisms.Claw.MOVE_TIME_S;
    }

    /** The servo position last sent, or NaN before the first. */
    public double position() {
        return sentPosition;
    }

    /** The named position last asked for, or null (a raw position, or stopped). */
    public Setpoint setpoint() {
        return setpoint;
    }

    // ------------------------------------------------------------------------------------------------ INIT report

    /** The SDK's "Servo (full range)" configuration type, whose pulse range the SDK declares on {@link Servo}. */
    private static final String FULL_RANGE_TAG = "ServoFullRange";

    /**
     * The INIT report's line for the claw servo's pulse range, or null when {@code Claw.ENABLED} is false or the servo
     * is not a {@link PwmControl}. The range is the one its configuration type set ({@code ServoImplEx} reports the
     * range but not the type), so the type is inferred from it: the SDK's default range, or the "Servo (full range)"
     * type's. A full-range servo on the default range moves less than it can, and its positions change with the type.
     */
    public static String pwmRangeReport(Object servo) {
        if (!RobotConstants.Mechanisms.Claw.ENABLED || !(servo instanceof PwmControl)) return null;
        PwmControl.PwmRange r = ((PwmControl) servo).getPwmRange();
        if (r == null) return null;
        String head = "Claw servo \"" + RobotConstants.Hardware.CLAW + "\": " + us(r.usPulseLower) + "-"
                + us(r.usPulseUpper) + " us";
        PwmControl.PwmRange sdkDefault = PwmControl.PwmRange.defaultRange;
        if (r.usPulseLower == sdkDefault.usPulseLower && r.usPulseUpper == sdkDefault.usPulseUpper) {
            return head + ", the SDK default range. A full-range servo needs the \"Servo (full range)\" configuration "
                    + "type; re-measure OPEN_POSITION and CLOSED_POSITION after changing it.";
        }
        for (ServoType t : Servo.class.getAnnotationsByType(ServoType.class)) {
            if (FULL_RANGE_TAG.equals(t.xmlTag()) && r.usPulseLower == t.usPulseLower()
                    && r.usPulseUpper == t.usPulseUpper()) {
                return head + ", the full range (the \"Servo (full range)\" configuration type).";
            }
        }
        return head + ", set by its configuration type or by code.";
    }

    /** Microseconds without a trailing ".0". */
    private static String us(double v) {
        return v == Math.rint(v) ? String.valueOf((long) v) : String.valueOf(v);
    }
}
