// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import com.kinetic.Kinetic;
import com.kinetic.KineticMechanismControl;
import com.kinetic.KineticMechanismView;
import com.kinetic.auto.KineticCommand;
import com.kinetic.auto.KineticCommands;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.HubReads;
import org.firstinspires.ftc.teamcode.util.Units;

/**
 * A shooter wheel held at a set speed, in revolutions per minute of the wheel. Every number comes from
 * {@code RobotConstants.Mechanisms.Flywheel} (configuration names from {@code RobotConstants.Hardware}).
 *
 * <pre>
 *   Flywheel flywheel = new Flywheel(hardwareMap);   // once, at INIT (Robot builds it when Flywheel.ENABLED is true)
 *   flywheel.spin(Flywheel.Setpoint.SHOT);           // spin up
 *   flywheel.update();                               // every loop
 *   if (flywheel.atSpeed()) feed();                  // feed only at speed
 * </pre>
 *
 * <p>Control: Kinetic's {@link KineticMechanismControl} (type FLYWHEEL) in velocity mode: volt feedforward (kS, kV,
 * kA) plus PID on the speed error, with the speed target ramped at {@code RAMP_RPM_PER_S} so a spin-up does not pull
 * the battery down. The controller works in wheel revolutions (its graphs show rev/s); this class converts the RPM
 * values in RobotConstants (speeds, tolerance, ramp, and the per-RPM gains) on the way in and out. {@code GEAR_RATIO}
 * is motor turns per wheel turn (the same meaning as {@code Drive.GEAR_RATIO}: above 1 when geared down, below 1 when
 * geared up), so one wheel revolution is {@code TICKS_PER_REV * GEAR_RATIO} encoder ticks. Gains, tolerance, and
 * setpoints are read every loop (tunable live); the rest when the flywheel is built.
 *
 * <p>At speed: {@link #atSpeed()} is true once the ramp reached the target and the wheel is within
 * {@code TOLERANCE_RPM} of it. {@link #stop()} lets the wheel coast down (the motors FLOAT at zero power, so they
 * never brake against the wheel's momentum).
 *
 * <p>Safety: when the motors push but the wheel's encoder does not count, or counts backward, the flywheel is switched off,
 * and {@link #problem()} says why.
 *
 * <p>Publishes "Flywheel/..." through the controller and the drawing "Flywheel/State" ({@link KineticMechanismView}).
 * The hardware is behind {@link FlywheelIO}, so unit tests drive this class with a fake.
 */
public class Flywheel {
    /** The Kinetic topic group and mechanism name. */
    public static final String NAME = "Flywheel";

    /** The named speeds; each reads its value from {@code RobotConstants.Mechanisms.Flywheel} when used. */
    public enum Setpoint {
        IDLE, SHOT;

        /** This speed in wheel RPM, from RobotConstants (tunable live). */
        public double rpm() {
            return this == SHOT ? RobotConstants.Mechanisms.Flywheel.SHOT_RPM
                    : RobotConstants.Mechanisms.Flywheel.IDLE_RPM;
        }
    }

    /** The flywheel's hardware: the encoder on the first motor, the battery, and the motors. */
    public interface FlywheelIO {
        /** The first motor's encoder position in ticks; NaN while its hub does not answer. */
        double positionTicks();

        /** The first motor's encoder velocity in ticks per second. */
        double velocityTicksPerSec();

        /** The battery voltage, or NaN with no reading. */
        double batteryVolts();

        /** Sets every flywheel motor to this power, from -1 to 1 (positive spins the wheel forward). */
        void setPower(double power);
    }

    /** The flywheel's motors and battery on the robot. Throws if a configured name is missing. */
    public static final class FlywheelIOHardware implements FlywheelIO {
        private final DcMotorEx motor;
        private final DcMotorEx follower;
        private final HubReads hub;
        private final MechanismBattery battery;

        /** Finds and sets up the flywheel's motors from RobotConstants. */
        public FlywheelIOHardware(HardwareMap hardwareMap) {
            motor = motor(hardwareMap, RobotConstants.Hardware.FLYWHEEL, RobotConstants.Mechanisms.Flywheel.DIRECTION);
            follower = RobotConstants.Mechanisms.Flywheel.HAS_FOLLOWER
                    ? motor(hardwareMap, RobotConstants.Hardware.FLYWHEEL_FOLLOWER,
                    RobotConstants.Mechanisms.Flywheel.FOLLOWER_DIRECTION)
                    : null;
            hub = HubReads.of(motor);
            battery = new MechanismBattery(hardwareMap);
        }

        private static DcMotorEx motor(HardwareMap hardwareMap, String name, DcMotorSimple.Direction direction) {
            DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);
            m.setDirection(direction);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // coast down instead of braking the wheel
            return m;
        }

        @Override
        public double positionTicks() {
            return hub.orNaN(motor.getCurrentPosition());
        }

        @Override
        public double velocityTicksPerSec() {
            return hub.orNaN(motor.getVelocity());
        }

        @Override
        public double batteryVolts() {
            return battery.volts();
        }

        @Override
        public void setPower(double power) {
            // sent every loop: the SDK skips repeats by itself, and sends again after a hub lost power for a moment
            motor.setPower(power);
            if (follower != null) follower.setPower(power);
        }
    }

    // ------------------------------------------------------------------------------------------------ drawing

    /** Size of the square drawing canvas in inches. */
    private static final double DRAW_SIZE_IN = 10;
    /** Drawn wheel radius in inches. */
    private static final double DRAW_RADIUS_IN = 3;

    // ------------------------------------------------------------------------------------------------ state

    private final FlywheelIO io;
    private final KineticMechanismControl control;
    private final KineticMechanismView view;
    private final KineticMechanismView.Wheel wheel;
    private Setpoint setpoint;
    private double targetRpm = Double.NaN;
    private double power;
    /** The motor pushes and the wheel does not turn the right way since this time (seconds), at this speed then. */
    private double pushSinceS = Double.NaN;
    private double pushRpm;
    /** Why the flywheel is switched off; null when all is well. */
    private String problem;

    /** A dead or backward encoder is noticed after a push of at least this many volts for this long (seconds). */
    static final double PUSH_VOLTS = 1.5;
    static final double PUSH_S = 0.6;
    /** A slower wheel (RPM) stands still. */
    static final double TURNS_RPM = 50;

    /** The flywheel on the robot (Robot builds it only when {@code Flywheel.ENABLED} is true). */
    public Flywheel(HardwareMap hardwareMap) {
        this(new FlywheelIOHardware(hardwareMap));
    }

    /** The flywheel on any {@link FlywheelIO} (tests use a fake). */
    public Flywheel(FlywheelIO io) {
        if (io == null) throw new IllegalArgumentException("Flywheel needs a FlywheelIO");
        EncoderWatch.requireTicks("Flywheel.TICKS_PER_REV", RobotConstants.Mechanisms.Flywheel.TICKS_PER_REV);
        this.io = io;
        double gear = RobotConstants.Mechanisms.Flywheel.GEAR_RATIO;
        control = new KineticMechanismControl(NAME, KineticMechanismControl.Type.FLYWHEEL)
                .units("rev")
                .ticksPerUnit(gear > 0 ? RobotConstants.Mechanisms.Flywheel.TICKS_PER_REV * gear
                        : RobotConstants.Mechanisms.Flywheel.TICKS_PER_REV)
                .maxPower(RobotConstants.Mechanisms.Flywheel.MAX_POWER)
                .velocityRamp(perSecond(RobotConstants.Mechanisms.Flywheel.RAMP_RPM_PER_S));
        applyGains();
        view = Kinetic.mechanismView(NAME, DRAW_SIZE_IN, DRAW_SIZE_IN);
        wheel = view.root("Axle", DRAW_SIZE_IN / 2, DRAW_SIZE_IN / 2).wheel("Wheel", DRAW_RADIUS_IN);
    }

    /** RPM (or RPM per second) to revolutions per second (or per second squared). */
    private static double perSecond(double rpm) {
        return rpm / Units.SECONDS_PER_MINUTE;
    }

    // ------------------------------------------------------------------------------------------------ commands

    /**
     * Spins at a named speed (followed live when its value is tuned). update() does the work; the new speed counts at
     * once, so {@link #atSpeed()} is false until the wheel gets there (a command finishes on the new speed, not the
     * last one).
     */
    public void spin(Setpoint s) {
        if (s == null) return;
        setpoint = s;
        targetRpm = Double.NaN;
        control.velocity(perSecond(targetRpm()));
    }

    /** Spins at this wheel speed in RPM, kept within ±{@code MAX_RPM}. NaN is ignored. */
    public void spinRpm(double rpm) {
        if (Double.isNaN(rpm) || Double.isInfinite(rpm)) return;
        setpoint = null;
        targetRpm = rpm;
        control.velocity(perSecond(targetRpm()));
    }

    /** Stops driving the wheel now: it coasts down. */
    public void stop() {
        setpoint = null;
        targetRpm = Double.NaN;
        control.stop();
        send(0);
    }

    /** For autos: spins up and finishes at speed (register it with KineticNamedCommands). */
    public KineticCommand command(final Setpoint s) {
        return new KineticCommand() {
            @Override
            public void initialize() {
                spin(s);
            }

            @Override
            public void execute() {
                // the OpMode loop calls update()
            }

            @Override
            public boolean isFinished() {
                return atSpeed();
            }

            @Override
            public void end(boolean interrupted) {
                // the wheel keeps spinning
            }
        };
    }

    // ------------------------------------------------------------------------------------------------ every loop

    /** Runs the speed controller and sets the motor power. Call every loop. */
    public void update() {
        applyGains();
        control.tolerance(perSecond(RobotConstants.Mechanisms.Flywheel.TOLERANCE_RPM));
        double rpm = targetRpm();
        if (!Double.isNaN(rpm)) control.velocity(perSecond(rpm));
        double ticks = io.positionTicks();
        if (Double.isNaN(ticks)) { // its hub does not answer; the count may start again at 0
            control.stop();
            pushSinceS = Double.NaN;
            send(0);
            return;
        }
        double p = control.update(ticks, io.velocityTicksPerSec(), io.batteryVolts());
        if (problem == null) problem = findProblem(KineticCommands.nowS(), control.appliedVolts());
        send(problem == null ? p : 0);
        wheel.speed(rpm()).targetSpeed(rpm);
        view.send();
    }

    /**
     * Without speed, the controller pushes harder and harder: a wheel with a dead or backward encoder would end far above
     * its speed limit. So the wheel must turn the way the motor pushes. A wheel that still runs down from the other
     * direction gets slower, and that is fine.
     */
    private String findProblem(double nowS, double volts) {
        double speed = rpm() * Math.signum(volts);
        boolean runsDown = speed < -TURNS_RPM && speed > pushRpm + 1;
        if (!(Math.abs(volts) >= PUSH_VOLTS) || speed >= TURNS_RPM || Double.isNaN(pushSinceS) || runsDown) {
            pushSinceS = Math.abs(volts) >= PUSH_VOLTS && speed < TURNS_RPM ? nowS : Double.NaN;
            pushRpm = speed;
            return null;
        }
        pushRpm = Math.min(pushRpm, speed);
        if (nowS - pushSinceS < PUSH_S) return null;
        return speed <= -TURNS_RPM ? EncoderWatch.backwardMessage(NAME) : EncoderWatch.message(NAME);
    }

    /** Why the flywheel is switched off, in plain words for the Driver Station; null when all is well. */
    public String problem() {
        return problem;
    }

    /** Switches the flywheel on again after a problem; it spins at the next {@link #spin}. */
    public void tryAgain() {
        problem = null;
        pushSinceS = Double.NaN;
        stop();
    }

    /** The speed target in RPM after the ±MAX_RPM clamp, or NaN when stopped. */
    public double targetRpm() {
        double rpm = setpoint != null ? setpoint.rpm() : targetRpm;
        if (Double.isNaN(rpm)) return rpm;
        double max = Math.abs(RobotConstants.Mechanisms.Flywheel.MAX_RPM);
        return Math.max(-max, Math.min(max, rpm));
    }

    /**
     * Copies the RPM-based gains into the controller's per-revolution units: kV, kP, kD, and kA are volts per RPM-based
     * unit, so each is multiplied by 60 (a revolution per second is 60 RPM); kI (volts per RPM-second) likewise; kS
     * stays in volts. A flywheel has no gravity term.
     */
    private void applyGains() {
        double perRev = Units.SECONDS_PER_MINUTE;
        control.gains().set(RobotConstants.Mechanisms.Flywheel.KP * perRev,
                RobotConstants.Mechanisms.Flywheel.KI * perRev, RobotConstants.Mechanisms.Flywheel.KD * perRev,
                RobotConstants.Mechanisms.Flywheel.KS, RobotConstants.Mechanisms.Flywheel.KV * perRev,
                RobotConstants.Mechanisms.Flywheel.KA * perRev, 0);
    }

    private void send(double p) {
        power = p;
        io.setPower(p);
    }

    // ------------------------------------------------------------------------------------------------ readouts

    /** True when the ramp reached the target and the wheel is within {@code TOLERANCE_RPM} of it. */
    public boolean atSpeed() {
        return problem == null && control.atTarget();
    }

    /** The wheel speed in RPM (from the last update). */
    public double rpm() {
        return control.velocity() * Units.SECONDS_PER_MINUTE;
    }

    /** The named speed last asked for, or null (a raw speed, or stopped). */
    public Setpoint setpoint() {
        return setpoint;
    }

    /** The power last sent to the motors. */
    public double power() {
        return power;
    }

    /** The controller, for its readouts (error, applied volts). */
    public KineticMechanismControl control() {
        return control;
    }
}
