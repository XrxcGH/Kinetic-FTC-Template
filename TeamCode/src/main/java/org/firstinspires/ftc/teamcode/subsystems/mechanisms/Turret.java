// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import com.kinetic.Kinetic;
import com.kinetic.KineticGains;
import com.kinetic.KineticMechanismControl;
import com.kinetic.KineticMechanismView;
import com.kinetic.auto.KineticCommand;
import com.kinetic.auto.KineticCommands;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.HubReads;

import static org.firstinspires.ftc.teamcode.subsystems.mechanisms.EncoderWatch.REHOME;

/**
 * A turret that turns left and right from facing forward, in degrees counterclockwise (seen from above), kept between
 * soft limits so its wires never wrap. Every number comes from {@code RobotConstants.Mechanisms.Turret}
 * (configuration names from {@code RobotConstants.Hardware}).
 *
 * <pre>
 *   Turret turret = new Turret(hardwareMap);  // once, at INIT, with the turret facing forward (that is 0 degrees)
 *   turret.aim(30);                           // 30 degrees to the left
 *   turret.update();                          // every loop
 * </pre>
 *
 * <p>Zero: the turret has no homing; it must face forward when the first Turret is built, and that encoder reading is
 * 0 degrees. Zero carries over between OpModes (the encoder is never reset; zero is kept in a static field), so TeleOp
 * keeps the autonomous's zero. When the count does not fit any more ({@link SavedZero}), the turret stays off until the
 * operator sets zero again with the turret facing forward: with {@code OPERATOR_TURRET_ZERO} in TeleOp
 * ({@link #zeroAtRest()}), or with the rehome button during INIT ({@link #zeroHere()}).
 *
 * <p>Soft limits: every target is clamped to {@code MIN_DEG} (clockwise, negative) to {@code MAX_DEG}
 * (counterclockwise), and {@link #manual(double)} power never pushes past them.
 *
 * <p>Control: Kinetic's {@link KineticMechanismControl} (type TURRET) with a trapezoid profile, volt feedforward (kS,
 * kV, kA; no gravity), and PID. Gains, tolerance, and setpoints are read every loop (tunable live); limits, geometry,
 * and the profile when the turret is built. Publishes "Turret/..." through the controller and the drawing
 * "Turret/State" ({@link KineticMechanismView}, seen from above with forward up). The hardware is behind
 * {@link TurretIO}, so unit tests drive this class with a fake.
 */
public class Turret {
    /** The Kinetic topic group and mechanism name. */
    public static final String NAME = "Turret";

    /** The named angles; each reads its value from {@code RobotConstants.Mechanisms.Turret} when used. */
    public enum Setpoint {
        FORWARD;

        /** This angle in degrees, from RobotConstants (tunable live). */
        public double degrees() {
            return RobotConstants.Mechanisms.Turret.FORWARD_DEG;
        }
    }

    /** The turret's hardware: its motor's encoder, the battery, and the motor. */
    public interface TurretIO {
        /** The motor's encoder position in ticks (never reset); NaN while its hub does not answer. */
        double positionTicks();

        /** The motor's encoder velocity in ticks per second. */
        double velocityTicksPerSec();

        /** The battery voltage, or NaN with no reading. */
        double batteryVolts();

        /** Sets the motor power, from -1 to 1 (positive turns counterclockwise). */
        void setPower(double power);
    }

    /** The turret's motor and battery on the robot. Throws if the configured name is missing. */
    public static final class TurretIOHardware implements TurretIO {
        private final DcMotorEx motor;
        private final HubReads hub;
        private final MechanismBattery battery;

        /** Finds and sets up the turret's motor from RobotConstants. */
        public TurretIOHardware(HardwareMap hardwareMap) {
            motor = hardwareMap.get(DcMotorEx.class, RobotConstants.Hardware.TURRET);
            motor.setDirection(RobotConstants.Mechanisms.Turret.DIRECTION);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // no encoder reset: zero carries over
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            hub = HubReads.of(motor);
            battery = new MechanismBattery(hardwareMap);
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
        }
    }

    // ------------------------------------------------------------------------------------------------ drawing

    /** Size of the square drawing canvas in inches. */
    private static final double DRAW_SIZE_IN = 18;
    /** Drawn turret length in inches. */
    private static final double DRAW_LENGTH_IN = 7;
    /** The drawing's angle for forward (up on the canvas). */
    private static final double DRAW_FORWARD_DEG = 90;

    // ------------------------------------------------------------------------------------------------ state

    /** The count at 0 degrees (facing forward), kept from the autonomous into TeleOp. */
    private static final SavedZero ZERO = new SavedZero();
    /** How far (degrees) {@link #zeroAtRest()} moved zero since {@link #zeroHere()}; kept like the zero itself. */
    private static double correctedDeg;
    /** Between two OpModes, or in one loop on top of its speed, the turret may turn this far (degrees). */
    private static final double SLACK_DEG = 10;
    /** The fastest turn that counts as one (degrees per second); a hand is faster than the motor. */
    private static final double FASTEST_DEG_PER_S = 720;
    /** The turret cannot be this far outside its limits: then zero is wrong. */
    private static final double OUTSIDE_DEG = 30;
    static final String ZERO_LOST = "switched off: its angle is not known, because the encoder count started again or the "
            + "turret was turned";

    static final String NO_READING = "switched off: its hub does not answer, so its angle is not known. Check the hub's "
            + "cables";
    /** How far (degrees) all presses of {@link #zeroAtRest()} together may move the zero of a turret that works. */
    private static final double FAR_DEG = 30;
    /** The turret stands still when it stays within this many degrees for this long (seconds). */
    private static final double STILL_DEG = 1, STILL_S = 0.5;

    private final TurretIO io;
    private final KineticMechanismControl control;
    private final KineticMechanismView view;
    private final KineticMechanismView.Ligament barrel;
    private Setpoint setpoint;
    private double goalDeg = Double.NaN;
    private double manualPower = Double.NaN;
    private double power;
    private final EncoderWatch encoderWatch = new EncoderWatch(RobotConstants.Mechanisms.Turret.TICKS_PER_DEG,
            RobotConstants.Mechanisms.Turret.MIN_DEG, RobotConstants.Mechanisms.Turret.MAX_DEG,
            RobotConstants.Mechanisms.Turret.MAX_VELOCITY);
    private static final EncoderWatch.Weight NO_WEIGHT = new EncoderWatch.Weight() {
        @Override
        public double volts(double position) {
            return 0;
        }
    };
    /** Why the turret is switched off; null when all is well. */
    private String problem;
    /** {@link #position()} was read in this OpMode, and counts from the zero that is known now. */
    private boolean measured;
    /** The count around which it stands still, and since when (seconds). */
    private double stillTicks = Double.NaN, stillSinceS = Double.NaN;

    /** The turret on the robot (Robot builds it only when {@code Turret.ENABLED} is true). */
    public Turret(HardwareMap hardwareMap) {
        this(new TurretIOHardware(hardwareMap));
    }

    /** The turret on any {@link TurretIO} (tests use a fake). Zero is set here when none was carried over. */
    public Turret(TurretIO io) {
        if (io == null) throw new IllegalArgumentException("Turret needs a TurretIO");
        EncoderWatch.requireTicks("Turret.TICKS_PER_DEG", RobotConstants.Mechanisms.Turret.TICKS_PER_DEG);
        this.io = io;
        control = new KineticMechanismControl(NAME, KineticMechanismControl.Type.TURRET)
                .units("deg")
                .ticksPerUnit(RobotConstants.Mechanisms.Turret.TICKS_PER_DEG)
                .softLimits(RobotConstants.Mechanisms.Turret.MIN_DEG, RobotConstants.Mechanisms.Turret.MAX_DEG)
                .maxPower(RobotConstants.Mechanisms.Turret.MAX_POWER)
                .profile(RobotConstants.Mechanisms.Turret.MAX_VELOCITY,
                        RobotConstants.Mechanisms.Turret.MAX_ACCELERATION);
        control.gains().gravity(KineticGains.Gravity.NONE);
        applyGains();
        if (!ZERO.known()) {
            zeroHere();
        } else if (ZERO.carryOver(io.positionTicks(), SLACK_DEG * RobotConstants.Mechanisms.Turret.TICKS_PER_DEG)) {
            encoderWatch.restart(false, ZERO.rightWay());
        } else {
            problem = ZERO_LOST; // zero is forgotten, so the next INIT sets it
        }
        view = Kinetic.mechanismView(NAME, DRAW_SIZE_IN, DRAW_SIZE_IN);
        barrel = view.root("Center", DRAW_SIZE_IN / 2, DRAW_SIZE_IN / 2)
                .ligament("Turret", DRAW_LENGTH_IN, DRAW_FORWARD_DEG).weight(6);
    }

    // ------------------------------------------------------------------------------------------------ commands

    /**
     * Turns to a named angle (followed live when its value is tuned). update() does the turning; the new goal counts
     * at once, so {@link #atTarget()} is false until the turret gets there (a command finishes on the new turn, not
     * the last one).
     */
    public void aim(Setpoint s) {
        if (s == null) return;
        setpoint = s;
        goalDeg = Double.NaN;
        manualPower = Double.NaN;
        control.goTo(s.degrees());
        encoderWatch.ask();
    }

    /** Turns to an angle in degrees (counterclockwise positive), clamped to the soft limits. NaN is ignored. */
    public void aim(double degrees) {
        if (Double.isNaN(degrees) || Double.isInfinite(degrees)) return;
        setpoint = null;
        goalDeg = degrees;
        manualPower = Double.NaN;
        control.goTo(degrees);
        encoderWatch.ask();
    }

    /**
     * Turns at this power (-1 to 1, counterclockwise positive; a driver's stick), clamped to {@code MAX_POWER} and 0
     * toward a soft limit the turret is at or past. Holds no angle: call {@link #aim} to hold one again.
     */
    public void manual(double power) {
        setpoint = null;
        goalDeg = Double.NaN;
        manualPower = Double.isNaN(power) ? 0 : power;
        control.power(manualPower);
    }

    /** After an auto ended with an error: holds this angle, or gives no power when it was not read since START. */
    public void holdStill() {
        if (problem != null) return;
        if (measured) aim(position());
        else stop();
    }

    /** Stops driving the motor now (it brakes) and forgets the target. */
    public void stop() {
        setpoint = null;
        goalDeg = Double.NaN;
        manualPower = Double.NaN;
        control.stop();
        send(0);
    }

    /** For autos: starts the turn and finishes at the target (register it with KineticNamedCommands). */
    public KineticCommand command(final Setpoint s) {
        return new KineticCommand() {
            @Override
            public void initialize() {
                aim(s);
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
                // the turret holds the target
            }
        };
    }

    /** Makes the current angle 0 degrees. Only with the turret facing forward. */
    public void zeroHere() {
        double ticks = io.positionTicks();
        if (Double.isNaN(ticks)) {
            problem = NO_READING;
            ZERO.forget();
            return;
        }
        ZERO.set(ticks);
        correctedDeg = 0;
        measured = false;
        problem = null;
        encoderWatch.restart(false, false);
        ZERO.rightWay(false);
        control.stop(); // forgets the last position, so the jump to zero is not read as motion
    }

    /**
     * The operator says that the turret faces forward: this angle is 0 degrees, and a turret that was switched off works
     * again. It turns only when the next goal comes. Returns false and changes nothing when it is not {@link #atRest()}, or
     * when it works and is more than 30 degrees {@link #fromFirstZero()}: that press is a mistake. Nobody else can tell
     * where it faces, so ask only for a long press.
     */
    public boolean zeroAtRest() {
        double moved = problem == null ? fromFirstZero() : 0;
        if (!atRest() || Math.abs(moved) > FAR_DEG) return false;
        stop();
        zeroHere();
        correctedDeg = moved;
        return problem == null;
    }

    /** False while it turns, while it is on its way to a goal, and while its hub does not answer. */
    public boolean atRest() {
        boolean turning = manualPower != 0 && !Double.isNaN(manualPower) || !Double.isNaN(goal()) && !control.atTarget();
        if (turning && problem == null && encoderWatch.notice() == null) return false;
        return KineticCommands.nowS() - stillSinceS >= STILL_S; // a count that is "not a number" never stands still
    }

    /** The angle (degrees) from the zero of INIT, or of the first press after it was switched off, so presses cannot add up. */
    public double fromFirstZero() {
        return correctedDeg + position();
    }

    /** Forgets the zero carried between OpModes, so the next Turret built zeroes where it is (tests; a new robot). */
    public static void forgetZero() {
        ZERO.forget();
    }

    // ------------------------------------------------------------------------------------------------ every loop

    /**
     * During INIT: reads the angle, in degrees from forward, and moves nothing. The Driver Station shows it, so a turret
     * that did not face forward when zero was set is seen before START. NaN while its hub does not answer.
     */
    public double readAngle() {
        double ticks = io.positionTicks();
        checkCount(ticks);
        return (ticks - ZERO.ticks()) / RobotConstants.Mechanisms.Turret.TICKS_PER_DEG;
    }

    /** Whether this count can be used now; switches the turret off when zero is wrong. */
    private boolean checkCount(double ticks) {
        if (problem != null) return false;
        if (Double.isNaN(ticks)) { // its hub does not answer; the next count shows whether zero is still right
            ZERO.noReading(encoderWatch.sentTicksPerS(), 0);
            encoderWatch.noReading();
            control.stop(); // forgets the last position; the goal is sent again when the hub answers
            return false;
        }
        double perDeg = RobotConstants.Mechanisms.Turret.TICKS_PER_DEG;
        SavedZero.Check count = ZERO.check(KineticCommands.nowS(), ticks, SLACK_DEG * perDeg, FASTEST_DEG_PER_S * perDeg,
                encoderWatch.sentTicksPerS());
        if (count == SavedZero.Check.WAIT) return false;
        double at = (ticks - ZERO.ticks()) / perDeg;
        if (count == SavedZero.Check.LOST || at < RobotConstants.Mechanisms.Turret.MIN_DEG - OUTSIDE_DEG
                || at > RobotConstants.Mechanisms.Turret.MAX_DEG + OUTSIDE_DEG) {
            problem = ZERO_LOST;
            ZERO.forget();
            return false;
        }
        return true;
    }

    /** Runs the controller and sets the motor power. Call every loop. */
    public void update() {
        applyGains();
        control.tolerance(RobotConstants.Mechanisms.Turret.TOLERANCE_DEG);
        if (setpoint != null) control.goTo(setpoint.degrees());
        else if (!Double.isNaN(goalDeg)) control.goTo(goalDeg);
        else if (!Double.isNaN(manualPower)) control.power(manualPower);
        double ticks = io.positionTicks();
        if (!(Math.abs(ticks - stillTicks) <= STILL_DEG * RobotConstants.Mechanisms.Turret.TICKS_PER_DEG)) {
            stillTicks = ticks;
            stillSinceS = KineticCommands.nowS();
        }
        if (!checkCount(ticks)) {
            send(0);
            return;
        }
        double p = control.update(ticks - ZERO.ticks(), io.velocityTicksPerSec(), io.batteryVolts());
        measured = true;
        double wanted = control.appliedVolts();
        double volts = encoderWatch.step(KineticCommands.nowS(), ticks, control.position(), goal(),
                RobotConstants.Mechanisms.Turret.TOLERANCE_DEG, wanted, RobotConstants.Mechanisms.Turret.KS, RobotConstants.Mechanisms.Turret.KV, NO_WEIGHT);
        if (Double.isNaN(volts)) {
            problem = encoderWatch.problem(NAME, false); // nobody knows the turret's angle any more
            ZERO.forget();
            send(0);
        } else {
            ZERO.rightWay(encoderWatch.rightWay());
            send(volts == wanted ? p : MechanismBattery.clamp(volts / MechanismBattery.orNominal(io.batteryVolts()),
                    RobotConstants.Mechanisms.Turret.MAX_POWER));
        }
        barrel.angle(DRAW_FORWARD_DEG + control.position()).targetAngle(DRAW_FORWARD_DEG + goal()); // NaN hides
        view.send();
    }

    private void applyGains() {
        control.gains().set(RobotConstants.Mechanisms.Turret.KP, RobotConstants.Mechanisms.Turret.KI,
                RobotConstants.Mechanisms.Turret.KD, RobotConstants.Mechanisms.Turret.KS,
                RobotConstants.Mechanisms.Turret.KV, RobotConstants.Mechanisms.Turret.KA, 0);
    }

    private void send(double p) {
        power = p;
        io.setPower(p);
    }

    // ------------------------------------------------------------------------------------------------ readouts

    /** True when the turn is finished at the target (false while driven by {@link #manual(double)}). */
    public boolean atTarget() {
        return problem == null && control.atTarget();
    }

    /** Why the turret is switched off, in plain words for the Driver Station; null when all is well. */
    public String problem() {
        if (problem == null) return null;
        return problem.contains(REHOME) ? problem.replace(REHOME, zeroAgain()) : problem + ". Then " + zeroAgain();
    }

    /** Why the turret stopped before its goal, for the Driver Station; null otherwise. */
    public String notice() {
        String notice = problem == null ? encoderWatch.notice() : null;
        return notice == null ? null : notice.replace(REHOME, "press STOP, turn the turret to face forward, press INIT, and "
                + holdRehome() + ". A zero set at the wrong angle is worse than a turret that is off. In a match, a button for "
                + "the other direction may still turn it");
    }

    /** What to do with the rehome button at INIT, also when no button has that job. */
    public static String holdRehome() {
        return RobotConstants.Controls.OPERATOR_REHOME == RobotConstants.Button.NONE
                ? "hold the rehome button for 1 second (set OPERATOR_REHOME in RobotConstants first)"
                : "hold " + RobotConstants.Controls.OPERATOR_REHOME + " for 1 second";
    }

    /** How to start the turret again; the watch says "rehome", but the turret has no stop to look for. */
    private static String zeroAgain() {
        RobotConstants.Button zero = RobotConstants.Controls.OPERATOR_TURRET_ZERO;
        return "turn the turret to face forward, and " + (zero == RobotConstants.Button.NONE ? ""
                : "hold " + zero + " for 1 second in TeleOp, or ")
                + "press INIT again. A zero set at the wrong angle is worse than a turret that is off";
    }

    /** The turret's angle in degrees, counterclockwise from forward (from the last update). */
    public double position() {
        return control.position();
    }

    /**
     * The target angle in degrees after the soft limits, or NaN with no aim (before the first, under
     * {@link #manual(double)} power, and after {@link #stop()}).
     */
    public double goal() {
        return setpoint == null && Double.isNaN(goalDeg) ? Double.NaN : control.goal();
    }

    /** The named angle last asked for, or null (a raw angle, manual, or stopped). */
    public Setpoint setpoint() {
        return setpoint;
    }

    /** The power last sent to the motor. */
    public double power() {
        return power;
    }

    /** The controller, for its readouts (error, applied volts, time left). */
    public KineticMechanismControl control() {
        return control;
    }
}
