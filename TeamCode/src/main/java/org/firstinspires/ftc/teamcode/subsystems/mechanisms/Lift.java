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
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.HubReads;

/**
 * A linear slide lifted by one or two motors, in inches above its bottom stop. Every number comes from
 * {@code RobotConstants.Mechanisms.Lift} (configuration names from {@code RobotConstants.Hardware}).
 *
 * <pre>
 *   Lift lift = new Lift(hardwareMap);        // once, at INIT (Robot builds it when Lift.ENABLED is true)
 *   lift.goTo(Lift.Setpoint.SCORE);           // any time: the move starts once zero is known
 *   lift.update();                            // every loop after START: homes first, then moves
 * </pre>
 *
 * <p>Control: Kinetic's {@link KineticMechanismControl} (type LIFT) with a trapezoid profile ({@code MAX_VELOCITY},
 * {@code MAX_ACCELERATION}), volt feedforward with a constant gravity term (kS, kG, kV, kA), and PID (kP, kI, kD). The
 * gains and the setpoints are read every loop, so a value tuned live in the Kinetic app takes effect at once; limits,
 * geometry, and the profile are read when the lift is built.
 *
 * <p>Homing: the first {@link #update()} drives down at {@code HOME_VOLTS} until the bottom limit switch reads pressed
 * ({@code HAS_LIMIT_SWITCH}) or, with no switch, until the encoder stalls; that position is zero. Homing moves the lift,
 * so call update() only after START (no motor may move during INIT). Zero carries over: the encoder is never reset and
 * zero is kept in a static field, so TeleOp keeps the zero that the autonomous found. When the count does not fit any more
 * ({@link SavedZero}: a hub that lost power, or a robot that was restarted), the lift homes again, and a pressed switch
 * corrects a wrong zero ({@link BottomSwitch}). While the switch reads pressed,
 * the lift never drives further down.
 *
 * <p>Safety: when the motors push but the encoder does not count, {@link EncoderWatch} switches the lift off, and
 * {@link #problem()} says why.
 *
 * <p>The motors run in RUN_WITHOUT_ENCODER (the gains are volts; the hub's own speed loop would stack under this one)
 * and brake at zero power. Publishes "Lift/..." through the controller (Setpoint, Goal, Measured, Output, AtTarget,
 * Error, Velocity, and AppliedVolts) and the drawing "Lift/State" ({@link KineticMechanismView}).
 *
 * <p>The hardware is behind {@link LiftIO}, so unit tests drive this class with a fake.
 */
public class Lift {
    /** The Kinetic topic group and mechanism name. */
    public static final String NAME = "Lift";

    /** The named positions; each reads its value from {@code RobotConstants.Mechanisms.Lift} when used. */
    public enum Setpoint {
        STOW, INTAKE, SCORE;

        /** This position in inches, from RobotConstants (tunable live). */
        public double inches() {
            switch (this) {
                case INTAKE:
                    return RobotConstants.Mechanisms.Lift.INTAKE_IN;
                case SCORE:
                    return RobotConstants.Mechanisms.Lift.SCORE_IN;
                case STOW:
                default:
                    return RobotConstants.Mechanisms.Lift.STOW_IN;
            }
        }
    }

    /** The lift's hardware: the encoder on the left motor, the bottom limit switch, the battery, and the motors. */
    public interface LiftIO {
        /** The left motor's encoder position in ticks (never reset); NaN while its hub does not answer. */
        double positionTicks();

        /** The left motor's encoder velocity in ticks per second. */
        double velocityTicksPerSec();

        /** True while the bottom limit switch reads pressed; false with no switch. */
        boolean limitPressed();

        /** The battery voltage, or NaN with no reading. */
        double batteryVolts();

        /** Sets both motors to this power, from -1 to 1 (positive lifts). */
        void setPower(double power);
    }

    /** The lift's motors, limit switch, and battery on the robot. Throws if a configured name is missing. */
    public static final class LiftIOHardware implements LiftIO {
        private final DcMotorEx left;
        private final DcMotorEx right;
        private final DigitalChannel limit;
        private final HubReads hub;
        private final HubReads limitHub;
        private final MechanismBattery battery;

        /** Finds and sets up the lift's devices from RobotConstants. */
        public LiftIOHardware(HardwareMap hardwareMap) {
            left = motor(hardwareMap, RobotConstants.Hardware.LIFT_LEFT, RobotConstants.Mechanisms.Lift.LEFT_DIRECTION);
            right = RobotConstants.Mechanisms.Lift.HAS_RIGHT_MOTOR
                    ? motor(hardwareMap, RobotConstants.Hardware.LIFT_RIGHT,
                    RobotConstants.Mechanisms.Lift.RIGHT_DIRECTION)
                    : null;
            if (RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH) {
                limit = hardwareMap.get(DigitalChannel.class, RobotConstants.Hardware.LIFT_LIMIT);
                limit.setMode(DigitalChannel.Mode.INPUT);
            } else {
                limit = null;
            }
            hub = HubReads.of(left);
            limitHub = limit == null ? hub : HubReads.of(limit);
            battery = new MechanismBattery(hardwareMap);
        }

        private static DcMotorEx motor(HardwareMap hardwareMap, String name, DcMotorSimple.Direction direction) {
            DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);
            m.setDirection(direction);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // no encoder reset: zero carries over
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            return m;
        }

        @Override
        public double positionTicks() {
            return hub.orNaN(left.getCurrentPosition());
        }

        @Override
        public double velocityTicksPerSec() {
            return hub.orNaN(left.getVelocity());
        }

        @Override
        public boolean limitPressed() {
            return limit != null && limitHub.answers()
                    && limit.getState() == RobotConstants.Mechanisms.Lift.LIMIT_PRESSED_STATE;
        }

        @Override
        public double batteryVolts() {
            return battery.volts();
        }

        @Override
        public void setPower(double power) {
            // sent every loop: the SDK skips repeats by itself, and sends again after a hub lost power for a moment
            left.setPower(power);
            if (right != null) right.setPower(power);
        }
    }

    // ------------------------------------------------------------------------------------------------ drawing

    /** Width of the drawing canvas in inches. */
    private static final double DRAW_WIDTH_IN = 12;
    /** Drawn height of the fixed stage (the lift's travel is added on top). */
    private static final double DRAW_BASE_IN = 4;

    // ------------------------------------------------------------------------------------------------ state

    /** The count at zero, kept from the autonomous into TeleOp. */
    private static final SavedZero ZERO = new SavedZero();
    /** Between two OpModes, or in one loop on top of its speed, the lift may move this far (inches). */
    private static final double SLACK_IN = 2;
    /** The switch may stay pressed while the lift goes up this far. */
    private static final double SWITCH_IN = 2;
    /** A smaller difference between the switch and zero is left alone. */
    private static final double CORRECT_IN = 0.5;
    /** The lift cannot be this far outside its limits: then zero is wrong. */
    private static final double OUTSIDE_IN = 3;

    private final LiftIO io;
    private final KineticMechanismControl control;
    private final Homing homing = new Homing(directionNames());
    private final BottomSwitch bottomSwitch = new BottomSwitch();
    /** False after an auto ended with an error: the lift then stays off instead of homing. */
    private boolean mayHome = true;
    /** {@link #position()} was read in this OpMode, and counts from the zero that is known now. */
    private boolean measured;
    /** Zero was lost while the lift was in use, and it is not found again yet. */
    private boolean zeroLost;
    private final EncoderWatch encoderWatch = new EncoderWatch(RobotConstants.Mechanisms.Lift.TICKS_PER_IN,
            RobotConstants.Mechanisms.Lift.MIN_IN, RobotConstants.Mechanisms.Lift.MAX_IN,
            RobotConstants.Mechanisms.Lift.MAX_VELOCITY);
    private final EncoderWatch.Weight weight = new EncoderWatch.Weight() {
        @Override
        public double volts(double position) {
            return RobotConstants.Mechanisms.Lift.KG;
        }
    };
    private final KineticMechanismView view;
    private final KineticMechanismView.Ligament stage;
    private Setpoint setpoint;
    private double goalIn = Double.NaN;
    private double power;

    /** The lift on the robot (Robot builds it only when {@code Lift.ENABLED} is true). */
    public Lift(HardwareMap hardwareMap) {
        this(new LiftIOHardware(hardwareMap));
    }

    /** The lift on any {@link LiftIO} (tests use a fake). */
    public Lift(LiftIO io) {
        if (io == null) throw new IllegalArgumentException("Lift needs a LiftIO");
        EncoderWatch.requireTicks("Lift.TICKS_PER_IN", RobotConstants.Mechanisms.Lift.TICKS_PER_IN);
        this.io = io;
        control = new KineticMechanismControl(NAME, KineticMechanismControl.Type.LIFT)
                .units("in")
                .ticksPerUnit(RobotConstants.Mechanisms.Lift.TICKS_PER_IN)
                .softLimits(RobotConstants.Mechanisms.Lift.MIN_IN, RobotConstants.Mechanisms.Lift.MAX_IN)
                .maxPower(RobotConstants.Mechanisms.Lift.MAX_POWER)
                .profile(RobotConstants.Mechanisms.Lift.MAX_VELOCITY, RobotConstants.Mechanisms.Lift.MAX_ACCELERATION);
        control.gains().gravity(KineticGains.Gravity.STATIC);
        encoderWatch.direction = directionNames();
        applyGains();
        if (ZERO.known() && ZERO.carryOver(io.positionTicks(), SLACK_IN * RobotConstants.Mechanisms.Lift.TICKS_PER_IN)) {
            homing.markHomed();
            encoderWatch.restart(false, ZERO.rightWay());
        }
        double top = Math.max(RobotConstants.Mechanisms.Lift.MAX_IN, 0);
        view = Kinetic.mechanismView(NAME, DRAW_WIDTH_IN, DRAW_BASE_IN + top + 2);
        stage = view.root("Base", DRAW_WIDTH_IN / 2, 1).ligament("Stage", DRAW_BASE_IN, 90).minLength(DRAW_BASE_IN)
                .weight(6);
    }

    /** The constants that turn the lift's motors around, for the messages. */
    private static String directionNames() {
        return "Mechanisms.Lift.LEFT_DIRECTION"
                + (RobotConstants.Mechanisms.Lift.HAS_RIGHT_MOTOR ? " and RIGHT_DIRECTION" : "");
    }

    // ------------------------------------------------------------------------------------------------ commands

    /**
     * Moves to a named position (followed live when its value is tuned). update() does the moving; the new goal counts
     * at once, so {@link #atTarget()} is false until the lift gets there (a command finishes on the new move, not the
     * last one).
     */
    public void goTo(Setpoint s) {
        if (s == null) return;
        mayHome = true;
        setpoint = s;
        goalIn = Double.NaN;
        control.goTo(s.inches());
        encoderWatch.ask();
    }

    /** Moves to a position in inches, kept inside {@code MIN_IN} to {@code MAX_IN}. NaN is ignored. */
    public void goTo(double inches) {
        if (Double.isNaN(inches) || Double.isInfinite(inches)) return;
        mayHome = true;
        setpoint = null;
        goalIn = inches;
        control.goTo(inches);
        encoderWatch.ask();
    }

    /**
     * After an auto ended with an error: holds this place. Gives no power (it brakes) while its place is not known:
     * before zero is found (no homing), and when its hub has not answered since START.
     */
    public void holdStill() {
        if (homing.homed() && measured) {
            goTo(position());
        } else {
            stop();
            homing.noReading(); // the motor is off now, so the next command times a new homing from its start
        }
        mayHome = false;
    }

    /** Stops driving the motors now (they brake) and forgets the target. Homing still runs on the next update(). */
    public void stop() {
        setpoint = null;
        goalIn = Double.NaN;
        control.stop();
        send(0);
    }

    /** For autos: starts the move and finishes at the target (register it with KineticNamedCommands). */
    public KineticCommand command(final Setpoint s) {
        return new KineticCommand() {
            @Override
            public void initialize() {
                goTo(s);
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
                // the lift holds the target
            }
        };
    }

    /** Sets zero here. Only with the lift resting on its bottom stop. Does nothing while its hub does not answer. */
    public void zeroHere() {
        double ticks = io.positionTicks();
        if (!Double.isNaN(ticks)) setZero(ticks);
    }

    /** Forgets zero, so the next update() homes again (for example after a belt slipped). */
    public void rehome() {
        mayHome = true;
        homeAgain();
    }

    private void homeAgain() {
        ZERO.forget();
        control.stop();
        homing.restart();
    }

    /**
     * The count or the height is impossible, so zero is wrong: a hub that lost power for a moment counts from 0 again.
     * No power in this loop. From the next one on, homing finds zero, so the mechanism moves down slowly, and then goes on
     * to its goal.
     */
    private void loseZero() {
        homeAgain();
        zeroLost = true;
        send(0);
        try {
            Kinetic.log("warn", NAME, "The encoder count started again or does not fit, so it homes again.");
        } catch (RuntimeException ignored) {
            // the log line is a courtesy
        }
    }

    /**
     * The hub does not answer, so there is no count, no speed, and no switch. No power, and nothing is decided from what
     * was read before: the next count shows whether zero is still right.
     */
    private void noReading() {
        ZERO.noReading(encoderWatch.sentTicksPerS(), encoderWatch.ticksPerS(RobotConstants.Mechanisms.Lift.KG));
        homing.noReading();
        bottomSwitch.noReading();
        encoderWatch.noReading();
        control.stop(); // forgets the last position; the goal is sent again when the hub answers
        send(0);
    }

    /** Forgets the zero carried between OpModes, so the next Lift built homes (tests; a new robot). */
    public static void forgetZero() {
        ZERO.forget();
    }

    // ------------------------------------------------------------------------------------------------ every loop

    /** Homes when zero is not known, else runs the controller and sets the motor power. Call every loop after START. */
    public void update() {
        double pos = io.positionTicks();
        double vel = io.velocityTicksPerSec();
        double batt = io.batteryVolts();
        boolean bottom = RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH && io.limitPressed();
        double perUnit = RobotConstants.Mechanisms.Lift.TICKS_PER_IN;
        if (Double.isNaN(pos)) {
            noReading();
            draw();
            return;
        }
        if (homing.homed()) {
            SavedZero.Check count = ZERO.check(KineticCommands.nowS(), pos, SLACK_IN * perUnit,
                    3 * RobotConstants.Mechanisms.Lift.MAX_VELOCITY * perUnit, encoderWatch.sentTicksPerS());
            if (count == SavedZero.Check.WAIT) {
                send(0); // the next loops tell whether the count started again
                draw();
                return;
            }
            if (count == SavedZero.Check.LOST) {
                loseZero();
                draw();
                return;
            }
            BottomSwitch.Says says = bottomSwitch.step(KineticCommands.nowS(), bottom, pos, SWITCH_IN * perUnit);
            if (says == BottomSwitch.Says.STUCK) {
                giveUp(BottomSwitch.stuckMessage(NAME));
                draw();
                return;
            }
            double at = (pos - ZERO.ticks()) / perUnit;
            if (says == BottomSwitch.Says.ZERO_HERE && Math.abs(at) > CORRECT_IN) {
                correctZero(pos);
            } else if (at < Math.min(0, RobotConstants.Mechanisms.Lift.MIN_IN) - OUTSIDE_IN
                    || at > RobotConstants.Mechanisms.Lift.MAX_IN + OUTSIDE_IN) {
                loseZero();
                draw();
                return;
            }
        }
        if (!homing.homed()) {
            if (!mayHome) {
                send(0);
                draw();
                return;
            }
            Homing.State s = homing.step(KineticCommands.nowS(), RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH,
                    bottom, vel, RobotConstants.Mechanisms.Lift.HOME_STALL_TPS,
                    RobotConstants.Mechanisms.Lift.HOME_STALL_S, RobotConstants.Mechanisms.Lift.HOME_TIMEOUT_S);
            if (s == Homing.State.HOMED) {
                setZero(pos);
                send(0);
            } else if (s == Homing.State.HOMING) {
                send(MechanismBattery.clamp(-RobotConstants.Mechanisms.Lift.HOME_VOLTS
                        / MechanismBattery.orNominal(batt), RobotConstants.Mechanisms.Lift.MAX_POWER));
            } else {
                send(0);
            }
            draw();
            return;
        }
        applyGains();
        control.tolerance(RobotConstants.Mechanisms.Lift.TOLERANCE_IN).limitReverse(bottom);
        if (setpoint != null) control.goTo(setpoint.inches());
        else if (!Double.isNaN(goalIn)) control.goTo(goalIn);
        double p = control.update(pos - ZERO.ticks(), vel, batt);
        measured = true;
        double wanted = control.appliedVolts();
        double volts = Double.isNaN(goal()) ? wanted : encoderWatch.step(KineticCommands.nowS(), pos, control.position(),
                goal(), RobotConstants.Mechanisms.Lift.TOLERANCE_IN, wanted, RobotConstants.Mechanisms.Lift.KS, RobotConstants.Mechanisms.Lift.KV, weight);
        if (Double.isNaN(volts)) {
            giveUp(encoderWatch.problem(NAME, !RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH));
        } else {
            ZERO.rightWay(encoderWatch.rightWay());
            send(volts == wanted ? p : MechanismBattery.clamp(volts / MechanismBattery.orNominal(batt),
                    RobotConstants.Mechanisms.Lift.MAX_POWER));
        }
        draw();
    }

    /**
     * Switches the lift off for this reason (its encoder does not count, for example): nobody knows how high it is, so
     * zero is forgotten too. The motors get no power and brake. A brake only slows a raised lift: a heavy one can slide
     * down by itself, so keep hands out from under it. It stays off until {@link #rehome()} or the next OpMode.
     */
    private void giveUp(String why) {
        ZERO.forget();
        control.stop();
        homing.fail(why);
        zeroLost = false;
        send(0);
    }

    private void send(double p) {
        power = p;
        io.setPower(p);
    }

    private void applyGains() {
        control.gains().set(RobotConstants.Mechanisms.Lift.KP, RobotConstants.Mechanisms.Lift.KI,
                RobotConstants.Mechanisms.Lift.KD, RobotConstants.Mechanisms.Lift.KS,
                RobotConstants.Mechanisms.Lift.KV, RobotConstants.Mechanisms.Lift.KA,
                RobotConstants.Mechanisms.Lift.KG);
    }

    /** The switch says that this is the bottom, whatever the count says. */
    private void correctZero(double ticks) {
        ZERO.set(ticks);
        encoderWatch.restart(false, encoderWatch.rightWay());
        control.stop(); // forgets the last position, so the jump to zero is not read as motion
    }

    private void setZero(double ticks) {
        ZERO.set(ticks);
        homing.markHomed();
        measured = false;
        zeroLost = false;
        bottomSwitch.homed();
        encoderWatch.restart(true, false);
        ZERO.rightWay(false);
        control.stop(); // forgets the last position, so the jump to zero is not read as motion
    }

    private void draw() {
        boolean homed = homing.homed();
        double goal = goal();
        stage.length(homed ? DRAW_BASE_IN + control.position() : Double.NaN)
                .targetLength(homed && !Double.isNaN(goal) ? DRAW_BASE_IN + goal : Double.NaN);
        view.send();
    }

    // ------------------------------------------------------------------------------------------------ readouts

    /** True when zero is known and the move is finished at the target. */
    public boolean atTarget() {
        return homing.homed() && control.atTarget();
    }

    /** True once zero is known. */
    public boolean isHomed() {
        return homing.homed();
    }

    /** True when the lift gave up: homing failed, or its encoder did not count (the motors are off; see problem()). */
    public boolean homingFailed() {
        return homing.state() == Homing.State.FAILED;
    }

    /** Why the lift is switched off, in plain words for the Driver Station; null when all is well. */
    public String problem() {
        return homing.problem();
    }

    /**
     * What the lift does while it looks for its zero again, or why it stopped before its goal, for the Driver Station;
     * null otherwise.
     */
    public String notice() {
        if (homing.homed()) return encoderWatch.notice();
        if (!zeroLost || homing.state() != Homing.State.HOMING) return null;
        return mayHome ? "its height is not known any more, so it homes again. It moves down slowly, "
                + "and then it can go back up by itself: keep hands away"
                : "its height is not known any more, so it gets no power";
    }

    /** Where the lift is, in inches above zero (from the last update). */
    public double position() {
        return control.position();
    }

    /**
     * The target in inches (clamped to the limits), or NaN with no target (before the first move after homing, and
     * after {@link #stop()}).
     */
    public double goal() {
        return setpoint == null && Double.isNaN(goalIn) ? Double.NaN : control.goal();
    }

    /** The named position last asked for, or null (a raw position, or stopped). */
    public Setpoint setpoint() {
        return setpoint;
    }

    /** The power last sent to the motors (homing included). */
    public double power() {
        return power;
    }

    /** The controller, for its readouts (error, applied volts, time left). */
    public KineticMechanismControl control() {
        return control;
    }
}
