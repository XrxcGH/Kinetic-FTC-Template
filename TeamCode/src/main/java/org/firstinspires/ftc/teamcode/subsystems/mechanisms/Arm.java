// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import com.kinetic.Kinetic;
import com.kinetic.KineticGains;
import com.kinetic.KineticInput;
import com.kinetic.KineticMechanismControl;
import com.kinetic.KineticMechanismView;
import com.kinetic.auto.KineticCommand;
import com.kinetic.auto.KineticCommands;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.HubReads;

/**
 * A motor-driven arm that swings up from a bottom stop, in degrees, written in the IO layer shape: the hardware is
 * read into an {@link ArmInputs} object once per loop, the inputs are published with {@code Kinetic.inputs}, and the
 * control reads only the inputs. Every number comes from {@code RobotConstants.Mechanisms.Arm} (configuration names
 * from {@code RobotConstants.Hardware}).
 *
 * <pre>
 *   Arm arm = new Arm(hardwareMap);           // once, at INIT (or new Arm(io) with any ArmIO: a fake, a simulation)
 *   arm.goTo(Arm.Setpoint.SCORE);             // any time: the move starts once zero is known
 *   arm.update();                             // every loop after START: inputs, homing, control, output
 * </pre>
 *
 * <p>Each {@link #update()}: {@code io.updateInputs(inputs)}, then {@code Kinetic.inputs("Arm", inputs)} (the topics
 * "Arm/positionTicks", "Arm/velocityTicks", "Arm/batteryVolts", "Arm/limitPressed", and "Arm/motorVolts"), then homing
 * or the controller, then {@code io.setVolts(...)}. Because the control never touches the hardware, the same class
 * runs on the robot ({@link ArmIOHardware}), in unit tests (a fake {@link ArmIO}), and against a simulated arm. No
 * AdvantageKit and no annotation processor: plain Java 8, so it also works in OnBot Java.
 *
 * <p>Control: Kinetic's {@link KineticMechanismControl} (type ARM) with a trapezoid profile, volt feedforward with a
 * cosine gravity term (kG, which other libraries call kCos, scaled by the cosine of the angle from
 * {@code HORIZONTAL_DEG}), and PID. Gains and setpoints are read every loop (tunable live); limits, geometry, and the
 * profile are read when the arm is built.
 *
 * <p>Homing: the first update() drives down at {@code HOME_VOLTS} until the bottom limit switch reads pressed
 * ({@code HAS_LIMIT_SWITCH}) or, with no switch, until the encoder stalls on the bottom stop; that angle is zero.
 * Homing moves the arm, so call update() only after START. Zero carries over between OpModes (the encoder is never
 * reset; zero is kept in a static field). While the switch reads pressed, the arm never drives further down.
 *
 * <p>Publishes "Arm/..." through the controller (Setpoint, Goal, Measured, Output, AtTarget, Error, Velocity, and
 * AppliedVolts), the inputs above, and the drawing "Arm/State" ({@link KineticMechanismView}).
 */
public class Arm {
    /** The Kinetic topic group and mechanism name. */
    public static final String NAME = "Arm";

    /** The named angles; each reads its value from {@code RobotConstants.Mechanisms.Arm} when used. */
    public enum Setpoint {
        STOW, INTAKE, SCORE;

        /** This angle in degrees, from RobotConstants (tunable live). */
        public double degrees() {
            switch (this) {
                case INTAKE:
                    return RobotConstants.Mechanisms.Arm.INTAKE_DEG;
                case SCORE:
                    return RobotConstants.Mechanisms.Arm.SCORE_DEG;
                case STOW:
                default:
                    return RobotConstants.Mechanisms.Arm.STOW_DEG;
            }
        }
    }

    // ------------------------------------------------------------------------------------------------ IO layer

    /**
     * Everything the arm reads from its hardware in one loop. Public fields, so {@code Kinetic.inputs} publishes each
     * one as "Arm/&lt;field&gt;" (only changed values are sent). The names differ from the controller's own leaves
     * (Position, Velocity, AppliedVolts) so the two never mix in the app.
     */
    public static class ArmInputs {
        /** The motor's encoder position in ticks (never reset; zero is applied by the Arm). */
        @KineticInput(units = "ticks")
        public double positionTicks;
        /** The motor's encoder velocity in ticks per second. */
        @KineticInput(units = "ticks/s")
        public double velocityTicks;
        /** The battery voltage, or NaN with no reading yet. */
        @KineticInput(units = "V")
        public double batteryVolts = Double.NaN;
        /** True while the bottom limit switch reads pressed; false with no switch. */
        public boolean limitPressed;
        /** The volts last sent to the motor (power times the battery volts). */
        @KineticInput(units = "V")
        public double motorVolts;
    }

    /** The arm's hardware: fills the inputs and takes the output in volts. */
    public interface ArmIO {
        /** Reads every sensor into {@code inputs} (called once per loop, before anything reads them). */
        void updateInputs(ArmInputs inputs);

        /**
         * Drives the motor at this many volts (positive swings up): the power is the volts divided by the battery
         * volts reported in the last {@link #updateInputs}, clamped to -1..1.
         */
        void setVolts(double volts);
    }

    /** The arm's motor, limit switch, and battery on the robot. Throws if a configured name is missing. */
    public static final class ArmIOHardware implements ArmIO {
        private final DcMotorEx motor;
        private final DigitalChannel limit;
        private final HubReads hub;
        private final HubReads limitHub;
        private final MechanismBattery battery;
        private double batteryVolts = Double.NaN;
        private double motorVolts;

        /** Finds and sets up the arm's devices from RobotConstants. */
        public ArmIOHardware(HardwareMap hardwareMap) {
            motor = hardwareMap.get(DcMotorEx.class, RobotConstants.Hardware.ARM);
            motor.setDirection(RobotConstants.Mechanisms.Arm.DIRECTION);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // no encoder reset: zero carries over
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            if (RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH) {
                limit = hardwareMap.get(DigitalChannel.class, RobotConstants.Hardware.ARM_LIMIT);
                limit.setMode(DigitalChannel.Mode.INPUT);
            } else {
                limit = null;
            }
            hub = HubReads.of(motor);
            limitHub = limit == null ? hub : HubReads.of(limit);
            battery = new MechanismBattery(hardwareMap);
        }

        @Override
        public void updateInputs(ArmInputs inputs) {
            inputs.positionTicks = hub.orNaN(motor.getCurrentPosition());
            inputs.velocityTicks = hub.orNaN(motor.getVelocity());
            batteryVolts = battery.volts();
            inputs.batteryVolts = batteryVolts;
            inputs.limitPressed = limit != null && limitHub.answers()
                    && limit.getState() == RobotConstants.Mechanisms.Arm.LIMIT_PRESSED_STATE;
            inputs.motorVolts = motorVolts;
        }

        @Override
        public void setVolts(double volts) {
            double batt = MechanismBattery.orNominal(batteryVolts);
            double power = MechanismBattery.clamp(volts / batt, 1);
            motorVolts = power * batt;
            // sent every loop: the SDK skips repeats by itself, and sends again after a hub lost power for a moment
            motor.setPower(power);
        }
    }

    // ------------------------------------------------------------------------------------------------ drawing

    /** Size of the square drawing canvas in inches (the arm swings around its middle). */
    private static final double DRAW_SIZE_IN = 30;
    /** Drawn arm length in inches. */
    private static final double DRAW_LENGTH_IN = 12;

    // ------------------------------------------------------------------------------------------------ state

    /** The count at zero, kept from the autonomous into TeleOp. */
    private static final SavedZero ZERO = new SavedZero();
    /** Between two OpModes, or in one loop on top of its speed, the arm may move this far (degrees). */
    private static final double SLACK_DEG = 10;
    /** The switch may stay pressed while the arm goes up this far. */
    private static final double SWITCH_DEG = 20;
    /** A smaller difference between the switch and zero is left alone. */
    private static final double CORRECT_DEG = 3;
    /** The arm cannot be this far outside its limits: then zero is wrong. */
    private static final double OUTSIDE_DEG = 20;

    private final ArmIO io;
    private final ArmInputs inputs = new ArmInputs();
    private final KineticMechanismControl control;
    private final Homing homing = new Homing("Mechanisms.Arm.DIRECTION");
    private final BottomSwitch bottomSwitch = new BottomSwitch();
    /** False after an auto ended with an error: the arm then stays off instead of homing. */
    private boolean mayHome = true;
    /** {@link #position()} was read in this OpMode, and counts from the zero that is known now. */
    private boolean measured;
    /** Zero was lost while the arm was in use, and it is not found again yet. */
    private boolean zeroLost;
    private final EncoderWatch encoderWatch = new EncoderWatch(RobotConstants.Mechanisms.Arm.TICKS_PER_DEG,
            RobotConstants.Mechanisms.Arm.MIN_DEG, RobotConstants.Mechanisms.Arm.MAX_DEG,
            RobotConstants.Mechanisms.Arm.MAX_VELOCITY);
    private final EncoderWatch.Weight weight = new EncoderWatch.Weight() {
        @Override
        public double volts(double position) {
            return RobotConstants.Mechanisms.Arm.KG
                    * Math.cos(Math.toRadians(position - RobotConstants.Mechanisms.Arm.HORIZONTAL_DEG));
        }
    };
    private final KineticMechanismView view;
    private final KineticMechanismView.Ligament link;
    private Setpoint setpoint;
    private double goalDeg = Double.NaN;
    private double volts;

    /** The arm on the robot (Robot builds it only when {@code Arm.ENABLED} is true). */
    public Arm(HardwareMap hardwareMap) {
        this(new ArmIOHardware(hardwareMap));
    }

    /** The arm on any {@link ArmIO} (a fake in unit tests, a simulated arm in simulation tests). */
    public Arm(ArmIO io) {
        if (io == null) throw new IllegalArgumentException("Arm needs an ArmIO");
        EncoderWatch.requireTicks("Arm.TICKS_PER_DEG", RobotConstants.Mechanisms.Arm.TICKS_PER_DEG);
        this.io = io;
        control = new KineticMechanismControl(NAME, KineticMechanismControl.Type.ARM)
                .units("deg")
                .ticksPerUnit(RobotConstants.Mechanisms.Arm.TICKS_PER_DEG)
                .softLimits(RobotConstants.Mechanisms.Arm.MIN_DEG, RobotConstants.Mechanisms.Arm.MAX_DEG)
                .maxPower(RobotConstants.Mechanisms.Arm.MAX_POWER)
                .profile(RobotConstants.Mechanisms.Arm.MAX_VELOCITY, RobotConstants.Mechanisms.Arm.MAX_ACCELERATION);
        control.gains().gravity(KineticGains.Gravity.COSINE)
                .cosineZero(RobotConstants.Mechanisms.Arm.HORIZONTAL_DEG, 180 / Math.PI);
        encoderWatch.direction = "Mechanisms.Arm.DIRECTION";
        applyGains();
        if (ZERO.known() && ZERO.carryOver(firstTicks(), SLACK_DEG * RobotConstants.Mechanisms.Arm.TICKS_PER_DEG)) {
            homing.markHomed();
            encoderWatch.restart(false, ZERO.rightWay());
        }
        view = Kinetic.mechanismView(NAME, DRAW_SIZE_IN, DRAW_SIZE_IN);
        link = view.root("Pivot", DRAW_SIZE_IN / 2, DRAW_SIZE_IN / 2).ligament("Arm", DRAW_LENGTH_IN, 0).weight(6);
    }

    private double firstTicks() {
        io.updateInputs(inputs);
        return inputs.positionTicks;
    }

    // ------------------------------------------------------------------------------------------------ commands

    /**
     * Moves to a named angle (followed live when its value is tuned). update() does the moving; the new goal counts at
     * once, so {@link #atTarget()} is false until the arm gets there (a command finishes on the new move, not the last
     * one).
     */
    public void goTo(Setpoint s) {
        if (s == null) return;
        mayHome = true;
        setpoint = s;
        goalDeg = Double.NaN;
        control.goTo(s.degrees());
        encoderWatch.ask();
    }

    /** Moves to an angle in degrees, kept inside {@code MIN_DEG} to {@code MAX_DEG}. NaN is ignored. */
    public void goTo(double degrees) {
        if (Double.isNaN(degrees) || Double.isInfinite(degrees)) return;
        mayHome = true;
        setpoint = null;
        goalDeg = degrees;
        control.goTo(degrees);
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

    /** Stops driving the motor now (it brakes) and forgets the target. Homing still runs on the next update(). */
    public void stop() {
        setpoint = null;
        goalDeg = Double.NaN;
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
                // the arm holds the target
            }
        };
    }

    /**
     * Sets zero at the angle read in the last update(). Only with the arm resting on its bottom stop. Does nothing while
     * its hub does not answer.
     */
    public void zeroHere() {
        if (!Double.isNaN(inputs.positionTicks)) setZero(inputs.positionTicks);
    }

    /** Forgets zero, so the next update() homes again (for example after a gear slipped). */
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
     * No power in this loop. From the next one on, homing finds zero, so the mechanism moves down, and then goes on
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
        ZERO.noReading(encoderWatch.sentTicksPerS(), encoderWatch.ticksPerS(RobotConstants.Mechanisms.Arm.KG));
        homing.noReading();
        bottomSwitch.noReading();
        encoderWatch.noReading();
        control.stop(); // forgets the last position; the goal is sent again when the hub answers
        send(0);
    }

    /** Forgets the zero carried between OpModes, so the next Arm built homes (tests; a new robot). */
    public static void forgetZero() {
        ZERO.forget();
    }

    // ------------------------------------------------------------------------------------------------ every loop

    /**
     * Reads and publishes the inputs, then homes when zero is not known, else runs the controller and sends the volts.
     * Call every loop after START.
     */
    public void update() {
        io.updateInputs(inputs);
        Kinetic.inputs(NAME, inputs);
        boolean bottom = RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH && inputs.limitPressed;
        double batt = MechanismBattery.orNominal(inputs.batteryVolts);
        double perUnit = RobotConstants.Mechanisms.Arm.TICKS_PER_DEG;
        if (Double.isNaN(inputs.positionTicks)) {
            noReading();
            draw();
            return;
        }
        if (homing.homed()) {
            SavedZero.Check count = ZERO.check(KineticCommands.nowS(), inputs.positionTicks, SLACK_DEG * perUnit,
                    3 * RobotConstants.Mechanisms.Arm.MAX_VELOCITY * perUnit, encoderWatch.sentTicksPerS());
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
            BottomSwitch.Says says = bottomSwitch.step(KineticCommands.nowS(), bottom, inputs.positionTicks,
                    SWITCH_DEG * perUnit);
            if (says == BottomSwitch.Says.STUCK) {
                giveUp(BottomSwitch.stuckMessage(NAME));
                draw();
                return;
            }
            double at = (inputs.positionTicks - ZERO.ticks()) / perUnit;
            if (says == BottomSwitch.Says.ZERO_HERE && Math.abs(at) > CORRECT_DEG) {
                correctZero(inputs.positionTicks);
            } else if (at < Math.min(0, RobotConstants.Mechanisms.Arm.MIN_DEG) - OUTSIDE_DEG
                    || at > RobotConstants.Mechanisms.Arm.MAX_DEG + OUTSIDE_DEG) {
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
            Homing.State s = homing.step(KineticCommands.nowS(), RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH,
                    bottom, inputs.velocityTicks, RobotConstants.Mechanisms.Arm.HOME_STALL_TPS,
                    RobotConstants.Mechanisms.Arm.HOME_STALL_S, RobotConstants.Mechanisms.Arm.HOME_TIMEOUT_S);
            if (s == Homing.State.HOMED) {
                setZero(inputs.positionTicks);
                send(0);
            } else if (s == Homing.State.HOMING) {
                double p = MechanismBattery.clamp(-RobotConstants.Mechanisms.Arm.HOME_VOLTS / batt,
                        RobotConstants.Mechanisms.Arm.MAX_POWER);
                send(p * batt);
            } else {
                send(0);
            }
            draw();
            return;
        }
        applyGains();
        control.tolerance(RobotConstants.Mechanisms.Arm.TOLERANCE_DEG).limitReverse(bottom);
        if (setpoint != null) control.goTo(setpoint.degrees());
        else if (!Double.isNaN(goalDeg)) control.goTo(goalDeg);
        double power = control.update(inputs.positionTicks - ZERO.ticks(), inputs.velocityTicks, inputs.batteryVolts);
        measured = true;
        double wanted = power * batt; // the motor gets power times the battery volts the IO reported
        double watched = Double.isNaN(goal()) ? wanted : encoderWatch.step(KineticCommands.nowS(), inputs.positionTicks,
                control.position(), goal(), RobotConstants.Mechanisms.Arm.TOLERANCE_DEG, wanted,
                RobotConstants.Mechanisms.Arm.KS, RobotConstants.Mechanisms.Arm.KV, weight);
        if (Double.isNaN(watched)) {
            giveUp(encoderWatch.problem(NAME, !RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH));
        } else {
            ZERO.rightWay(encoderWatch.rightWay());
            send(MechanismBattery.clamp(watched, RobotConstants.Mechanisms.Arm.MAX_POWER * batt));
        }
        draw();
    }

    /**
     * Switches the arm off for this reason (its encoder does not count, for example): nobody knows its angle, so zero is
     * forgotten too. The motor gets no power and brakes. A brake only slows a raised arm: a heavy one can swing down by
     * itself, so keep hands away. It stays off until {@link #rehome()} or the next OpMode.
     */
    private void giveUp(String why) {
        ZERO.forget();
        control.stop();
        homing.fail(why);
        zeroLost = false;
        send(0);
    }

    private void send(double v) {
        volts = v;
        io.setVolts(v);
    }

    private void applyGains() {
        control.gains().set(RobotConstants.Mechanisms.Arm.KP, RobotConstants.Mechanisms.Arm.KI,
                RobotConstants.Mechanisms.Arm.KD, RobotConstants.Mechanisms.Arm.KS,
                RobotConstants.Mechanisms.Arm.KV, RobotConstants.Mechanisms.Arm.KA,
                RobotConstants.Mechanisms.Arm.KG);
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
        double horizontal = RobotConstants.Mechanisms.Arm.HORIZONTAL_DEG;
        double goal = goal();
        link.angle(homed ? control.position() - horizontal : Double.NaN)
                .targetAngle(homed && !Double.isNaN(goal) ? goal - horizontal : Double.NaN);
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

    /** True when the arm gave up: homing failed, or its encoder did not count (the motor is off; see problem()). */
    public boolean homingFailed() {
        return homing.state() == Homing.State.FAILED;
    }

    /** Why the arm is switched off, in plain words for the Driver Station; null when all is well. */
    public String problem() {
        return homing.problem();
    }

    /**
     * What the arm does while it looks for its zero again, or why it stopped before its goal, for the Driver Station;
     * null otherwise.
     */
    public String notice() {
        if (homing.homed()) return encoderWatch.notice();
        if (!zeroLost || homing.state() != Homing.State.HOMING) return null;
        return mayHome ? "its angle is not known any more, so it homes again. It moves down, maybe fast, "
                + "and then it can go back up by itself: keep hands away"
                : "its angle is not known any more, so it gets no power";
    }

    /** The arm's angle in degrees above zero (from the last update). */
    public double position() {
        return control.position();
    }

    /**
     * The target angle in degrees (clamped to the limits), or NaN with no target (before the first move after homing,
     * and after {@link #stop()}).
     */
    public double goal() {
        return setpoint == null && Double.isNaN(goalDeg) ? Double.NaN : control.goal();
    }

    /** The named angle last asked for, or null (a raw angle, or stopped). */
    public Setpoint setpoint() {
        return setpoint;
    }

    /** The volts last sent to the IO (homing included). */
    public double volts() {
        return volts;
    }

    /** The inputs read in the last update (read only: the IO fills them). */
    public ArmInputs inputs() {
        return inputs;
    }

    /** The controller, for its readouts (error, applied volts, time left). */
    public KineticMechanismControl control() {
        return control;
    }
}
