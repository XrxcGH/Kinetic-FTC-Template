package org.firstinspires.ftc.teamcode;

import com.kinetic.Kinetic;
import com.kinetic.KineticRoles;
import com.kinetic.KineticTopic;
import com.kinetic.auto.KineticCommand;
import com.kinetic.auto.KineticCommandFactory;
import com.kinetic.auto.KineticNamedCommands;

import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Arm;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Claw;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Lift;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Turret;

/**
 * One state machine for every mechanism, so the drivers and the autos ask for a job ("intake", "score") instead of
 * moving each mechanism themselves. It works with whichever example mechanisms are enabled: a mechanism Robot did not
 * build is null here and is skipped.
 *
 * <p>States, and what each one asks of the enabled mechanisms:
 * <table>
 *   <caption>Superstructure states</caption>
 *   <tr><th>State</th><th>Lift and arm</th><th>Turret</th><th>Flywheel</th><th>Intake</th><th>Claw</th></tr>
 *   <tr><td>IDLE</td><td>stopped</td><td>stopped</td><td>stopped</td><td>stopped</td><td>stopped</td></tr>
 *   <tr><td>INTAKE</td><td>INTAKE</td><td>FORWARD</td><td>stopped</td><td>IN</td><td>OPEN</td></tr>
 *   <tr><td>SCORE</td><td>SCORE</td><td>FORWARD</td><td>SHOT</td><td>HOLD</td><td>CLOSED, then OPEN</td></tr>
 *   <tr><td>STOW</td><td>STOW</td><td>FORWARD</td><td>stopped</td><td>HOLD with a piece, else stopped</td>
 *       <td>CLOSED</td></tr>
 *   <tr><td>EJECT</td><td>unchanged</td><td>unchanged</td><td>unchanged</td><td>OUT</td><td>OPEN</td></tr>
 * </table>
 *
 * <p>Automatic steps in {@link #update()}: INTAKE goes to STOW once the intake's sensor sees a game piece, and SCORE
 * releases the piece ({@link #release()}: the claw opens) once every enabled lift, arm, and turret is at its target
 * and the flywheel is at speed. Change the table above in {@link #apply(State)} and the release in {@link #release()}
 * to fit your game.
 *
 * <p>The Auto Builder's named commands "intake", "score", "stow", and "eject" call the same states
 * ({@link #registerNamedCommands()}). A command none of whose mechanisms is enabled does nothing and logs one plain
 * line (once per command), so an auto or a button for a mechanism the robot does not have never crashes.
 *
 * <p>Held game pieces are known only with an enabled intake that has a sensor ({@code Intake.HAS_SENSOR}): then the
 * count is published as "Superstructure/HeldCount" with the role {@code heldCount}, which the Kinetic app's Practice
 * page reads. Without a sensor nothing is published, rather than a guess. The state is published as
 * "Superstructure/State". No allocation per loop.
 */
public final class Superstructure {
    /** The name in the Kinetic app: topics "Superstructure/..." and the log source. */
    public static final String NAME = "Superstructure";
    /** Named command: go to INTAKE; finishes once a piece is held (at once without a sensor). */
    public static final String INTAKE = "intake";
    /** Named command: go to SCORE; finishes once the piece is released. */
    public static final String SCORE = "score";
    /** Named command: go to STOW; finishes once the lift, arm, and turret are stowed. */
    public static final String STOW = "stow";
    /** Named command: go to EJECT; finishes once no piece is held (at once without a sensor), rollers still running. */
    public static final String EJECT = "eject";
    /** Every named command, in the order they are registered. */
    public static final String[] COMMANDS = {INTAKE, SCORE, STOW, EJECT};

    /** The held-piece topic (role {@code heldCount}). */
    public static final String HELD_TOPIC = NAME + "/HeldCount";
    /** The state topic. */
    public static final String STATE_TOPIC = NAME + "/State";

    /** What the superstructure is doing. */
    public enum State {
        /** Nothing: every mechanism stopped. The state at INIT. */
        IDLE,
        /** Collecting a game piece. */
        INTAKE,
        /** Moving to score, then releasing the piece. */
        SCORE,
        /** Everything in, ready to drive. */
        STOW,
        /** Pushing the held piece out. */
        EJECT
    }

    /** State.values() allocates a new array on every call, so it is read once. */
    private static final State[] STATES = State.values();

    private final Lift lift;
    private final Arm arm;
    private final Flywheel flywheel;
    private final Turret turret;
    private final Intake intake;
    private final Claw claw;
    private final boolean[] noOpLogged = new boolean[STATES.length];
    private State state = State.IDLE;
    private boolean released;
    private KineticTopic heldTopic;
    private KineticTopic stateTopic;
    private State publishedState;

    /** The superstructure over these mechanisms; pass null for a mechanism the robot does not have (disabled). */
    public Superstructure(Lift lift, Arm arm, Flywheel flywheel, Turret turret, Intake intake, Claw claw) {
        this.lift = lift;
        this.arm = arm;
        this.flywheel = flywheel;
        this.turret = turret;
        this.intake = intake;
        this.claw = claw;
    }

    // ------------------------------------------------------------------------------------------------ commands

    /** Goes to INTAKE; false (a logged no-op) when the intake, claw, lift, and arm are all disabled. */
    public boolean intake() {
        return go(State.INTAKE);
    }

    /** Goes to SCORE; false (a logged no-op) when the lift, arm, flywheel, turret, and claw are all disabled. */
    public boolean score() {
        return go(State.SCORE);
    }

    /** Goes to STOW; false (a logged no-op) when every mechanism is disabled. */
    public boolean stow() {
        return go(State.STOW);
    }

    /** Goes to EJECT; false (a logged no-op) when the intake and claw are both disabled. */
    public boolean eject() {
        return go(State.EJECT);
    }

    /** Goes to IDLE: every mechanism stops. Always allowed. */
    public void idle() {
        state = State.IDLE;
        released = false;
        apply(State.IDLE);
    }

    /**
     * Goes to {@code target} and sends its goals; false, with no change, when none of its mechanisms is enabled (one
     * log line per command, the first time).
     */
    public boolean go(State target) {
        if (target == null) return false;
        if (target == State.IDLE) {
            idle();
            return true;
        }
        if (!canRun(target)) {
            logNoOp(target);
            return false;
        }
        state = target;
        released = false;
        apply(target);
        return true;
    }

    /** True when at least one mechanism {@code target} moves is enabled (IDLE is always true). */
    public boolean canRun(State target) {
        switch (target) {
            case INTAKE:
                return intake != null || claw != null || lift != null || arm != null;
            case SCORE:
                return lift != null || arm != null || flywheel != null || turret != null || claw != null;
            case STOW:
                return lift != null || arm != null || flywheel != null || turret != null || intake != null
                        || claw != null;
            case EJECT:
                return intake != null || claw != null;
            case IDLE:
            default:
                return true;
        }
    }

    /** Sends the goals of {@code s} to the enabled mechanisms (the table in the class comment). */
    private void apply(State s) {
        switch (s) {
            case INTAKE:
                if (lift != null) lift.goTo(Lift.Setpoint.INTAKE);
                if (arm != null) arm.goTo(Arm.Setpoint.INTAKE);
                if (turret != null) turret.aim(Turret.Setpoint.FORWARD);
                if (flywheel != null) flywheel.stop();
                if (intake != null) intake.run(Intake.Setpoint.IN);
                if (claw != null) claw.set(Claw.Setpoint.OPEN);
                break;
            case SCORE:
                if (lift != null) lift.goTo(Lift.Setpoint.SCORE);
                if (arm != null) arm.goTo(Arm.Setpoint.SCORE);
                if (turret != null) turret.aim(Turret.Setpoint.FORWARD);
                if (flywheel != null) flywheel.spin(Flywheel.Setpoint.SHOT);
                if (intake != null) intake.run(Intake.Setpoint.HOLD);
                if (claw != null) claw.set(Claw.Setpoint.CLOSED);
                break;
            case STOW:
                if (lift != null) lift.goTo(Lift.Setpoint.STOW);
                if (arm != null) arm.goTo(Arm.Setpoint.STOW);
                if (turret != null) turret.aim(Turret.Setpoint.FORWARD);
                if (flywheel != null) flywheel.stop();
                if (intake != null) {
                    if (intake.hasPiece()) intake.run(Intake.Setpoint.HOLD);
                    else intake.stop();
                }
                if (claw != null) claw.set(Claw.Setpoint.CLOSED);
                break;
            case EJECT:
                if (intake != null) intake.run(Intake.Setpoint.OUT);
                if (claw != null) claw.set(Claw.Setpoint.OPEN);
                break;
            case IDLE:
            default:
                if (lift != null) lift.stop();
                if (arm != null) arm.stop();
                if (turret != null) turret.stop();
                if (flywheel != null) flywheel.stop();
                if (intake != null) intake.stop();
                if (claw != null) claw.stop();
                break;
        }
    }

    /** Lets go of the piece once SCORE is ready: the claw opens. Put your game's release here (a feeder, a kicker). */
    private void release() {
        if (claw != null) claw.set(Claw.Setpoint.OPEN);
    }

    private void logNoOp(State target) {
        if (noOpLogged[target.ordinal()]) return;
        noOpLogged[target.ordinal()] = true;
        String line;
        switch (target) {
            case INTAKE:
                line = "The intake command does nothing: the intake, claw, lift, and arm are all disabled.";
                break;
            case SCORE:
                line = "The score command does nothing: the lift, arm, flywheel, turret, and claw are all disabled.";
                break;
            case EJECT:
                line = "The eject command does nothing: the intake and claw are both disabled.";
                break;
            case STOW:
            default:
                line = "The stow command does nothing: every mechanism is disabled.";
                break;
        }
        try {
            Kinetic.log("warn", NAME, line + " Enable one in RobotConstants.Mechanisms to use it.");
        } catch (RuntimeException ignored) {
            // the log line is a courtesy; the command stays a no-op either way
        }
    }

    // ------------------------------------------------------------------------------------------------ every loop

    /**
     * The automatic steps: INTAKE goes to STOW once a piece is held, and SCORE releases once ready. Call it once per
     * loop after the mechanisms' updates (Robot does), so it sees this loop's readings.
     */
    public void update() {
        if (state == State.INTAKE) {
            if (heldKnown() && intake.hasPiece()) go(State.STOW);
        } else if (state == State.SCORE) {
            if (!released && ready()) {
                released = true;
                release();
            }
        }
    }

    /** Publishes the state and, when held pieces are known, the held count. Call it once per loop. */
    public void publish() {
        try {
            if (stateTopic == null) stateTopic = Kinetic.topic(STATE_TOPIC);
            if (state != publishedState) {
                stateTopic.put(state); // a string topic: sent only when the state changes
                publishedState = state;
            }
            if (heldKnown()) {
                if (heldTopic == null) heldTopic = Kinetic.topic(HELD_TOPIC).role(KineticRoles.HELD_COUNT);
                heldTopic.put((double) heldCount());
            }
        } catch (RuntimeException ignored) {
            // publishing never stops the robot
        }
    }

    // ------------------------------------------------------------------------------------------------ readouts

    /** The current state. */
    public State state() {
        return state;
    }

    /**
     * True when every enabled lift, arm, and turret is at its target and the flywheel is at speed (true with none of
     * them enabled).
     */
    public boolean ready() {
        return (lift == null || lift.atTarget()) && (arm == null || arm.atTarget())
                && (turret == null || turret.atTarget()) && (flywheel == null || flywheel.atSpeed());
    }

    /**
     * Why mechanisms are switched off, for the Driver Station, such as "Lift: homing failed: ..."; empty when all is
     * well.
     */
    public String problem() {
        StringBuilder out = null;
        out = problem(out, Lift.NAME, lift == null ? null : lift.problem());
        out = problem(out, Arm.NAME, arm == null ? null : arm.problem());
        out = problem(out, Turret.NAME, turret == null ? null : turret.problem());
        return out == null ? "" : out.toString();
    }

    private static StringBuilder problem(StringBuilder out, String name, String why) {
        if (why == null) return out;
        if (out == null) out = new StringBuilder();
        else out.append(". ");
        return out.append(name).append(": ").append(why);
    }

    /** True once SCORE released the piece (false in every other state). */
    public boolean released() {
        return state == State.SCORE && released;
    }

    /** True when the robot can tell how many pieces it holds: an enabled intake with a sensor. */
    public boolean heldKnown() {
        return intake != null && RobotConstants.Mechanisms.Intake.HAS_SENSOR;
    }

    /** Game pieces held (0 or 1 with one intake sensor); 0 when not known (see {@link #heldKnown()}). */
    public int heldCount() {
        return heldKnown() && intake.hasPiece() ? 1 : 0;
    }

    /** True when no mechanism is enabled, so every command but IDLE is a no-op. */
    public boolean empty() {
        return !canRun(State.STOW);
    }

    // ------------------------------------------------------------------------------------------------ autos

    /** Registers "intake", "score", "stow", and "eject" with the library's KineticNamedCommands, for the autos. */
    public void registerNamedCommands() {
        KineticNamedCommands.register(INTAKE, factory(State.INTAKE));
        KineticNamedCommands.register(SCORE, factory(State.SCORE));
        KineticNamedCommands.register(STOW, factory(State.STOW));
        KineticNamedCommands.register(EJECT, factory(State.EJECT));
    }

    private KineticCommandFactory factory(final State target) {
        return new KineticCommandFactory() {
            @Override
            public KineticCommand create() {
                return command(target);
            }
        };
    }

    /**
     * A command that goes to {@code target} and finishes when its job is done (the named commands' docs above). A
     * no-op command finishes at once. Leaving the state early (another command) also finishes it.
     */
    public KineticCommand command(final State target) {
        return new KineticCommand() {
            private boolean ran;

            @Override
            public void initialize() {
                ran = go(target);
            }

            @Override
            public void execute() {
                // the OpMode loop calls Robot.update(), which updates the mechanisms and this superstructure
            }

            @Override
            public boolean isFinished() {
                return !ran || done(target);
            }

            @Override
            public void end(boolean interrupted) {
                // the state stays; the next command changes it
            }
        };
    }

    /** True when the job of {@code target} is done, or the superstructure left that state. */
    boolean done(State target) {
        if (state != target) return true;
        switch (target) {
            case INTAKE:
                return !heldKnown();
            case SCORE:
                return released && (claw == null || claw.atTarget());
            case STOW:
                return (lift == null || lift.atTarget()) && (arm == null || arm.atTarget())
                        && (turret == null || turret.atTarget());
            case EJECT:
                return !heldKnown() || !intake.hasPiece();
            case IDLE:
            default:
                return true;
        }
    }
}
