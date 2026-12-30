// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import com.kinetic.Kinetic;
import com.kinetic.KineticRoles;
import com.kinetic.KineticTopic;
import com.kinetic.auto.KineticCommand;
import com.kinetic.auto.KineticCommandFactory;
import com.kinetic.auto.KineticCommands;
import com.kinetic.auto.KineticNamedCommands;

import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Arm;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Claw;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Lift;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Turret;

import java.util.Locale;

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
 * <p><b>The lift and the arm move at the same time</b>, also when they home (at START and in {@link #rehome()}). Nothing
 * here keeps them apart. If they can hit each other on your robot, enable only one of them until you have written your own
 * order. Homing runs in {@code Lift.update()} and {@code Arm.update()}, so an order in {@link #apply(State)} alone does
 * not change it. docs/TUNING.md has an example of an order.
 *
 * <p>The Auto Builder's named commands "intake", "score", "stow", and "eject" call the same states
 * ({@link #registerNamedCommands()}). A command none of whose mechanisms is enabled does nothing and logs one plain
 * line (once per command), so an auto or a button for a mechanism the robot does not have never crashes.
 *
 * <p>When something breaks: a mechanism whose code throws an exception is stopped and left off, and the others keep
 * working ({@link #updateMechanisms()}). A mechanism that is off never reaches its target, so SCORE does not release and
 * the piece is not dropped at the wrong height. In an auto, the "stow" and "score" commands then finish with a warning
 * instead of waiting forever, and so does every command after
 * {@code RobotConstants.Auto.COMMAND_TIMEOUT_S}, for example an intake that missed its piece. {@link #rehome()} tries
 * again.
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

    /** The mechanisms' names, in the order {@link #updateMechanisms()} runs them. */
    private static final String[] MECHANISMS = {Lift.NAME, Arm.NAME, Flywheel.NAME, Turret.NAME, Intake.NAME,
            Claw.NAME};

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
    /** When the sensor saw a piece last, and how long STOW holds on without seeing one: a reading can miss it (seconds). */
    private double pieceSeenS = Double.NEGATIVE_INFINITY;
    private static final double NO_PIECE_S = 0.5;
    private boolean noReleaseLogged;
    /** True after a score command gave up: a late release would drop the piece while the auto drives on. */
    private boolean keepPiece;
    /** Why each mechanism's code failed, in the order of {@link #MECHANISMS}; null while it works. */
    private final String[] codeProblems = new String[MECHANISMS.length];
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
        keepPiece = false;
        apply(target);
        return true;
    }

    /**
     * Stops everything, then moves the lift and the arm slowly down to their bottom stops to find zero again. It also
     * switches a mechanism on again after a problem. Keep hands away: the lift and the arm move at once. The turret has
     * no stop to look for: {@link Turret#zeroAtRest()} sets its zero.
     */
    public void rehome() {
        for (int i = 0; i < codeProblems.length; i++) codeProblems[i] = null;
        idle();
        if (lift != null) lift.rehome();
        if (arm != null) arm.rehome();
        if (flywheel != null) flywheel.tryAgain();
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
                    else if (intake.setpoint() != Intake.Setpoint.HOLD || pieceIsGone()) intake.stop();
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


    /**
     * Lets go of the piece once SCORE is ready: the claw opens. A robot without a claw keeps its piece until you put your
     * game's release here, such as a feeder or a kicker.
     */
    private void release() {
        if (claw != null) {
            claw.set(Claw.Setpoint.OPEN);
        } else if (!noReleaseLogged) {
            noReleaseLogged = true;
            logWarning("SCORE is ready, but nothing lets go of the piece, because there is no claw. Put your own release in "
                    + "Superstructure.release().");
        }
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
     * Runs every enabled mechanism once. A mechanism whose code throws is stopped at once and stays off until
     * {@link #rehome()} or the next INIT. Without this, its motor would keep the last power it got.
     */
    public void updateMechanisms() {
        for (int i = 0; i < MECHANISMS.length; i++) {
            if (codeProblems[i] != null) continue;
            try {
                updateMechanism(i);
            } catch (RuntimeException e) {
                codeProblems[i] = "switched off: its code failed with " + e;
                stopSafely(i);
            }
        }
    }

    private void updateMechanism(int i) {
        switch (i) {
            case 0:
                if (lift != null) lift.update();
                break;
            case 1:
                if (arm != null) arm.update();
                break;
            case 2:
                if (flywheel != null) flywheel.update();
                break;
            case 3:
                if (turret != null) turret.update();
                break;
            case 4:
                if (intake != null) intake.update();
                break;
            default:
                if (claw != null) claw.update();
                break;
        }
    }

    /** Stops one mechanism; when even that fails, the others still get their turn. */
    private void stopSafely(int i) {
        try {
            switch (i) {
                case 0:
                    if (lift != null) lift.stop();
                    break;
                case 1:
                    if (arm != null) arm.stop();
                    break;
                case 2:
                    if (flywheel != null) flywheel.stop();
                    break;
                case 3:
                    if (turret != null) turret.stop();
                    break;
                case 4:
                    if (intake != null) intake.stop();
                    break;
                default:
                    if (claw != null) claw.stop();
                    break;
            }
        } catch (RuntimeException e) {
            logWarning(MECHANISMS[i] + " could not be stopped: " + e);
        }
    }

    /**
     * The auto ended with an error: nothing may go on by itself. The flywheel and the intake stop, and no piece is
     * released. The lift, the arm, and the turret hold the place where they are now (without power, a raised lift could
     * come down), and the claw keeps its piece. A lift or arm that does not know its zero gets no power.
     */
    public void holdStill() {
        state = State.IDLE;
        released = false;
        if (flywheel != null) flywheel.stop();
        if (intake != null) intake.stop();
        if (lift != null) {
            lift.holdStill();
        }
        if (arm != null) {
            arm.holdStill();
        }
        if (turret != null && turret.problem() == null) turret.aim(turret.position());
    }

    /** At the end of the OpMode: stops every mechanism, also when one of them fails. */
    public void stop() {
        state = State.IDLE;
        released = false;
        for (int i = 0; i < MECHANISMS.length; i++) stopSafely(i);
    }

    /**
     * The automatic steps: INTAKE goes to STOW once a piece is held, SCORE releases once ready, and STOW follows the
     * piece sensor. Call it once per loop after the mechanisms' updates (Robot does), so it sees this loop's readings.
     */
    public void update() {
        if (intake != null && intake.hasPiece()) pieceSeenS = KineticCommands.nowS();
        if (state == State.INTAKE) {
            if (heldKnown() && intake.done(Intake.Setpoint.IN)) go(State.STOW);
        } else if (state == State.SCORE) {
            if (!released && !keepPiece && ready()) {
                released = true;
                release();
            }
        } else if (state == State.STOW && heldKnown()) {
            // the sensor is read only 10 times a second, so STOW began with an old reading. Your own IN or OUT goes on
            if (intake.hasPiece()) {
                if (intake.setpoint() == null) intake.run(Intake.Setpoint.HOLD);
            } else if (intake.setpoint() == Intake.Setpoint.HOLD && pieceIsGone()) {
                intake.stop();
            }
        }
    }

    /** One reading can miss the piece, so it counts as gone only after a while without one. */
    private boolean pieceIsGone() {
        return KineticCommands.nowS() - pieceSeenS >= NO_PIECE_S;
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
        out = problem(out, Flywheel.NAME, flywheel == null ? null : flywheel.problem());
        for (int i = 0; i < MECHANISMS.length; i++) out = problem(out, MECHANISMS[i], codeProblems[i]);
        return out == null ? "" : out.toString();
    }

    /** Which mechanisms look for their zero again or stopped before their goal, for the Driver Station; empty when none did. */
    public String notice() {
        StringBuilder out = problem(null, Lift.NAME, lift == null ? null : lift.notice());
        out = problem(out, Arm.NAME, arm == null ? null : arm.notice());
        out = problem(out, Turret.NAME, turret == null ? null : turret.notice());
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
     * no-op command finishes at once. Leaving the state early (another command) also finishes it. SCORE and STOW give up
     * with a warning when a mechanism they need is switched off, and every command after a time limit, so an auto goes
     * on. After {@code RobotConstants.Auto.COMMAND_TIMEOUT_S}, INTAKE and EJECT give up too; the rollers keep running.
     */
    public KineticCommand command(final State target) {
        return new KineticCommand() {
            private boolean ran;
            private double startS;

            @Override
            public void initialize() {
                ran = go(target);
                startS = KineticCommands.nowS();
            }

            @Override
            public void execute() {
                // the OpMode loop calls Robot.update(), which updates the mechanisms and this superstructure
            }

            @Override
            public boolean isFinished() {
                return !ran || done(target) || givesUp(target, KineticCommands.nowS() - startS);
            }

            @Override
            public void end(boolean interrupted) {
                // the state stays; the next command changes it
            }
        };
    }

    /** True when an auto must stop waiting for {@code target}, and says why in the log. */
    private boolean givesUp(State target, double seconds) {
        String why;
        if (target == State.SCORE && scoreIsBlocked()) why = problem();
        else if (seconds > RobotConstants.Auto.COMMAND_TIMEOUT_S) {
            why = "it took longer than " + RobotConstants.Auto.COMMAND_TIMEOUT_S + " s. " + problem();
        }
        else return false;
        if (target == State.SCORE) keepPiece = true;
        logWarning("The auto goes on, but the " + target.name().toLowerCase(Locale.US) + " command did not finish: "
                + why);
        return true;
    }

    /** True when a mechanism that SCORE waits for is switched off. */
    private boolean scoreIsBlocked() {
        return isOff(0) || isOff(1) || isOff(2) || isOff(3) || isOff(5);
    }

    /** True when the code of the mechanism with this name failed. Only {@link #rehome()} switches it on again. */
    public boolean codeFailed(String name) {
        for (int i = 0; i < MECHANISMS.length; i++) if (MECHANISMS[i].equals(name)) return codeProblems[i] != null;
        return false;
    }

    /** True when this mechanism (its place in {@link #MECHANISMS}) switched itself off or its code failed. */
    private boolean isOff(int i) {
        if (codeProblems[i] != null) return true;
        if (i == 0) return lift != null && lift.problem() != null;
        if (i == 1) return arm != null && arm.problem() != null;
        if (i == 2) return flywheel != null && flywheel.problem() != null;
        if (i == 3) return turret != null && turret.problem() != null;
        return false;
    }

    private static void logWarning(String line) {
        try {
            Kinetic.log("warn", NAME, line);
        } catch (RuntimeException ignored) {
            // the log line is a courtesy
        }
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
                // a mechanism that is switched off will not move any more; wait for the others
                return (lift == null || isOff(0) || lift.atTarget()) && (arm == null || isOff(1) || arm.atTarget())
                        && (turret == null || isOff(3) || turret.atTarget());
            case EJECT:
                return !heldKnown() || !intake.hasPiece();
            case IDLE:
            default:
                return true;
        }
    }
}
