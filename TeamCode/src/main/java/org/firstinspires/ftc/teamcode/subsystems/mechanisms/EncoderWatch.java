package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

/**
 * Notices an encoder that stands still although the motor pushes. A lift whose encoder cable came loose reads "0 inches"
 * forever, so its controller pushes harder and harder until the lift slams into its top stop. The Lift, the Arm, and the
 * Turret send their volts through {@link #step} every loop.
 *
 * <p>No program can tell a dead encoder from a mechanism that something holds: in both cases the motor pushes and the count
 * stays the same. So the watch does what is right for both. These are all of its rules:
 * <ol>
 *   <li><b>What a push owes.</b> Every push should move the mechanism: by the volts above {@code KS}, divided by kV. The
 *       encoder must show at least a sixth of that ({@link #WORTH}), or the way is "owed". One loop pays for no more than its
 *       own push should have moved, and a jump in a single loop pays for that loop only. So a loose cable pays for almost
 *       nothing, however far it jumps.</li>
 *   <li><b>When it pauses.</b> The motor only holds the weight when the way owed is {@link #GOAL_SHARE} of the way to the
 *       goal, {@link #BLIND_SHARE} of the whole travel, or {@link #END_SHARE} of the way to the soft limit. An arm near its
 *       highest point pauses after half of that.</li>
 *   <li><b>How it tries again.</b> With a short push after 0.5, 1, and 2 seconds, and at once when somebody asks for a goal,
 *       but never sooner than {@link #FIRST_WAIT_S} after the last try. There are {@link #TRIES} tries in a row, whoever
 *       starts them. A push that grew by kI gets one more. No try goes farther than {@link #TRY_END_SHARE} of the way to the
 *       soft limit.</li>
 *   <li><b>When it gives up.</b> After the last try, a mechanism that still wants a hard push is switched off. With a small
 *       push it stays paused, because friction alone can hold a healthy mechanism. So does an arm that would fall over its
 *       highest point without volts.</li>
 *   <li><b>What gives it new tries.</b> A goal farther away than the ones that failed, also the first one on the other side,
 *       or a mechanism that sinks while it is held.</li>
 *   <li><b>The limit of all that.</b> When {@link #TOTAL_SHARE} of the whole travel is owed, nothing starts another push,
 *       and no single false count changes that.</li>
 *   <li><b>When the encoder is trusted again.</b> Only when it clearly moves: when it counts one way in
 *       {@link #FOLLOW_LOOPS} loops without a break, or when it has paid all that was owed. Then everything starts at 0. A
 *       rehome or the next INIT does the same.</li>
 *   <li><b>A lost reading</b> of the hub neither pays nor owes anything, and gives no new tries.</li>
 * </ol>
 *
 * <p>An arm has a highest point, and past it the weight pulls the other way. So a paused arm that may be close to it gets
 * less volts than its weight needs, or none, and it tries only when a driver asks, with the shortest push.
 *
 * <p>A mechanism that is heavier than kG says sinks when it is paused. Its encoder counts then, and the watch remembers how
 * much heavier it is, until the next goal.
 *
 * <p>It also notices an encoder that counts backward: the motor pushes one way, and the count goes the other way. That is
 * judged only until the encoder counted the right way once, because later it may be a heavy load that sinks.
 * No hardware here, so unit tests check every case.
 */
final class EncoderWatch {
    /** The volts that hold the mechanism at a position: the same everywhere for a lift, less for a raised arm. */
    interface Weight {
        double volts(double position);
    }

    /** One count pays for this many counts of the way that is owed: friction and load can slow a healthy mechanism. */
    static final double WORTH = 6;
    /** At least this part of a push moves it, also when KS says that all of it is friction. */
    static final double WEAK_SHARE = 0.25;
    /** With nothing seen, the mechanism is pushed at most this part of its whole travel. */
    static final double BLIND_SHARE = 0.06;
    /** And this part of the way to its goal (but two tolerances are always fine): a motor may be faster than kV says. */
    static final double GOAL_SHARE = 0.75;
    /** And this part of the way to the soft limit. */
    static final double END_SHARE = 0.75;
    /** And all pushes, with the tries, within this part of the way to the soft limit. */
    static final double TRY_END_SHARE = 0.9;
    /** The first try pushes about this part of the whole travel, the second twice, and the third three times as far. */
    static final double TRY_SHARE = 0.01;
    static final int TRIES = 3;
    /** All pushes together, whoever asked for them, until the encoder follows the motor again. */
    static final double TOTAL_SHARE = 0.35;
    /** The first try comes after this long (seconds), and each later one after twice as long, up to the longest. */
    static final double FIRST_WAIT_S = 0.5;
    static final double LONGEST_WAIT_S = 4;
    /** A try is at least this long (seconds): a motor needs a moment to turn. */
    static final double TRY_S = 0.05;
    static final double LONGEST_TRY_S = 0.5;
    /** The encoder counts for sure when it goes one way in this many loops, */
    static final int FOLLOW_LOOPS = 3;
    /** at least this many ticks, */
    static final double FOLLOW_TICKS = 5;
    /** with no longer break than this (seconds). */
    static final double ROW_BREAK_S = 0.06;
    /** A held mechanism creeps when it counts one way in this many loops, with no longer break than this (seconds). */
    static final int CREEP_LOOPS = 10;
    static final double CREEP_BREAK_S = 0.3;
    /** Friction and load can hold a healthy mechanism against a smaller push than this (volts), so it is not switched off. */
    static final double HARD_PUSH_VOLTS = 3.0;
    /**
     * The same for a lift or an arm until its encoder counted for the first time since homing. It then still rests on its
     * stop, so switching it off by mistake does no harm, and a small push is enough to ask for an answer.
     */
    static final double FIRST_PUSH_VOLTS = 0.3;
    /** The most that a mechanism may weigh more than kG says (volts). */
    static final double MAX_LOAD_VOLTS = 2.5;
    /** It learns that in steps of at most this (volts), so one wrong step does not throw it up. */
    static final double LOAD_STEP_VOLTS = 1.0;
    /** An encoder that counted this far against the motor's push is backward; this far with it, and it is right. */
    static final double BACKWARD_TICKS = 30;
    static final double RIGHT_WAY_TICKS = 10;
    /**
     * Only a push toward the goal is judged, because a brake pushes against a motion that is right. And it must be this
     * hard (volts): another robot can turn a healthy mechanism back against a weak one.
     */
    static final double BACKWARD_PUSH_VOLTS = 2.0;
    static final double RIGHT_WAY_PUSH_VOLTS = 1.0;
    /** A driver's stick has no goal: only a push this hard is watched, because a small one may not move it. */
    static final double STICK_VOLTS = 3.0;
    /** While an arm is held, it may be this many times as far away as the guess says. */
    static final double HOLD_SHARE = 2.0;
    /** A mechanism that still counts, even against the push (it brakes), is not paused; this long (seconds) without a count is. */
    static final double STILL_S = 0.04;
    /** A moving mechanism goes on for about this long (seconds) after the volts are gone. */
    static final double COAST_S = 0.06;
    /** One slow loop counts as at most this long. */
    private static final double MAX_LOOP_S = 0.5;

    private final double ticksPerUnit;
    private final double lowest;
    private final double highest;
    private final double maxVelocity;

    private double kV;
    private double kS;
    private double lastS = Double.NaN;
    private double lastTicks = Double.NaN;
    /** For how long (seconds) the encoder did not count. */
    private double stillS;
    /** The encoder went the way of the push in the last loop, about as far as it should. */
    private boolean follows;
    /** The push of the last loop: the volts that were sent, without the volts that hold the weight. */
    private double push;
    private boolean pushToGoal;
    /** The way that pushes should have moved it and the encoder did not show, in any direction (inches or degrees). */
    private double owed;
    /** Where it may be because of that, from where the encoder says (inches or degrees; negative: down). */
    private double guess;
    /** It weighs this many times what kG says; learned when it sank although the motor held it. */
    private double heavier = 1;
    /** The way it moved while it was held, when that still has to be learned; else 0. */
    private double sank;

    private boolean paused;
    private boolean trying;
    private boolean offGoal;
    private double goalWay;
    private double standingPush;
    /** The motor held all of the weight, so when it sinks anyway, it is heavier than kG says. */
    private boolean sureHold;
    /** The tries that failed in a row, whoever started them: the clock or a button. */
    private int tries;
    /** Seconds since the last try ended, for a button and for the clock. */
    private double waitS;
    private double clockS;
    /** The try that runs: for how long (seconds), and the way it owes. */
    private double tryS;
    private double tryOwed;
    /** The hardest push that failed. One that is harder (kI) gets another try. */
    private double triedPush;
    /** The goals farthest away that a try did not reach, up and down (inches or degrees from here). */
    private double triedUp;
    private double triedDown;
    /** The way of the last push. */
    private double way;
    /** How far it counted one way without a break (ticks), in how many loops, and how long ago (seconds). */
    private double row;
    private int rowLoops;
    private double rowS;
    /** In how many loops it crept against its last push while it was held (negative: down). */
    private double crept;

    private double lastGoal = Double.NaN;
    private boolean asked;
    private boolean askedBefore;
    /** Somebody asked again; kept until the next try may start. */
    private boolean pressed;

    /** It rests on its stop after homing, and the encoder did not count yet. */
    private boolean onStop;
    private boolean rightWay;
    private boolean backward;
    private double withPush;
    private double ticksBefore = Double.NaN;

    /** The soft limits and the planned top speed, in the mechanism's units. */
    EncoderWatch(double ticksPerUnit, double lowest, double highest, double maxVelocity) {
        this.ticksPerUnit = ticksPerUnit;
        this.lowest = Math.min(lowest, highest);
        this.highest = Math.max(lowest, highest);
        this.maxVelocity = maxVelocity;
    }

    /**
     * Starts again, when zero is set. {@code onStop} is true when a lift or an arm just homed. {@code rightWay} is true only
     * when the encoder was seen to count the right way ({@link #rightWay()}), also by an OpMode before this one.
     */
    void restart(boolean onStop, boolean rightWay) {
        this.onStop = onStop;
        this.rightWay = rightWay;
        backward = false;
        heavier = 1;
        noReading();
        trusted();
    }

    /** Whether the encoder was seen to count the way the motor pushes. */
    boolean rightWay() {
        return rightWay;
    }

    /** The hub did not answer: what the encoder did meanwhile says nothing about it. */
    void noReading() {
        withPush = 0;
        ticksBefore = Double.NaN;
        lastTicks = Double.NaN;
        lastS = Double.NaN;
        push = 0;
        trying = false;
        row = 0;
        rowLoops = 0;
    }

    /** The encoder follows the motor: nothing is owed any more. */
    private void trusted() {
        owed = 0;
        guess = 0;
        paused = trying = false;
        waitS = 0;
        newTries();
    }

    private void newTries() {
        tries = 0;
        triedPush = 0;
        triedUp = 0;
        triedDown = 0;
    }

    /** Somebody asked for a goal, maybe the same one again: a paused mechanism tries at once. */
    void ask() {
        asked = true;
    }

    /** How fast the volts that were sent last move it (ticks per second). */
    double sentTicksPerS() {
        return kV > 0 ? push / kV * ticksPerUnit : 0;
    }

    /**
     * One loop.
     *
     * @param nowS      the time in seconds
     * @param ticks     the encoder's position
     * @param position  the same in the mechanism's units
     * @param goal      where it goes, or "not a number" while a driver's stick turns it
     * @param tolerance how close to the goal is good enough
     * @param wanted    the volts the controller asks for
     * @param kS        the volts of them that only overcome friction
     * @param kV        volts per unit per second; without one, a guess from the planned top speed
     * @param planned   the volts that hold it, as kG says
     * @return the volts to send, or "not a number" when the motor must be switched off
     */
    double step(double nowS, double ticks, double position, double goal, double tolerance, double wanted, double kS,
            double kV, Weight planned) {
        this.kV = kV > 0 ? kV : MechanismBattery.orNominal(Double.NaN) / 2 / maxVelocity;
        this.kS = Math.max(0, kS);
        Weight weight = p -> planned.volts(p) * heavier;
        learn(position, planned);
        double dt = Double.isNaN(lastS) ? 0 : Math.max(0, Math.min(MAX_LOOP_S, nowS - lastS));
        lastS = nowS;
        boolean stick = Double.isNaN(goal);
        if (countsBackward(ticks)) return Double.NaN;
        look(ticks, dt);
        boolean newGoal = !stick && goal != lastGoal;
        lastGoal = goal;
        pressed |= asked && !askedBefore || newGoal;
        askedBefore = asked;
        asked = false;

        double wantedPush = wanted - weight.volts(position);
        double toward = Math.signum(wantedPush);
        double range = highest - lowest;
        if (stick && Math.abs(wantedPush) < STICK_VOLTS) {
            newTries();
            guess = 0;
            paused = trying = false;
        }
        double end = toward > 0 ? highest - position : position - lowest;
        double left = Math.max(2 * tolerance, stick ? BLIND_SHARE * range
                : Math.min(BLIND_SHARE * range, Math.min(GOAL_SHARE * Math.abs(goal - position), END_SHARE * end)));
        if (weight.volts(position) * weight.volts(position + HOLD_SHARE * left * toward) < 0) left /= 2;
        offGoal = stick || Math.abs(goal - position) > tolerance;
        goalWay = !offGoal ? 0 : stick ? toward : Math.signum(goal - position);
        double room = Math.min(left - guess * toward, TOTAL_SHARE * range - owed);
        if (newGoal) {
            heavier = 1; // it may have dropped the game piece
            if (Math.abs(goal - position) > 1.1 * (goal > position ? triedUp : triedDown)) tries = 0;
            if (tries >= TRIES) clockS = 0; // a new goal makes the push jump for a moment, and that is not kI
            else if (room >= TRY_SHARE * range) paused = false;
        }
        if (!paused) {
            pressed = false;
            double most = Math.max(0, room) * this.kV / (dt + COAST_S) + this.kS;
            boolean away = guess * toward <= 0 && owed < TOTAL_SHARE * range; // back from where it may be
            if (follows || away || room > 0 && (stillS < STILL_S || Math.abs(wantedPush) <= most)) {
                return send(wantedPush, wanted);
            }
            if (room > TRY_SHARE * range) return send(toward * most, weight.volts(position) + toward * most);
            paused = true;
            standingPush = wantedPush;
            waitS = FIRST_WAIT_S; // the first button counts at once
            clockS = 0;
        }
        double hold = hold(position, weight);
        if (!offGoal) return send(0, hold);

        double most = TRY_SHARE * range * Math.min(TRIES, tries + 1);
        // past its highest point an arm falls by itself: only a driver who asks may try there, with the shortest push
        boolean mayFall = weight.volts(position) * weight.volts(position + HOLD_SHARE * guess + toward * most) < 0;
        if (mayFall) most = TRY_SHARE * range;
        double total = TOTAL_SHARE * range - owed;
        most = Math.min(most, Math.min(total, TRY_END_SHARE * end - guess * toward));
        boolean fits = trying || most >= TRY_SHARE * range / 2;
        boolean harder = tries >= TRIES && Math.abs(wantedPush) > 1.05 * triedPush;
        if (trying) {
            tryS += dt;
            if (tryS >= TRY_S && tryOwed >= most || tryS >= LONGEST_TRY_S) {
                trying = false;
                tries++;
                waitS = 0;
                clockS = 0;
            }
        } else {
            waitS += dt;
            clockS += dt;
            boolean due = clockS >= Math.min(LONGEST_WAIT_S, FIRST_WAIT_S * (1 << Math.min(tries, 8))) && !mayFall;
            if (fits && (tries < TRIES && (due || pressed && waitS >= FIRST_WAIT_S) || harder && due)) {
                trying = true;
                pressed = false;
                tryS = 0;
                tryOwed = 0;
                if (!stick && goal > position) triedUp = Math.max(triedUp, goal - position);
                else if (!stick) triedDown = Math.max(triedDown, position - goal);
            } else if (total < TRY_SHARE * range / 2 && due && tries < TRIES) {
                tries++; // there is no room for this one, so it takes its turn without a push
                clockS = 0;
            } else if (tries >= TRIES && !(harder && fits) && !mayFall && clockS >= FIRST_WAIT_S
                    && Math.abs(wantedPush) >= (onStop ? FIRST_PUSH_VOLTS : HARD_PUSH_VOLTS)) {
                return Double.NaN;
            }
        }
        if (!trying) return send(0, hold);
        triedPush = Math.max(triedPush, Math.abs(wantedPush));
        double limit = most * this.kV / Math.max(TRY_S, dt / 2) + this.kS;
        double p = Math.max(-limit, Math.min(limit, wantedPush));
        return send(p, weight.volts(position) + p);
    }

    private double send(double push, double volts) {
        this.push = push;
        pushToGoal = push * goalWay > 0;
        return volts;
    }

    /** What the encoder did since the last loop, and what is owed now. */
    private void look(double ticks, double dt) {
        double moved = Double.isNaN(lastTicks) ? 0 : ticks - lastTicks;
        lastTicks = ticks;
        double should = Math.max(WEAK_SHARE * Math.abs(push), Math.abs(push) - kS) / kV * dt * ticksPerUnit;
        boolean moves = moved != 0 && Math.abs(moved) >= should / WORTH;
        stillS = moves ? 0 : stillS + dt;
        if (push != 0) way = Math.signum(push);
        double with = moved * way;
        follows = push != 0 && moves && with > 0;
        inARow(Math.abs(moved) >= should / 20 ? moved : 0, dt);
        if (rowS == 0 && rowLoops >= FOLLOW_LOOPS && Math.abs(row) >= FOLLOW_TICKS) {
            if (row * way > 0) trusted();
            else if (paused) {
                sinks(row);
                trusted(); // it counts, so it is not dead
            }
            if (row * way < 0) {
                row = 0;
                rowLoops = 0;
            }
        }
        creeps(paused ? moved : 0);
        if (push == 0 || moves && with < 0) return; // it is held; or it brakes, or something pushes it
        double paid = Math.max(0, Math.min(with, Math.max(1, should)));
        double before = owed;
        double more = (should - WORTH * paid) / ticksPerUnit;
        if (with > FOLLOW_TICKS && rowLoops < 2) more = Math.max(0, more); // one jump is not a motion
        owed = Math.max(0, owed + more);
        if (trying) tryOwed = Math.max(0, tryOwed + more);
        guess += way * should / ticksPerUnit;
        if (paid > 0) {
            guess = before <= 0 ? 0 : guess * Math.min(1, owed / before);
            onStop = false;
        }
        if (owed <= 0) trusted();
    }

    /** It creeps against its last push while it is held. A loose cable can look like that too, so what is owed stays. */
    private void creeps(double moved) {
        if (stillS > CREEP_BREAK_S || moved * way > 0) crept = 0;
        if (moved * way >= 0) return;
        crept += Math.signum(moved);
        if (Math.abs(crept) < CREEP_LOOPS) return;
        sinks(crept);
        crept = 0;
    }

    /** How far it counted one way without a break. */
    private void inARow(double moved, double dt) {
        rowS += dt;
        if (moved == 0) return;
        if (rowS > Math.max(ROW_BREAK_S, 1.5 * dt) || moved * row < 0) {
            row = 0;
            rowLoops = 0;
        }
        rowS = 0;
        row += moved;
        rowLoops++;
    }

    /** It is held, but something moves it: most often its weight. */
    private void sinks(double moved) {
        sank = moved;
        newTries();
    }

    /** After it sank it gets more volts than kG says; when it went the other way, kG is right again. */
    private void learn(double position, Weight planned) {
        if (sank == 0) return;
        double here = planned.volts(position);
        double most = 0;
        for (int i = 0; i <= 8; i++) most = Math.max(most, Math.abs(planned.volts(lowest + (highest - lowest) * i / 8)));
        if (sank * standingPush > 0 || sank * here * (heavier - 1) > 0) {
            heavier = 1;
        } else if (sureHold && here != 0 && Math.abs(here) >= most / 2) {
            // an arm that is almost upright weighs almost nothing there, so nothing can be learned from it
            double more = Math.max(-LOAD_STEP_VOLTS, Math.min(LOAD_STEP_VOLTS, standingPush));
            double limit = MAX_LOAD_VOLTS / most;
            heavier = 1 + Math.max(-limit, Math.min(limit, heavier - 1 + more / here));
        }
        sank = 0;
    }

    /**
     * The volts that hold the weight for sure. Nobody knows where an arm with a dead encoder is, and past its highest point
     * the weight pulls the other way. So this is the smaller of the volts here and where it may be by now. An arm that
     * already was past its highest point is held where the guess says, because without volts it falls.
     */
    private double hold(double position, Weight weight) {
        double here = weight.volts(position);
        if (here < 0) {
            sureHold = false;
            return weight.volts(position + guess);
        }
        double there = weight.volts(position + HOLD_SHARE * guess);
        sureHold = Math.abs(here - there) <= Math.abs(standingPush) / 2;
        if (here * there <= 0) return 0;
        return Math.abs(here) < Math.abs(there) ? here : there;
    }

    private boolean countsBackward(double ticks) {
        double step = Double.isNaN(ticksBefore) ? 0 : ticks - ticksBefore;
        ticksBefore = ticks;
        double with = step * Math.signum(push);
        boolean judged = pushToGoal && Math.abs(push) >= (with < 0 ? BACKWARD_PUSH_VOLTS : RIGHT_WAY_PUSH_VOLTS);
        withPush = judged ? withPush + with : 0;
        if (withPush >= RIGHT_WAY_TICKS) rightWay = true;
        backward = !rightWay && withPush <= -BACKWARD_TICKS;
        return backward;
    }

    /** What the Driver Station shows while the motor only holds the weight although the goal is not reached; else null. */
    String notice() {
        if (!paused || !offGoal) return null;
        return tries < TRIES ? "it stopped before its goal, and the encoder stands still, so the motor only holds its weight. "
                + "Check whether something blocks it, then the encoder cable" : "it stopped before its goal. The motor tried "
                + TRIES + " times, but the encoder did not count, so it only holds the weight, and the same button does not "
                + "start it again. Check the encoder cable first, then rehome or press INIT again";
    }

    /**
     * Refuses a ticks setting of 0 or less when the mechanism is built (at INIT), so it stays off. With a negative
     * number the controller would push away from its goal.
     */
    static void requireTicks(String field, double ticks) {
        if (ticks > 0 && !Double.isInfinite(ticks)) return;
        throw new IllegalArgumentException("Mechanisms." + field + " is " + ticks + ", and it must be more than 0. To "
                + "turn a motor around, change its direction constant");
    }

    /** Why {@link #step} switched it off, for the Driver Station; {@code homesOnStall} is a mechanism that homes without a switch. */
    String problem(String constants, boolean homesOnStall) {
        return backward ? backwardMessage(constants) : message(constants, !homesOnStall);
    }

    static String backwardMessage(String constants) {
        return "switched off: the encoder counts the wrong way. Check that the motor's two power wires are not swapped, "
                + "then the encoder. Mechanisms." + constants + ".DIRECTION alone cannot repair it: it turns the motor and "
                + "its encoder around together";
    }

    /**
     * As {@link #message(String)}, for a mechanism that homes. Without a limit switch, homing takes the place where the
     * encoder stands still as zero, and a dead encoder stands still everywhere: at the wrong height, too.
     */
    static String message(String constants, boolean limitSwitch) {
        return limitSwitch ? message(constants) : message(constants) + ". BEFORE you home it again, move it all the way "
                + "down by hand: without a limit switch, homing cannot tell where the bottom is while the encoder is dead";
    }

    /** The Driver Station's message for a mechanism that was switched off. */
    static String message(String constants) {
        return "switched off: the motor pushed but the encoder did not count. Check the encoder cable first, then whether "
                + "it is jammed. Then rehome or press INIT again. If it happens again, check the gains in Mechanisms." + constants;
    }
}
