package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

/**
 * Notices an encoder that stands still although the motor pushes. A lift whose encoder cable came loose reads "0 inches"
 * forever, so its controller pushes harder and harder until the lift slams into its top stop. The Lift, the Arm, and the
 * Turret send their volts through {@link #step} every loop.
 *
 * <p>No program can tell a dead encoder from a mechanism that something holds: in both cases the motor pushes and the count
 * stays the same. So the watch does what is right for both:
 * <ol>
 *   <li><b>It guesses.</b> While the encoder stands still, it adds up how far the volts would have moved the mechanism
 *       (volts divided by kV). Every {@link #MOVED_TICKS} counts start the guess again at 0.</li>
 *   <li><b>It pauses.</b> When the guess is {@link #GOAL_SHARE} of the way to the goal, or {@link #BLIND_SHARE} of the
 *       whole travel, the motor only holds the weight. A mechanism that something holds stays there, and so does one with a
 *       dead encoder.</li>
 *   <li><b>It tries again.</b> After 0.5, 1, and 2 seconds, and at once when somebody asks for a goal, it gives a short,
 *       weak push. When the encoder counts, whatever held the mechanism is gone, and the move goes on.</li>
 *   <li><b>It gives up.</b> When {@link #TRIES} tries in a row failed, whether the clock or a button started them, a
 *       mechanism that still wants a hard push is switched off. With a small push it stays paused, because friction alone
 *       can hold a healthy mechanism that long. So does an arm that would fall over its highest point without volts. Asking
 *       again does not start another try then, unless the push grew (kI) or the goal is farther away than the ones that
 *       failed. The encoder, a rehome, or the next INIT starts the count again.</li>
 * </ol>
 *
 * <p>Only the encoder starts the guess again, never a new goal. So a mechanism with a dead encoder cannot be sent to its
 * end stop in many small steps: the tries end when the guess is {@link #END_SHARE} of the way to the soft limit.
 *
 * <p>An arm has a highest point, and past it the weight pulls the other way. So a paused arm that may be close to it gets
 * less volts than its weight needs, or none, and it does not try by itself.
 *
 * <p>A mechanism that is heavier than kG says sinks when it is paused. Its encoder counts then, so it goes on, and the
 * watch remembers the volts that held it.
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

    /** The encoder moved when it changed by this many ticks; less may be a shaking robot. */
    static final double MOVED_TICKS = 3;
    /** This many are enough in the direction of the push: a shaking robot counts back and forth. */
    static final double PUSHED_TICKS = 1;
    /** With the encoder standing still, the mechanism is pushed at most this part of its whole travel. */
    static final double BLIND_SHARE = 0.06;
    /** And this part of the way to its goal (but two tolerances are always fine): a motor may be faster than kV says. */
    static final double GOAL_SHARE = 0.75;
    /** The first try pushes about this part of the whole travel, the second twice, and every later one three times as far. */
    static final double TRY_SHARE = 0.01;
    static final int TRIES = 3;
    /** However many goals are asked for, the tries end at this part of the way to the soft limit. */
    static final double END_SHARE = 0.75;
    /** After the first three, tries end when the guess is this part of the whole travel. */
    static final double MORE_SHARE = 0.2;
    /** The first try comes after this long (seconds), and each later one after twice as long, up to the longest. */
    static final double FIRST_WAIT_S = 0.5;
    static final double LONGEST_WAIT_S = 4;
    /** A try is at least this long (seconds): a motor needs a moment to turn. */
    static final double TRY_S = 0.05;
    /** Friction and load can hold a healthy mechanism against a smaller push than this (volts), so it is not switched off. */
    static final double HARD_PUSH_VOLTS = 3.0;
    /**
     * The same until the encoder counted for the first time since zero was set. The mechanism then still rests on its
     * stop, so switching it off by mistake does no harm, and a small push is enough to ask for an answer.
     */
    static final double FIRST_PUSH_VOLTS = 0.3;
    /** The most that a mechanism may weigh more than kG says (volts). */
    static final double MAX_LOAD_VOLTS = 2.5;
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
    private double lastS = Double.NaN;
    private double stillTicks = Double.NaN;
    /** The lowest and the highest count since then, and for how long (seconds) there was no new one. */
    private double low;
    private double high;
    private double stillS;
    /** The push of the last loop: the volts that were sent, without the volts that hold the weight. */
    private double push;
    private boolean pushToGoal;
    /** How far the mechanism may have moved since the encoder last counted (inches or degrees; negative: down). */
    private double guess;
    /** Volts on top of the weight that hold it still; learned when it sank. */
    private double load;

    private boolean paused;
    private boolean trying;
    private boolean offGoal;
    private double goalWay;
    /** The goal changed since the encoder last counted. */
    private boolean newGoals;
    private double standingPush;
    /** The motor held all of the weight, so when it sinks anyway, it is heavier than kG says. */
    private boolean sureHold;
    /** The tries that failed in a row since the encoder last counted, whoever started them: the clock or a button. */
    private int tries;
    private double waitS;
    private double tryS;
    private double tried;
    /** The hardest push that failed. One that is harder (kI) gets another try. */
    private double triedPush;
    /** The goal farthest away that a try did not reach (inches or degrees from here). */
    private double triedWay;

    private double lastGoal = Double.NaN;
    private boolean asked;
    private boolean askedBefore;

    private boolean counted;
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
     * Starts again, when zero is set. {@code counted} is true when the encoder already worked and the mechanism may be
     * raised (a zero carried over from the autonomous). {@code rightWay} is true only when the encoder was seen to count
     * the right way ({@link #rightWay()}).
     */
    void restart(boolean counted, boolean rightWay) {
        this.counted = counted;
        this.rightWay = rightWay;
        backward = false;
        load = 0;
        noReading();
        goOn();
    }

    /** Whether the encoder was seen to count the way the motor pushes. */
    boolean rightWay() {
        return rightWay;
    }

    /** The hub did not answer: what the encoder did meanwhile says nothing about it. */
    void noReading() {
        withPush = 0;
        ticksBefore = Double.NaN;
        stillTicks = Double.NaN;
        lastS = Double.NaN;
        push = 0;
        guessAgain();
    }

    private void guessAgain() {
        guess = 0;
        paused = false;
        trying = false;
        newGoals = false;
        waitS = 0;
    }

    private void goOn() {
        guessAgain();
        tries = 0;
        triedPush = 0;
        triedWay = 0;
    }

    /** Somebody asked for a goal, maybe the same one again: a paused mechanism tries at once. */
    void ask() {
        asked = true;
    }

    /** How fast the volts that were sent last move it (ticks per second). */
    double sentTicksPerS() {
        return speed(push) * ticksPerUnit;
    }

    private double speed(double volts) {
        return kV > 0 ? volts / kV : 0;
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
     * @param kV        volts per unit per second; without one, a guess from the planned top speed
     * @param weight    the volts that hold it
     * @return the volts to send, or "not a number" when the motor must be switched off
     */
    double step(double nowS, double ticks, double position, double goal, double tolerance, double wanted, double kV,
            Weight weight) {
        this.kV = kV > 0 ? kV : MechanismBattery.orNominal(Double.NaN) / 2 / maxVelocity;
        double dt = Double.isNaN(lastS) ? 0 : Math.max(0, Math.min(MAX_LOOP_S, nowS - lastS));
        lastS = nowS;
        boolean stick = Double.isNaN(goal);
        if (countsBackward(ticks)) return Double.NaN;
        look(ticks, dt);
        boolean newGoal = !stick && goal != lastGoal;
        lastGoal = goal;
        boolean pressed = asked && !askedBefore || newGoal;
        askedBefore = asked;
        asked = false;

        double wantedPush = wanted - weight.volts(position) - load;
        double way = Math.signum(wantedPush);
        if (stick && Math.abs(wantedPush) < STICK_VOLTS) goOn();
        double range = highest - lowest;
        double left = stick ? BLIND_SHARE * range
                : Math.min(BLIND_SHARE * range, Math.max(GOAL_SHARE * Math.abs(goal - position), 2 * tolerance));
        offGoal = stick || Math.abs(goal - position) > tolerance;
        goalWay = !offGoal ? 0 : stick ? way : Math.signum(goal - position);
        double room = left - guess * way;
        if (newGoal) { // the guess and the failed tries stay: only the encoder can start them again
            load = 0; // it may have dropped the game piece
            // friction can explain a short move that failed, so a goal farther away gets its own three tries
            if (Math.abs(goal - position) > 1.1 * triedWay) tries = 0;
            if (tries >= TRIES) waitS = 0; // a new goal makes the push jump for a moment, and that is not kI
            else if (room >= TRY_SHARE * range) paused = false;
            newGoals = paused;
        }
        if (!paused) {
            double most = Math.max(0, room) * this.kV / (dt + COAST_S);
            if (stillS < STILL_S || guess * way <= 0 || Math.abs(wantedPush) <= most) return send(wantedPush, wanted);
            if (room > TRY_SHARE * range) return send(way * most, weight.volts(position) + load + way * most);
            paused = true;
            standingPush = wantedPush;
            waitS = 0;
        }
        double hold = hold(position, weight) + load;
        if (!offGoal) return send(0, hold);

        double most = TRY_SHARE * range * Math.min(TRIES, tries + 1);
        // past its highest point an arm falls by itself: only a driver who asks again may try there, with the shortest push
        boolean mayFall = weight.volts(position) * weight.volts(position + HOLD_SHARE * guess + way * most) < 0;
        if (mayFall) most = TRY_SHARE * range;
        double end = way > 0 ? highest - position : position - lowest;
        double after = Math.abs(guess) + most;
        boolean first = tries < TRIES && (!newGoals || after <= END_SHARE * end);
        boolean harder = Math.abs(wantedPush) > 1.05 * triedPush;
        boolean more = tries >= TRIES && harder && after <= END_SHARE * end && (newGoals || after <= MORE_SHARE * range);
        if (mayFall && !pressed) first = more = false;
        if (trying) {
            tryS += dt;
            if (tryS >= TRY_S && tried >= most || tryS >= 1) {
                trying = false;
                tries++;
                waitS = 0;
            }
        } else {
            waitS += dt;
            double hard = counted ? HARD_PUSH_VOLTS : FIRST_PUSH_VOLTS;
            if (tries >= TRIES && !more && !mayFall && Math.abs(wantedPush) >= hard) return Double.NaN;
            boolean due = waitS >= Math.min(LONGEST_WAIT_S, FIRST_WAIT_S * (1 << Math.min(tries, 8)));
            if (first && (pressed || due) || more && due) {
                trying = true;
                tryS = 0;
                tried = 0;
                if (!stick) triedWay = Math.max(triedWay, Math.abs(goal - position));
            }
        }
        if (!trying) return send(0, hold);
        triedPush = Math.max(triedPush, Math.abs(wantedPush));
        double limit = most * this.kV / Math.max(TRY_S, dt / 2);
        double p = Math.max(-limit, Math.min(limit, wantedPush));
        return send(p, weight.volts(position) + load + p);
    }

    private double send(double push, double volts) {
        this.push = push;
        pushToGoal = push * goalWay > 0;
        return volts;
    }

    /** What the encoder did since the last loop, and the new guess. */
    private void look(double ticks, double dt) {
        double way = speed(push) * dt;
        if (Double.isNaN(stillTicks)) stillTicks = low = high = ticks;
        stillS = ticks < low || ticks > high ? 0 : stillS + dt;
        low = Math.min(low, ticks);
        high = Math.max(high, ticks);
        double moved = ticks - stillTicks;
        if (Math.abs(moved) < MOVED_TICKS && !(push != 0 && moved * Math.signum(push) >= PUSHED_TICKS)) {
            guess += way;
            tried += Math.abs(way);
            return;
        }
        stillTicks = low = high = ticks;
        counted = true;
        if (paused && !trying) {
            // it sank, so it needs more than its weight; or it went up, so it needs less than it did before
            if (moved * standingPush > 0 || moved * load > 0) load = 0;
            else if (Math.abs(load + standingPush) <= MAX_LOAD_VOLTS && sureHold) load += standingPush;
        }
        goOn();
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
