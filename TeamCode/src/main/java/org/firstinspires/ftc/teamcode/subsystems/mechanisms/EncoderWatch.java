package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

/**
 * Notices an encoder that stands still although the motor pushes. A lift whose encoder cable came loose reads "0 inches"
 * forever, so its controller pushes harder and harder until the lift slams into its top stop. The Lift, the Arm, and the
 * Turret ask this class every loop, and cut the motor's power when {@link #stuck} says so.
 *
 * <p>How it decides: it adds up volts times seconds while the encoder stands still. A motor turns about as far as this
 * sum says, whether it gets 1 volt for 1.5 seconds or 6 volts for a quarter second, so the sum limits how far the
 * mechanism can run away. Three counts of the encoder start the sum again.
 *
 * <p>What must not count, or a healthy mechanism would be switched off:
 * <ul>
 *   <li>Holding still at the goal. There the encoder is supposed to stand still.</li>
 *   <li>The volts that already held the mechanism when it last moved. A heavy lift needs them just to stay up, so only
 *       the push on top of them counts. (Unless the motor pushes much harder than gravity can explain:
 *       {@link #HARD_PUSH_VOLTS}.)</li>
 *   <li>A slow mechanism. It still counts a few ticks, and that is enough.</li>
 * </ul>
 *
 * <p>It also notices an encoder that counts backward: the motor pushes toward the goal, and the count moves away from it.
 * That is judged only until the encoder counted the right way once, because later it may be a heavy load that sinks.
 *
 * <p>It cannot tell a dead encoder from a mechanism that is jammed, or from gains that are much too weak. The motor should
 * stop for the first two, and the message names all three. A push below {@link #PUSH_VOLTS} is not noticed once the
 * encoder has counted, because it may only be a heavy load.
 * No hardware here, so unit tests check every case.
 */
final class EncoderWatch {
    /** The encoder moved when it changed by this many ticks; less may be a shaking robot. */
    static final double MOVED_TICKS = 3;
    /** Volts more than the encoder last moved with: below this, load and friction can hold a healthy mechanism still. */
    static final double PUSH_VOLTS = 2.0;
    /**
     * The same until the encoder counted for the first time since zero was set. The mechanism then still rests on its
     * stop, so switching it off by mistake does no harm, and a small push is enough to ask for an answer.
     */
    static final double FIRST_PUSH_VOLTS = 0.3;
    /** Stuck after this many volts times seconds of push, and never before {@link #MIN_PUSH_S} seconds. */
    static final double PUSH_VOLT_SECONDS = 1.5;
    static final double MIN_PUSH_S = 0.25;
    /** This many volts more than the gravity volts always count, whatever it last moved with. */
    static final double HARD_PUSH_VOLTS = 3.0;
    /** An encoder that counted this far against the motor's push is backward; this far with it, and it is right. */
    static final double BACKWARD_TICKS = 30;
    static final double RIGHT_WAY_TICKS = 10;
    /** Only a push of this many volts more than the load is judged. */
    static final double BACKWARD_PUSH_VOLTS = 1.0;
    /** A driver's stick has no goal: only a push this hard is watched, because a small one may not move it. */
    static final double STICK_VOLTS = 3.0;
    /** One slow loop counts as at most this long. */
    private static final double MAX_LOOP_S = 0.1;

    private boolean counted;
    private boolean rightWay;
    private boolean backward;
    private double withPush;
    private double ticksBefore = Double.NaN;
    private double lastTicks = Double.NaN;
    private double lastMoveVolts;
    private double lastS = Double.NaN;
    private double pushed;
    private double pushS;

    /**
     * Starts again, when zero is set. {@code counted} is true when the encoder already worked and the mechanism may be
     * raised (a zero carried over from the autonomous).
     */
    void restart(boolean counted) {
        this.counted = counted;
        rightWay = counted;
        backward = false;
        withPush = 0;
        ticksBefore = Double.NaN;
        lastTicks = Double.NaN;
        lastMoveVolts = 0;
        lastS = Double.NaN;
        settle();
    }

    /** The hub did not answer: what the encoder did meanwhile says nothing about it. */
    void noReading() {
        withPush = 0;
        ticksBefore = Double.NaN;
        lastTicks = Double.NaN;
        lastS = Double.NaN;
        settle();
    }

    private void settle() {
        pushed = 0;
        pushS = 0;
    }

    /**
     * One loop.
     *
     * @param nowS         the time in seconds
     * @param ticks        the encoder's position
     * @param volts        the volts the motor gets this loop
     * @param gravityVolts the volts that hold the mechanism against gravity (0 for a turret)
     * @param direction    1 when the goal is above the mechanism, -1 when it is below, 0 when it is there or there is
     *                     no goal
     * @return true when the motor must be switched off
     */
    boolean stuck(double nowS, double ticks, double volts, double gravityVolts, double direction) {
        double dt = Double.isNaN(lastS) ? 0 : Math.max(0, Math.min(MAX_LOOP_S, nowS - lastS));
        lastS = nowS;
        if (Double.isNaN(lastTicks)) lastTicks = ticks;
        if (countsBackward(ticks, direction, direction * (volts - gravityVolts))) return true;
        boolean moved = Math.abs(ticks - lastTicks) >= MOVED_TICKS;
        if (moved) counted = true;
        if (moved || direction == 0) {
            lastTicks = ticks;
            lastMoveVolts = volts;
            settle();
            return false;
        }
        double push = direction * (volts - lastMoveVolts);
        double hardPush = direction * (volts - gravityVolts);
        if (hardPush >= HARD_PUSH_VOLTS) push = Math.max(push, hardPush);
        if (push >= (counted ? PUSH_VOLTS : FIRST_PUSH_VOLTS)) {
            pushed += push * dt;
            pushS += dt;
        }
        return pushed >= PUSH_VOLT_SECONDS && pushS >= MIN_PUSH_S;
    }

    private boolean countsBackward(double ticks, double direction, double push) {
        double step = Double.isNaN(ticksBefore) ? 0 : ticks - ticksBefore;
        ticksBefore = ticks;
        withPush = push >= BACKWARD_PUSH_VOLTS ? withPush + step * direction : 0;
        if (withPush >= RIGHT_WAY_TICKS) rightWay = true;
        backward = !rightWay && withPush <= -BACKWARD_TICKS;
        return backward;
    }

    /** The direction for {@link #stuck} while a driver's stick turns the mechanism, so there is no goal. */
    static double stickDirection(double volts) {
        return Math.abs(volts) >= STICK_VOLTS ? Math.signum(volts) : 0;
    }

    /** 1, -1, or 0 for {@link #stuck}: where the goal is, seen from the position. A goal of NaN means none. */
    static double direction(double goal, double position, double tolerance) {
        double error = goal - position;
        return Math.abs(error) > tolerance ? Math.signum(error) : 0; // NaN gives 0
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

    /** What {@link #stuck} found, for the Driver Station; {@code homesOnStall} is a mechanism that homes without a switch. */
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
        return "switched off: the motor pushed but the encoder did not count. Check the encoder cable, then whether it "
                + "is jammed, then the gains in Mechanisms." + constants;
    }
}
