// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

/**
 * The homing state machine the Lift and the Arm share: drive with fixed volts toward the bottom stop until a limit switch reads
 * pressed (or, with no switch, until the encoder stops moving: a stall), then zero there. Pure: the mechanism reads the
 * hardware, passes the readings in, and drives the motor while {@link #state()} is {@link State#HOMING}.
 *
 * <pre>
 *   HOMING --switch pressed, or stalled for stallS--&gt; HOMED   (the mechanism zeroes its encoder here)
 *   HOMING --longer than timeoutS--------------------&gt; FAILED  (motor off; restart() tries again)
 *   HOMING --with a switch, still for NO_COUNT_S------&gt; FAILED  (the encoder, the switch, or the mechanism is broken)
 *   any    --fail(): the encoder stood still while the motor pushed--&gt; FAILED
 * </pre>
 *
 * <p>With no switch, a dead encoder looks exactly like a mechanism that rests on its stop, so homing cannot notice it.
 * The first move does ({@link EncoderWatch}).
 *
 * <p>Stall detection counts the mechanism as stopped once its speed stays at or below the stall speed for the stall
 * time, so a mechanism that is already resting on its stop homes after the stall time. Times come from the caller
 * (the auto clock, {@code KineticCommands.nowS()}), so tests and the simulator step it with their own clock. No
 * allocation; never throws.
 */
final class Homing {
    /** Where homing is. */
    public enum State {
        /** Driving toward the bottom stop. */
        HOMING,
        /** Zero is known. */
        HOMED,
        /** Gave up after the timeout: the motor stays off until {@link #restart()}. */
        FAILED
    }

    /**
     * With a limit switch: an encoder that stands still this long (seconds) while homing pushes, with the switch not
     * pressed, ends homing. Without this, a broken switch would leave the motor pushing until the timeout.
     */
    static final double NO_COUNT_S = 1.0;

    private State state = State.HOMING;
    /** Why homing failed, for the Driver Station; null unless FAILED. */
    private String problem;
    private double startS = Double.NaN;
    private double stillSinceS = Double.NaN;

    /** The constant that turns this mechanism's motor around, for the messages. */
    private final String direction;

    /** Starts in {@link State#HOMING}. */
    public Homing(String direction) {
        this.direction = direction;
    }

    /** The current state. */
    public State state() {
        return state;
    }

    /** True once zero is known. */
    public boolean homed() {
        return state == State.HOMED;
    }

    /**
     * Why the motor is off, in plain words, or null when all is well.
     */
    public String problem() {
        return problem;
    }

    /** Gives up for this reason: zero is not known any more, and the motor stays off until {@link #restart()}. */
    public void fail(String why) {
        state = State.FAILED;
        problem = why;
    }

    /**
     * One loop of homing. Does nothing unless the state is {@link State#HOMING}.
     *
     * @param nowS                the time in seconds
     * @param useLimitSwitch      true: finish when {@code limitPressed}; false: finish on a stall
     * @param limitPressed        the bottom limit switch reads pressed
     * @param velocityTicksPerSec the encoder speed (for stall detection)
     * @param stallTicksPerSec    at or below this speed the mechanism counts as stopped
     * @param stallS              how long it must stay stopped to count as a stall
     * @param timeoutS            homing fails after this long
     * @return the state after this loop
     */
    public State step(double nowS, boolean useLimitSwitch, boolean limitPressed, double velocityTicksPerSec,
            double stallTicksPerSec, double stallS, double timeoutS) {
        if (state != State.HOMING) return state;
        if (Double.isNaN(startS)) {
            startS = nowS;
            stillSinceS = nowS;
        }
        boolean moving = !(Math.abs(velocityTicksPerSec) <= stallTicksPerSec); // NaN counts as moving
        if (moving) stillSinceS = nowS;
        if (useLimitSwitch) {
            if (limitPressed) {
                state = State.HOMED;
            } else if (nowS - stillSinceS > NO_COUNT_S) {
                fail("homing failed: the encoder stands still and the limit switch is not pressed. Check the encoder "
                        + "cable, the switch, and whether it is jammed. If it went up, flip " + direction);
            }
        } else if (!moving && nowS - stillSinceS >= stallS) {
            state = State.HOMED;
        }
        if (state == State.HOMING && nowS - startS > timeoutS) {
            fail("homing failed: it did not reach its bottom stop in " + timeoutS + " s. If it went up, flip "
                    + direction);
        }
        return state;
    }

    /** The hub did not answer: a mechanism that seemed to stand still did not have to, so homing times it from the start. */
    public void noReading() {
        if (state == State.HOMING) restart();
    }

    /** Zero is known (a zero carried over from an earlier OpMode, or set by hand). */
    public void markHomed() {
        state = State.HOMED;
        problem = null;
    }

    /** Forgets zero and starts homing again on the next {@link #step}. */
    public void restart() {
        state = State.HOMING;
        problem = null;
        startS = Double.NaN;
        stillSinceS = Double.NaN;
    }

    @Override
    public String toString() {
        return "Homing(" + state + ")";
    }
}
