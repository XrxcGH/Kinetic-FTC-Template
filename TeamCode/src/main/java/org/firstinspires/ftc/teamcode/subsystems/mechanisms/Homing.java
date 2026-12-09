package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

/**
 * The homing state machine the Lift and the Arm share: drive slowly toward the bottom stop until a limit switch reads
 * pressed (or, with no switch, until the encoder stops moving: a stall), then zero there. Pure: the mechanism reads the
 * hardware, passes the readings in, and drives the motor while {@link #state()} is {@link State#HOMING}.
 *
 * <pre>
 *   HOMING --switch pressed, or stalled for stallS--&gt; HOMED   (the mechanism zeroes its encoder here)
 *   HOMING --longer than timeoutS--------------------&gt; FAILED  (motor off; restart() tries again)
 * </pre>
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

    private State state = State.HOMING;
    private double startS = Double.NaN;
    private double stillSinceS = Double.NaN;

    /** Starts in {@link State#HOMING}. */
    public Homing() {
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
        if (useLimitSwitch) {
            if (limitPressed) state = State.HOMED;
        } else {
            boolean moving = !(Math.abs(velocityTicksPerSec) <= stallTicksPerSec); // NaN counts as moving
            if (moving) stillSinceS = nowS;
            else if (nowS - stillSinceS >= stallS) state = State.HOMED;
        }
        if (state == State.HOMING && nowS - startS > timeoutS) state = State.FAILED;
        return state;
    }

    /** Zero is known (a zero carried over from an earlier OpMode, or set by hand). */
    public void markHomed() {
        state = State.HOMED;
    }

    /** Forgets zero and starts homing again on the next {@link #step}. */
    public void restart() {
        state = State.HOMING;
        startS = Double.NaN;
        stillSinceS = Double.NaN;
    }

    @Override
    public String toString() {
        return "Homing(" + state + ")";
    }
}
