// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.util;

import com.kinetic.auto.KineticClock;

/**
 * Ignores a boolean signal's changes until they have lasted a set time: a limit switch that chatters, a color sensor
 * that flickers at the edge of a game piece, or a beam break that should see a piece for a moment before it counts.
 *
 * <ul>
 *   <li>{@link Type#RISING}: the output turns on only after the input has been on for the time, and turns off at
 *       once.</li>
 *   <li>{@link Type#FALLING}: the output turns off only after the input has been off for the time, and turns on at
 *       once.</li>
 *   <li>{@link Type#BOTH}: the output changes either way only after the input has held its new state for the
 *       time.</li>
 * </ul>
 *
 * <p>Call {@link #calculate(boolean)} once per loop. The time may be changed at any time (for example from a tunable in
 * RobotConstants). One instance per signal; not thread safe. No allocation per call.
 *
 * <p>The template itself does not use it. It is here for your own code.
 */
public final class Debounce {
    /** Which changes wait for the debounce time. */
    public enum Type {
        RISING, FALLING, BOTH
    }

    private static final KineticClock SYSTEM_CLOCK = new KineticClock() {
        @Override
        public double nowS() {
            return System.nanoTime() * 1e-9;
        }
    };

    private final KineticClock clock;
    private final Type type;
    private double timeS;
    /** The settled state: RISING stays off, FALLING stays on, and BOTH follows the debounced output. */
    private boolean baseline;
    /** True while the input differs from the baseline; changedAtS is when that started (the first call that saw it). */
    private boolean pending;
    private double changedAtS;
    private boolean output;

    /** A debouncer of {@code type} that waits {@code timeS} seconds, on the system clock. BOTH starts off. */
    public Debounce(double timeS, Type type) {
        this(timeS, type, false, SYSTEM_CLOCK);
    }

    /**
     * A debouncer with a starting state for BOTH (RISING always starts off and FALLING on) and a clock in seconds
     * (tests and the simulator pass their own).
     */
    public Debounce(double timeS, Type type, boolean initialState, KineticClock clock) {
        if (type == null) throw new IllegalArgumentException("type is null");
        if (clock == null) throw new IllegalArgumentException("clock is null");
        this.type = type;
        this.clock = clock;
        setTime(timeS);
        reset(initialState);
    }

    /** Changes the debounce time in seconds (0 or more; 0 passes every change through). */
    public void setTime(double timeS) {
        if (!(timeS >= 0) || Double.isInfinite(timeS)) {
            throw new IllegalArgumentException("Debounce time must be 0 s or more (got " + timeS + ").");
        }
        this.timeS = timeS;
    }

    public double timeS() {
        return timeS;
    }

    public Type type() {
        return type;
    }

    /**
     * Feeds this loop's raw input and returns the debounced output. A change counts from the first call that sees it,
     * so a gap between calls never makes a change look older than it is.
     */
    public boolean calculate(boolean input) {
        double now = clock.nowS();
        if (input == baseline) {
            pending = false;
            output = baseline;
            return output;
        }
        if (!pending) {
            pending = true;
            changedAtS = now;
        }
        if (now - changedAtS >= timeS) {
            if (type == Type.BOTH) {
                baseline = input;
                pending = false;
            }
            output = input;
        } else {
            output = baseline;
        }
        return output;
    }

    /** The output the last call returned. */
    public boolean get() {
        return output;
    }

    /** Settles at once: BOTH takes {@code state}; RISING goes off and FALLING on. The timer starts over. */
    public void reset(boolean state) {
        baseline = type == Type.RISING ? false : type == Type.FALLING || state;
        output = baseline;
        pending = false;
    }
}
