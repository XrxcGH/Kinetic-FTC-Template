// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.util;

import com.kinetic.auto.KineticClock;

/**
 * Limits how fast a value may change, in units per second: a joystick command, a lift target, or a motor power that
 * should ramp instead of jump.
 *
 * <p>The rise rate limits changes upward (toward larger values) and the fall rate limits changes downward. Use
 * {@link Double#POSITIVE_INFINITY} for a direction that should not be limited. The rates may be changed at any time
 * (for example from a tunable in RobotConstants), and the next {@link #calculate(double)} uses them.
 *
 * <p>Call {@link #calculate(double)} once per loop. {@link #reset(double)} jumps straight to a value (for example when
 * an OpMode starts or a mechanism is homed). One instance per value; not thread safe. No allocation per call.
 *
 * <p>The template itself does not use it. It is here for your own code.
 */
public final class SlewRateLimiter {
    private static final KineticClock SYSTEM_CLOCK = new KineticClock() {
        @Override
        public double nowS() {
            return System.nanoTime() * 1e-9;
        }
    };

    private final KineticClock clock;
    private double riseRatePerS;
    private double fallRatePerS;
    private double value;
    private double lastTimeS;

    /** The same limit both ways, in units per second; starts at 0 on the system clock. */
    public SlewRateLimiter(double ratePerS) {
        this(ratePerS, ratePerS, 0, SYSTEM_CLOCK);
    }

    /** Separate rise and fall limits, in units per second (both 0 or more); starts at 0 on the system clock. */
    public SlewRateLimiter(double riseRatePerS, double fallRatePerS) {
        this(riseRatePerS, fallRatePerS, 0, SYSTEM_CLOCK);
    }

    /**
     * Separate rise and fall limits, a starting value, and a clock in seconds (tests and the simulator pass their own).
     */
    public SlewRateLimiter(double riseRatePerS, double fallRatePerS, double initialValue, KineticClock clock) {
        if (clock == null) throw new IllegalArgumentException("clock is null");
        this.clock = clock;
        setRates(riseRatePerS, fallRatePerS);
        this.value = initialValue;
        this.lastTimeS = clock.nowS();
    }

    /** Changes both limits, in units per second (both 0 or more; infinity means no limit). */
    public void setRates(double riseRatePerS, double fallRatePerS) {
        if (!(riseRatePerS >= 0) || !(fallRatePerS >= 0)) {
            throw new IllegalArgumentException("Slew rates must be 0 or more (got " + riseRatePerS + " and "
                    + fallRatePerS + ").");
        }
        this.riseRatePerS = riseRatePerS;
        this.fallRatePerS = fallRatePerS;
    }

    /** Changes both limits to the same rate, in units per second. */
    public void setRate(double ratePerS) {
        setRates(ratePerS, ratePerS);
    }

    public double riseRatePerS() {
        return riseRatePerS;
    }

    public double fallRatePerS() {
        return fallRatePerS;
    }

    /**
     * Moves toward {@code input} no faster than the limits allow since the last call, and returns the new value. A
     * NaN input is ignored (the value holds). Time running backward counts as no time.
     */
    public double calculate(double input) {
        double now = clock.nowS();
        double dt = now - lastTimeS;
        lastTimeS = now;
        if (!(dt > 0)) dt = 0;
        if (Double.isNaN(input)) return value;
        double delta = input - value;
        // An infinite rate times dt = 0 is NaN, and "delta > NaN" is false, so an unlimited direction still jumps.
        if (delta > 0) {
            double maxUp = riseRatePerS * dt;
            value = delta > maxUp ? value + maxUp : input;
        } else if (delta < 0) {
            double maxDown = fallRatePerS * dt;
            value = -delta > maxDown ? value - maxDown : input;
        }
        return value;
    }

    /** Jumps to {@code value} now, with no limit; the next call measures time from here. */
    public void reset(double value) {
        this.value = value;
        this.lastTimeS = clock.nowS();
    }

    /** The value the last call returned (or the reset value). */
    public double lastValue() {
        return value;
    }
}
