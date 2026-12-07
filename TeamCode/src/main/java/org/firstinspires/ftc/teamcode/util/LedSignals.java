package org.firstinspires.ftc.teamcode.util;

/**
 * Named light signals as data: what each robot state looks like (a color, solid or blinking) and which wins when
 * several are on at once. This class drives no device. An LED subsystem asks {@link Requests#top()} for the signal to
 * show and {@link Signal#lit(double)} whether it is lit at this moment, then sends {@link Signal#color} to its device:
 * the RGB values to a gamepad ({@code gamepad.setLedColor}) or an RGB LED, or {@link Color#blinkinPattern} to a REV
 * Blinkin ({@code RevBlinkinLedDriver.BlinkinPattern.valueOf}).
 *
 * <p>To change a signal, edit its row in {@link Signal}; to add one, add a row (a higher priority wins). Each row keeps
 * a distinct color or blink so the drive team can tell signals apart, and no alert relies on color alone: every alert
 * blinks, and solid colors only report steady states.
 */
public final class LedSignals {
    private LedSignals() {
    }

    /** A light color: red, green, and blue from 0 to 1, and the REV Blinkin solid color pattern with that name. */
    public enum Color {
        OFF(0, 0, 0, "BLACK"),
        RED(1, 0, 0, "RED"),
        BLUE(0, 0, 1, "BLUE"),
        GREEN(0, 1, 0, "GREEN"),
        YELLOW(1, 1, 0, "YELLOW"),
        ORANGE(1, 0.5, 0, "ORANGE"),
        VIOLET(0.56, 0, 1, "VIOLET"),
        WHITE(1, 1, 1, "WHITE");

        public final double red;
        public final double green;
        public final double blue;
        /** The name of the matching {@code RevBlinkinLedDriver.BlinkinPattern} solid color. */
        public final String blinkinPattern;

        Color(double red, double green, double blue, String blinkinPattern) {
            this.red = red;
            this.green = green;
            this.blue = blue;
            this.blinkinPattern = blinkinPattern;
        }
    }

    /** How a signal shows its color. */
    public enum Mode {
        /** Always lit. */
        SOLID,
        /** Lit for the first half of each period, dark for the second. */
        BLINK
    }

    /**
     * The robot's signals, lowest priority first. Generic states every robot has; rename or add rows for your game.
     * Blink periods are in seconds.
     */
    public enum Signal {
        /** Nothing to report. */
        OFF(0, Color.OFF, Mode.SOLID, 0),
        /** Initialized and waiting for start. */
        READY(10, Color.WHITE, Mode.SOLID, 0),
        /** The red alliance is selected. */
        ALLIANCE_RED(20, Color.RED, Mode.SOLID, 0),
        /** The blue alliance is selected. */
        ALLIANCE_BLUE(20, Color.BLUE, Mode.SOLID, 0),
        /** The intake is running. */
        INTAKING(30, Color.YELLOW, Mode.BLINK, 0.5),
        /** A game piece is held. */
        HAS_GAME_PIECE(40, Color.GREEN, Mode.SOLID, 0),
        /** A mechanism reached its target (at speed, at angle, or aligned). */
        AT_TARGET(50, Color.GREEN, Mode.BLINK, 0.25),
        /** Endgame has started. */
        ENDGAME(60, Color.VIOLET, Mode.BLINK, 0.5),
        /** The battery is low. */
        LOW_BATTERY(70, Color.ORANGE, Mode.BLINK, 1.0),
        /** A device is missing or a subsystem failed. */
        FAULT(80, Color.RED, Mode.BLINK, 0.2);

        /** Higher wins when several signals are requested. */
        public final int priority;
        public final Color color;
        public final Mode mode;
        /** Seconds per blink (on and off); 0 for solid. */
        public final double periodS;

        Signal(int priority, Color color, Mode mode, double periodS) {
            this.priority = priority;
            this.color = color;
            this.mode = mode;
            this.periodS = periodS;
        }

        /** True when the light is on at {@code timeS} seconds (any running clock; blinks start lit at time 0). */
        public boolean lit(double timeS) {
            if (color == Color.OFF) return false;
            if (mode == Mode.SOLID || !(periodS > 0)) return true;
            double phase = (timeS % periodS) / periodS;
            if (phase < 0) phase += 1;
            return phase < 0.5;
        }

        /** The color to show at {@code timeS}: {@link #color} while lit, {@link Color#OFF} while dark. */
        public Color colorAt(double timeS) {
            return lit(timeS) ? color : Color.OFF;
        }
    }

    /**
     * The signals requested this loop; {@link #top()} picks the highest priority (the earlier row on a tie). Clear at
     * the start of each loop, request what applies, then read top(). No allocation per loop.
     */
    public static final class Requests {
        /** Signal.values() allocates a new array on every call, so it is read once. */
        private static final Signal[] SIGNALS = Signal.values();
        private final boolean[] on = new boolean[SIGNALS.length];

        /** Turns {@code signal} on until the next {@link #clear()}. */
        public void request(Signal signal) {
            if (signal != null) on[signal.ordinal()] = true;
        }

        /** Turns {@code signal} on when {@code when} is true (a shorthand for an if). */
        public void requestIf(boolean when, Signal signal) {
            if (when) request(signal);
        }

        /** True when {@code signal} was requested since the last clear. */
        public boolean isRequested(Signal signal) {
            return signal != null && on[signal.ordinal()];
        }

        /** Turns every signal off. */
        public void clear() {
            for (int i = 0; i < on.length; i++) on[i] = false;
        }

        /** The highest-priority requested signal, or {@link Signal#OFF} when none is. */
        public Signal top() {
            Signal best = Signal.OFF;
            boolean found = false;
            for (int i = 0; i < SIGNALS.length; i++) {
                if (!on[i]) continue;
                Signal s = SIGNALS[i];
                if (!found || s.priority > best.priority) {
                    best = s;
                    found = true;
                }
            }
            return best;
        }
    }
}
