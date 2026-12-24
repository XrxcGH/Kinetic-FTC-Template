package org.firstinspires.ftc.teamcode.util;

import com.kinetic.auto.KineticClock;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.RobotConstants.Button;

/**
 * Pressed, released, and held for every button of one gamepad, by {@link Button} (the names RobotConstants.Controls
 * binds actions to, so remapping a button is a one-line change there).
 *
 * <p>Use one instance per gamepad and call {@link #update()} once at the top of each loop (in {@code init_loop} too
 * if INIT reads buttons). Every query in that loop then sees the same snapshot:
 * <pre>
 *   driver.update();
 *   if (driver.pressed(RobotConstants.Controls.DRIVER_RESET_HEADING)) Kinetic.resetHeading();
 *   boolean slow = driver.held(RobotConstants.Controls.DRIVER_SLOW_MODE);
 * </pre>
 *
 * <p>The first update (and the first after {@link #reset()}) only records which buttons are down, so a button held
 * while the OpMode starts does not count as a press. Triggers count as down past
 * {@code RobotConstants.Controls.TRIGGER_THRESHOLD}, read on every update so a live change applies at once.
 * {@link Button#NONE} is never down, so an unbound action never fires. No allocation per loop.
 */
public final class GamepadEdges {
    /** Where the button states come from: the SDK gamepad on the robot, a fake in tests. */
    public interface Source {
        /** True while {@code button} is down. Never called with {@link Button#NONE}. */
        boolean isDown(Button button);
    }

    private static final KineticClock SYSTEM_CLOCK = new KineticClock() {
        @Override
        public double nowS() {
            return System.nanoTime() * 1e-9;
        }
    };
    /** Button.values() allocates a new array on every call, so it is read once. */
    private static final Button[] BUTTONS = Button.values();

    private final Source source;
    private final KineticClock clock;
    private final boolean[] down = new boolean[BUTTONS.length];
    private final boolean[] wasDown = new boolean[BUTTONS.length];
    private final double[] downSinceS = new double[BUTTONS.length];
    /** Whether the button went down while this class watched (not while the OpMode started). */
    private final boolean[] pressSeen = new boolean[BUTTONS.length];
    private double updatedAtS;
    private double updateBeforeS;
    private boolean primed;

    /** Edges of an SDK gamepad ({@code gamepad1} or {@code gamepad2}), on the system clock. */
    public GamepadEdges(final Gamepad gamepad) {
        this(gamepadSource(gamepad), SYSTEM_CLOCK);
    }

    /** Edges of any source, with a clock in seconds for {@link #heldSeconds(Button)} (tests pass fakes). */
    public GamepadEdges(Source source, KineticClock clock) {
        if (source == null) throw new IllegalArgumentException("source is null");
        if (clock == null) throw new IllegalArgumentException("clock is null");
        this.source = source;
        this.clock = clock;
    }

    /** A {@link Source} that reads an SDK gamepad's fields, with triggers past the RobotConstants threshold. */
    public static Source gamepadSource(final Gamepad gamepad) {
        if (gamepad == null) throw new IllegalArgumentException("gamepad is null");
        return new Source() {
            @Override
            public boolean isDown(Button button) {
                return GamepadEdges.isDown(gamepad, button, RobotConstants.Controls.TRIGGER_THRESHOLD);
            }
        };
    }

    /**
     * True while {@code button} is down on {@code gamepad}; a trigger is down past {@code triggerThreshold}. A null
     * gamepad or button, or {@link Button#NONE}, is never down.
     */
    public static boolean isDown(Gamepad gamepad, Button button, double triggerThreshold) {
        if (gamepad == null || button == null) return false;
        switch (button) {
            case A:
                return gamepad.a;
            case B:
                return gamepad.b;
            case X:
                return gamepad.x;
            case Y:
                return gamepad.y;
            case DPAD_UP:
                return gamepad.dpad_up;
            case DPAD_DOWN:
                return gamepad.dpad_down;
            case DPAD_LEFT:
                return gamepad.dpad_left;
            case DPAD_RIGHT:
                return gamepad.dpad_right;
            case LEFT_BUMPER:
                return gamepad.left_bumper;
            case RIGHT_BUMPER:
                return gamepad.right_bumper;
            case LEFT_TRIGGER:
                return gamepad.left_trigger > triggerThreshold;
            case RIGHT_TRIGGER:
                return gamepad.right_trigger > triggerThreshold;
            case LEFT_STICK_BUTTON:
                return gamepad.left_stick_button;
            case RIGHT_STICK_BUTTON:
                return gamepad.right_stick_button;
            case BACK:
                return gamepad.back;
            case START:
                return gamepad.start;
            case NONE:
            default:
                return false;
        }
    }

    /** Reads every button once. Call once per loop, before any query. */
    public void update() {
        double now = clock.nowS();
        for (int i = 0; i < BUTTONS.length; i++) {
            Button b = BUTTONS[i];
            boolean d = b != Button.NONE && source.isDown(b);
            if (d && (!primed || !down[i])) downSinceS[i] = now;
            wasDown[i] = primed ? down[i] : d;
            down[i] = d;
            pressSeen[i] = d && (pressSeen[i] || !wasDown[i]);
        }
        updateBeforeS = updatedAtS;
        updatedAtS = now;
        primed = true;
    }

    /** Forgets every state; the next update only records which buttons are down (no presses or releases). */
    public void reset() {
        primed = false;
        for (int i = 0; i < BUTTONS.length; i++) {
            down[i] = false;
            wasDown[i] = false;
            downSinceS[i] = 0;
            pressSeen[i] = false;
        }
        updatedAtS = 0;
    }

    /** True on the one update where {@code button} went down. */
    public boolean pressed(Button button) {
        int i = index(button);
        return i >= 0 && down[i] && !wasDown[i];
    }

    /** True on the one update where {@code button} came up. */
    public boolean released(Button button) {
        int i = index(button);
        return i >= 0 && !down[i] && wasDown[i];
    }

    /** True while {@code button} is down (including the update it was pressed). */
    public boolean held(Button button) {
        int i = index(button);
        return i >= 0 && down[i];
    }

    /** Seconds {@code button} has been down as of the last update; 0 while it is up. */
    public double heldSeconds(Button button) {
        int i = index(button);
        if (i < 0 || !down[i]) return 0;
        double s = updatedAtS - downSinceS[i];
        return s > 0 ? s : 0;
    }

    /** True while {@code button} has been down for at least {@code seconds} (a long press). */
    public boolean heldFor(Button button, double seconds) {
        return held(button) && heldSeconds(button) >= seconds;
    }

    /**
     * True on the one update where {@code button} has been down for {@code seconds}: for an action that a short, accidental
     * press must not start. A button that was already down when the OpMode started does not count.
     */
    public boolean longPressed(Button button, double seconds) {
        int i = index(button);
        return i >= 0 && pressSeen[i] && updatedAtS - downSinceS[i] >= seconds
                && updateBeforeS - downSinceS[i] < seconds;
    }

    private static int index(Button button) {
        return button == null || button == Button.NONE ? -1 : button.ordinal();
    }
}
