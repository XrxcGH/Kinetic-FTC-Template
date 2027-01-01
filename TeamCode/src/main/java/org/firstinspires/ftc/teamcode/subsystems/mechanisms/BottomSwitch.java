// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

/**
 * What a pressed bottom switch says after homing. The switch is a better proof of the bottom than the encoder, so it
 * corrects the zero. But a switch that is broken, or wired the other way around, reads pressed at every height. Then the
 * mechanism would think it is at the bottom while it climbs, so that is noticed too. No hardware here.
 */
final class BottomSwitch {
    enum Says {
        NOTHING,
        /** The mechanism rests on its switch: this is zero. Said once per press. */
        ZERO_HERE,
        /** The encoder counted far up while the switch stayed pressed. */
        STUCK
    }

    /** The mechanism must rest this long on the switch (seconds), so a loose wire that flickers changes nothing. */
    static final double REST_S = 0.1;
    private static final double MOVED_TICKS = 3;

    private boolean pressed;
    private boolean said;
    private double lowestTicks;
    private double stillTicks;
    private double stillSinceS;
    /** A switch that is pressed when the OpMode starts counts at once, before anything moves. */
    private boolean first = true;

    /** Homing just set zero here, so the switch has nothing to correct. */
    void homed() {
        first = false;
        pressed = false;
    }

    /** The hub did not answer: a press must last again before it counts. */
    void noReading() {
        first = false;
        pressed = false;
    }

    /** One loop; {@code farTicks} is how far a healthy switch can stay pressed while the mechanism goes up. */
    Says step(double nowS, boolean nowPressed, double ticks, double farTicks) {
        boolean atOnce = first;
        first = false;
        if (!nowPressed) {
            pressed = false;
            return Says.NOTHING;
        }
        if (!pressed) {
            pressed = true;
            said = false;
            lowestTicks = ticks;
            stillTicks = ticks;
            stillSinceS = nowS;
        }
        lowestTicks = Math.min(lowestTicks, ticks);
        if (ticks - lowestTicks > farTicks) return Says.STUCK;
        if (Math.abs(ticks - stillTicks) >= MOVED_TICKS) {
            stillTicks = ticks;
            stillSinceS = nowS;
        }
        if (said || !(atOnce || nowS - stillSinceS >= REST_S)) return Says.NOTHING;
        said = true;
        return Says.ZERO_HERE;
    }

    static String stuckMessage(String constants) {
        return "switched off: the limit switch stays pressed although it moves up. Check the switch and its cable, and "
                + "Mechanisms." + constants + ".LIMIT_PRESSED_STATE. BEFORE you home it again, move it all the way down "
                + "by hand";
    }
}
