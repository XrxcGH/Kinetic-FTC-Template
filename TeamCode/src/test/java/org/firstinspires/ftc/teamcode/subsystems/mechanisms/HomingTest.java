// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/** The shared homing state machine on its own: limit switch, stall, timeout, and restart, with made-up times. */
public class HomingTest {
    private static final double STALL_TPS = 20;
    private static final double STALL_S = 0.3;
    private static final double TIMEOUT_S = 2.0;

    private static Homing.State switchStep(Homing h, double t, boolean pressed) {
        return h.step(t, true, pressed, 500, STALL_TPS, STALL_S, TIMEOUT_S);
    }

    private static Homing.State stallStep(Homing h, double t, double velocity) {
        return h.step(t, false, false, velocity, STALL_TPS, STALL_S, TIMEOUT_S);
    }

    @Test
    public void startsHomingAndFinishesWhenTheSwitchReadsPressed() {
        Homing h = new Homing("Mechanisms.Arm.DIRECTION");
        assertEquals(Homing.State.HOMING, h.state());
        assertFalse(h.homed());
        assertEquals(Homing.State.HOMING, switchStep(h, 10.0, false));
        assertEquals(Homing.State.HOMING, switchStep(h, 10.5, false));
        assertEquals(Homing.State.HOMED, switchStep(h, 11.0, true));
        assertTrue(h.homed());
        assertEquals("a homed state machine ignores later steps", Homing.State.HOMED, switchStep(h, 20.0, false));
    }

    @Test
    public void withASwitchAStallDoesNotCount() {
        Homing h = new Homing("Mechanisms.Arm.DIRECTION");
        for (double t = 0; t <= 1.0; t += 0.05) {
            assertEquals(Homing.State.HOMING, h.step(t, true, false, 0, STALL_TPS, STALL_S, TIMEOUT_S));
        }
    }

    @Test
    public void withoutASwitchItHomesOnceStillForTheStallTime() {
        Homing h = new Homing("Mechanisms.Arm.DIRECTION");
        assertEquals(Homing.State.HOMING, stallStep(h, 0.0, 400));
        assertEquals(Homing.State.HOMING, stallStep(h, 0.5, 400));
        assertEquals("slow but still moving", Homing.State.HOMING, stallStep(h, 0.6, 25));
        assertEquals(Homing.State.HOMING, stallStep(h, 0.7, 5));
        assertEquals(Homing.State.HOMING, stallStep(h, 0.8, -5));
        assertEquals("moving again restarts the stall time", Homing.State.HOMING, stallStep(h, 0.9, 100));
        assertEquals(Homing.State.HOMING, stallStep(h, 1.0, 0));
        assertEquals(Homing.State.HOMING, stallStep(h, 1.1, 0));
        assertEquals(Homing.State.HOMED, stallStep(h, 1.25, 0));
    }

    @Test
    public void alreadyOnTheStopItHomesAfterTheStallTime() {
        Homing h = new Homing("Mechanisms.Arm.DIRECTION");
        assertEquals(Homing.State.HOMING, stallStep(h, 5.0, 0));
        assertEquals(Homing.State.HOMING, stallStep(h, 5.2, 0));
        assertEquals(Homing.State.HOMED, stallStep(h, 5.35, 0));
    }

    @Test
    public void aMissingVelocityCountsAsMoving() {
        Homing h = new Homing("Mechanisms.Arm.DIRECTION");
        for (double t = 0; t <= 1.0; t += 0.1) {
            assertEquals(Homing.State.HOMING, stallStep(h, t, Double.NaN));
        }
    }

    @Test
    public void itFailsAfterTheTimeoutAndRestartTriesAgain() {
        Homing h = new Homing("Mechanisms.Arm.DIRECTION");
        assertEquals(Homing.State.HOMING, switchStep(h, 0.0, false));
        assertEquals(Homing.State.HOMING, switchStep(h, 2.0, false));
        assertEquals(Homing.State.FAILED, switchStep(h, 2.01, false));
        assertEquals("a failed state machine stays failed", Homing.State.FAILED, switchStep(h, 3.0, true));

        h.restart();
        assertEquals(Homing.State.HOMING, h.state());
        assertEquals("the timeout starts again from the first step after restart()", Homing.State.HOMING,
                switchStep(h, 10.0, false));
        assertEquals(Homing.State.HOMING, switchStep(h, 11.5, false));
        assertEquals(Homing.State.HOMED, switchStep(h, 11.6, true));
    }

    @Test
    public void markHomedSkipsHoming() {
        Homing h = new Homing("Mechanisms.Arm.DIRECTION");
        h.markHomed();
        assertTrue(h.homed());
        assertEquals(Homing.State.HOMED, switchStep(h, 0, false));
    }

    /** A mechanism that goes up never reaches the bottom: the message names what turns its motor around. */
    @Test
    public void aTimeoutNamesTheDirectionConstant() {
        Homing h = new Homing("Mechanisms.Arm.DIRECTION");
        h.step(0, true, false, 100, 10, 0.2, 5);
        h.step(6, true, false, 100, 10, 0.2, 5);
        assertEquals("homing failed: it did not reach its bottom stop in 5.0 s. If it went up, flip "
                + "Mechanisms.Arm.DIRECTION", h.problem());
    }
}
