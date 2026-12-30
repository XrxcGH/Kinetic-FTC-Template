// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import com.kinetic.auto.KineticCommand;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

/**
 * Claw on a fake ClawIO: setpoint selection (live tuned), positions clamped to the claw's limits, a position sent in
 * every loop, at target MOVE_TIME_S after a change, the auto command, and stop.
 */
public class ClawControllerTest {
    private static final double EPS = 1e-9;
    private static final double DT = 0.02;

    /** A servo that records what it is sent. */
    static final class FakeClawIO implements Claw.ClawIO {
        double position = Double.NaN;
        int writes;

        @Override
        public void setPosition(double p) {
            position = p;
            writes++;
        }
    }

    private TestClock clock;
    private FakeClawIO io;
    private double openPosition;
    private double maxPosition;

    @Before
    public void setUp() {
        clock = new TestClock().install();
        openPosition = RobotConstants.Mechanisms.Claw.OPEN_POSITION;
        maxPosition = RobotConstants.Mechanisms.Claw.MAX_POSITION;
        io = new FakeClawIO();
    }

    @After
    public void tearDown() {
        RobotConstants.Mechanisms.Claw.OPEN_POSITION = openPosition;
        RobotConstants.Mechanisms.Claw.MAX_POSITION = maxPosition;
        TestClock.uninstall();
    }

    private void step(Claw claw) {
        clock.advance(DT);
        claw.update();
    }

    @Test
    public void nothingIsSentBeforeAPosition() {
        Claw claw = new Claw(io);
        step(claw);
        assertEquals(0, io.writes);
        assertFalse(claw.atTarget());
        assertTrue(Double.isNaN(claw.position()));
    }

    @Test
    public void setpointsAreSentEveryLoopAndFollowedLive() {
        Claw claw = new Claw(io);
        claw.close();
        step(claw);
        assertSame(Claw.Setpoint.CLOSED, claw.setpoint());
        assertEquals(RobotConstants.Mechanisms.Claw.CLOSED_POSITION, io.position, EPS);
        step(claw);
        step(claw);
        io.position = Double.NaN; // the hub lost power for a moment and forgot it
        step(claw);
        assertEquals("sent again without a button", RobotConstants.Mechanisms.Claw.CLOSED_POSITION, io.position, EPS);

        claw.open();
        step(claw);
        assertEquals(RobotConstants.Mechanisms.Claw.OPEN_POSITION, io.position, EPS);
        RobotConstants.Mechanisms.Claw.OPEN_POSITION = 0.65; // tuned live
        step(claw);
        assertEquals(0.65, io.position, EPS);
    }

    @Test
    public void positionsAreClampedToTheLimits() {
        RobotConstants.Mechanisms.Claw.MAX_POSITION = 0.8;
        Claw claw = new Claw(io);
        claw.setPosition(1.5);
        step(claw);
        assertNull(claw.setpoint());
        assertEquals(0.8, io.position, EPS);
        claw.setPosition(-1);
        step(claw);
        assertEquals(RobotConstants.Mechanisms.Claw.MIN_POSITION, io.position, EPS);
        claw.setPosition(Double.NaN);
        step(claw);
        assertEquals("NaN is ignored", RobotConstants.Mechanisms.Claw.MIN_POSITION, io.position, EPS);
    }

    @Test
    public void atTargetMoveTimeAfterAChange() {
        Claw claw = new Claw(io);
        claw.close();
        step(claw);
        assertFalse(claw.atTarget());
        double moveS = RobotConstants.Mechanisms.Claw.MOVE_TIME_S;
        clock.advance(moveS - 2 * DT);
        step(claw);
        assertFalse("still moving", claw.atTarget());
        step(claw);
        step(claw);
        assertTrue(claw.atTarget());

        claw.open();
        assertFalse("a new target is not reached until it is sent and has had time", claw.atTarget());
        step(claw);
        assertFalse(claw.atTarget());
    }

    @Test
    public void commandSendsAtOnceAndFinishesAfterTheMoveTime() {
        Claw claw = new Claw(io);
        KineticCommand c = claw.command(Claw.Setpoint.OPEN);
        c.initialize();
        assertEquals("sent when the command starts", 1, io.writes);
        assertEquals(RobotConstants.Mechanisms.Claw.OPEN_POSITION, io.position, EPS);
        assertFalse(c.isFinished());
        clock.advance(RobotConstants.Mechanisms.Claw.MOVE_TIME_S + DT);
        assertTrue(c.isFinished());
    }

    @Test
    public void stopSendsNothingMoreAndTheServoHolds() {
        Claw claw = new Claw(io);
        claw.close();
        step(claw);
        claw.stop();
        assertNull(claw.setpoint());
        RobotConstants.Mechanisms.Claw.OPEN_POSITION = 0.9;
        step(claw);
        step(claw);
        assertEquals(1, io.writes);
        assertEquals(RobotConstants.Mechanisms.Claw.CLOSED_POSITION, claw.position(), EPS);
    }
}
