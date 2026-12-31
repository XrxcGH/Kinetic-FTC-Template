// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import com.kinetic.auto.KineticCommand;

import org.firstinspires.ftc.teamcode.ExampleConstants;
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
 * Lift on a fake LiftIO: the homing state machine (limit switch, stall, timeout, and rehome), the zero carried to a
 * new Lift, setpoint selection (live tuned, clamped to the limits), the limit switch blocking downward power, at
 * target after the profile finishes, and stop.
 */
public class LiftControllerTest {
    private static final double EPS = 1e-9;
    private static final double DT = 0.02;

    /** A lift the test moves by hand. */
    static final class FakeLiftIO implements Lift.LiftIO {
        double positionTicks;
        double velocityTicksPerSec;
        boolean limitPressed;
        double volts = 12.0;
        double power;
        int writes;

        @Override
        public double positionTicks() {
            return positionTicks;
        }

        @Override
        public double velocityTicksPerSec() {
            return velocityTicksPerSec;
        }

        @Override
        public boolean limitPressed() {
            return limitPressed;
        }

        @Override
        public double batteryVolts() {
            return volts;
        }

        @Override
        public void setPower(double p) {
            power = p;
            writes++;
        }
    }

    private TestClock clock;
    private FakeLiftIO io;
    private final ExampleConstants constants = new ExampleConstants();

    @Before
    public void setUp() {
        clock = new TestClock().install();
        Lift.forgetZero();
        constants.install();
        io = new FakeLiftIO();
    }

    @After
    public void tearDown() {
        Lift.forgetZero();
        TestClock.uninstall();
        constants.restore();
    }

    private void step(Lift lift) {
        clock.advance(DT);
        lift.update();
    }

    /** A lift homed on its switch with the encoder reading {@code zeroTicks} at the bottom. */
    private Lift homedLift(double zeroTicks) {
        io.positionTicks = zeroTicks;
        io.limitPressed = true;
        Lift lift = new Lift(io);
        step(lift);
        assertTrue(lift.isHomed());
        io.limitPressed = false;
        return lift;
    }

    /** Moves the lift there in steps it can really make, one loop each. */
    private void moveTo(Lift lift, double inches) {
        double end = ticks(inches);
        double step = ticks(2);
        while (io.positionTicks != end) {
            io.positionTicks += Math.max(-step, Math.min(step, end - io.positionTicks));
            step(lift);
        }
    }

    private double ticks(double inches) {
        return inches * RobotConstants.Mechanisms.Lift.TICKS_PER_IN;
    }

    /** A wrong direction looks like a failed homing, so the message names the constants to flip. */
    @Test
    public void aFailedHomingNamesTheDirectionConstants() {
        RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH = true;
        RobotConstants.Mechanisms.Lift.HAS_RIGHT_MOTOR = true;
        Lift lift = new Lift(io);
        for (int i = 0; i < 200 && lift.problem() == null; i++) step(lift);
        assertTrue(lift.problem(), lift.problem().endsWith(
                "If it went up, flip Mechanisms.Lift.LEFT_DIRECTION and RIGHT_DIRECTION"));
    }

    /** A motor that turns the wrong way pushes into the bottom stop at SCORE, and the encoder stands still. */
    @Test
    public void aLiftThatNeverLeavesItsStopIsToldToCheckTheDirection() {
        RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH = true;
        RobotConstants.Mechanisms.Lift.HAS_RIGHT_MOTOR = false;
        Lift lift = homedLift(0);
        io.limitPressed = true;
        lift.goTo(Lift.Setpoint.SCORE);
        String hint = "If it never left its bottom stop, check Mechanisms.Lift.LEFT_DIRECTION";
        for (int i = 0; i < 1000 && lift.problem() == null; i++) {
            step(lift);
            String note = lift.notice();
            if (note != null && note.contains("did not count")) assertTrue(note, note.endsWith(hint));
        }
        assertTrue(lift.problem(), lift.problem().contains("did not count"));
        assertTrue(lift.problem(), lift.problem().endsWith(hint));
    }

    @Test
    public void holdStillStartsAnUnfinishedHomingAgain() {
        RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH = false;
        Lift lift = new Lift(io);
        for (int i = 0; i < 5; i++) step(lift);
        lift.holdStill();
        clock.advance(1); // longer than the stall time
        lift.goTo(Lift.Setpoint.SCORE);
        step(lift);
        assertFalse("its height now is not zero", lift.isHomed());
        assertTrue("it homes", io.power < 0);
    }

    /** Right after homing, the height that was read before it is not where the lift is. */
    @Test
    public void holdStillRightAfterHomingDoesNotGoToTheOldHeight() {
        RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH = true;
        Lift lift = homedLift(0);
        moveTo(lift, 20);
        lift.rehome();
        io.limitPressed = true;
        step(lift);
        assertTrue(lift.isHomed());
        lift.holdStill();
        io.limitPressed = false;
        for (int i = 0; i < 5; i++) {
            step(lift);
            assertEquals(0, io.power, 0);
        }
    }

    @Test
    public void homingStaysWithinMaxPower() {
        RobotConstants.Mechanisms.Lift.MAX_POWER = 0.1;
        RobotConstants.Mechanisms.Lift.HOME_VOLTS = 6;
        step(new Lift(io));
        assertEquals(-0.1, io.power, EPS);
    }

    @Test
    public void homesDownToTheLimitSwitchThenZeroesThere() {
        io.positionTicks = 500;
        Lift lift = new Lift(io);
        assertFalse(lift.isHomed());
        step(lift);
        double homePower = -RobotConstants.Mechanisms.Lift.HOME_VOLTS / io.volts;
        assertEquals("homing drives down at HOME_VOLTS", homePower, io.power, EPS);
        assertFalse(lift.isHomed());

        io.positionTicks = 120;
        io.limitPressed = true;
        step(lift);
        assertTrue(lift.isHomed());
        assertEquals("the motors stop at the switch", 0, io.power, EPS);

        io.limitPressed = false;
        io.positionTicks = 120 + ticks(1.5);
        step(lift);
        assertEquals("zero is where the switch was pressed", 1.5, lift.position(), 1e-6);
    }

    @Test
    public void homingIgnoresCommandsUntilZeroIsKnown() {
        Lift lift = new Lift(io);
        lift.goTo(Lift.Setpoint.SCORE);
        step(lift);
        assertTrue("still homing: power is down, not toward the score height", io.power < 0);
        io.limitPressed = true;
        step(lift);
        io.limitPressed = false;
        step(lift);
        assertEquals("the move starts after homing", RobotConstants.Mechanisms.Lift.SCORE_IN, lift.goal(), EPS);
        assertTrue(io.power > 0);
    }

    @Test
    public void homingTimesOutThenRehomeTriesAgain() {
        Lift lift = new Lift(io);
        step(lift);
        for (double t = 0; t <= RobotConstants.Mechanisms.Lift.HOME_TIMEOUT_S + 0.1; t += DT) step(lift);
        assertTrue(lift.homingFailed());
        assertFalse(lift.isHomed());
        assertEquals("the motors are off after a failed homing", 0, io.power, EPS);
        step(lift);
        assertEquals(0, io.power, EPS);

        lift.rehome();
        assertFalse(lift.homingFailed());
        step(lift);
        assertTrue("homing again", io.power < 0);
    }

    @Test
    public void homesOnAStallWithoutALimitSwitch() {
        RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH = false;
        io.limitPressed = true; // ignored: no switch is configured
        Lift lift = new Lift(io);
        io.velocityTicksPerSec = -300; // moving down
        for (int i = 0; i < 50; i++) step(lift);
        assertFalse("still moving: not stalled", lift.isHomed());
        io.velocityTicksPerSec = 0; // on the bottom stop
        double stall = RobotConstants.Mechanisms.Lift.HOME_STALL_S;
        for (double t = 0; t < stall - 2 * DT; t += DT) step(lift);
        assertFalse("not stalled long enough yet", lift.isHomed());
        for (int i = 0; i < 5; i++) step(lift);
        assertTrue(lift.isHomed());
    }

    @Test
    public void zeroCarriesOverToTheNextLift() {
        Lift first = homedLift(250);
        for (double in = 1; in <= 5; in++) {
            io.positionTicks = 250 + ticks(in);
            step(first);
        }
        FakeLiftIO teleOp = new FakeLiftIO();
        teleOp.positionTicks = 250 + ticks(5);
        Lift second = new Lift(teleOp);
        assertTrue("TeleOp keeps the autonomous's zero", second.isHomed());
        clock.advance(DT);
        second.update();
        assertEquals(5, second.position(), 1e-6);
        assertEquals("no homing power", 0, teleOp.power, EPS);
    }

    @Test
    public void setpointsAreSelectedFollowedLiveAndClamped() {
        Lift lift = homedLift(0);
        lift.goTo(Lift.Setpoint.SCORE);
        step(lift);
        assertSame(Lift.Setpoint.SCORE, lift.setpoint());
        assertEquals(RobotConstants.Mechanisms.Lift.SCORE_IN, lift.goal(), EPS);

        RobotConstants.Mechanisms.Lift.SCORE_IN = 18; // tuned live in the app
        step(lift);
        assertEquals(18, lift.goal(), EPS);

        lift.goTo(Lift.Setpoint.INTAKE);
        step(lift);
        assertEquals(RobotConstants.Mechanisms.Lift.INTAKE_IN, lift.goal(), EPS);

        lift.goTo(500);
        step(lift);
        assertNull(lift.setpoint());
        assertEquals("clamped to MAX_IN", RobotConstants.Mechanisms.Lift.MAX_IN, lift.goal(), EPS);
        lift.goTo(-500);
        step(lift);
        assertEquals("clamped to MIN_IN", RobotConstants.Mechanisms.Lift.MIN_IN, lift.goal(), EPS);
        lift.goTo(Double.NaN);
        step(lift);
        assertEquals("NaN is ignored", RobotConstants.Mechanisms.Lift.MIN_IN, lift.goal(), EPS);
    }

    @Test
    public void thePressedSwitchBlocksDownwardPower() {
        Lift lift = homedLift(0);
        moveTo(lift, 10);
        lift.goTo(0);
        for (int i = 0; i < 10; i++) step(lift);
        assertTrue("driving down toward 0", io.power < 0);
        io.limitPressed = true;
        step(lift);
        assertEquals("never down while the switch is pressed", 0, io.power, EPS);
        lift.goTo(Lift.Setpoint.SCORE); // the profile first slows its downward move, then heads up
        for (int i = 0; i < 40; i++) {
            if (io.power > 0) io.positionTicks += ticks(0.035); // the lift follows; standing still would switch it off
            step(lift);
            assertTrue("never down while the switch is pressed", io.power >= 0);
        }
        assertTrue("up is still allowed", io.power > 0);
    }

    @Test
    public void powerStaysWithinMaxPower() {
        Lift lift = homedLift(0);
        io.volts = 6; // a sagging battery needs more power for the same volts
        lift.goTo(Lift.Setpoint.SCORE);
        for (int i = 0; i < 100; i++) {
            step(lift);
            assertTrue(Math.abs(io.power) <= RobotConstants.Mechanisms.Lift.MAX_POWER + EPS);
        }
    }

    @Test
    public void atTargetOnceTheProfileFinishesAtTheGoal() {
        Lift lift = homedLift(0);
        lift.goTo(Lift.Setpoint.SCORE);
        step(lift);
        assertFalse("the move has just started", lift.atTarget());
        assertFalse(lift.command(Lift.Setpoint.SCORE).isFinished());
        moveTo(lift, RobotConstants.Mechanisms.Lift.SCORE_IN); // the lift gets there early
        step(lift);
        assertFalse("at the goal, but the profile has not finished", lift.atTarget());
        for (int i = 0; i < 150; i++) step(lift);
        assertTrue(lift.atTarget());
        assertTrue(lift.command(Lift.Setpoint.SCORE).isFinished());

        io.positionTicks = ticks(RobotConstants.Mechanisms.Lift.SCORE_IN - 3); // outside the tolerance
        step(lift);
        assertFalse(lift.atTarget());
    }

    @Test
    public void aNewCommandIsNotFinishedOnTheLastMovesAtTarget() {
        Lift lift = homedLift(0);
        lift.goTo(Lift.Setpoint.SCORE);
        moveTo(lift, RobotConstants.Mechanisms.Lift.SCORE_IN);
        for (int i = 0; i < 150; i++) step(lift);
        assertTrue(lift.atTarget());
        // the auto runner calls initialize() and isFinished() in the same loop, before the lift's update()
        KineticCommand stow = lift.command(Lift.Setpoint.STOW);
        stow.initialize();
        assertFalse("the new move has not started", stow.isFinished());
        assertEquals(RobotConstants.Mechanisms.Lift.STOW_IN, lift.goal(), EPS);
        lift.goTo(Lift.Setpoint.STOW); // the same goal again keeps the state
        assertFalse(stow.isFinished());
    }

    @Test
    public void commandStartsTheMove() {
        Lift lift = homedLift(0);
        lift.command(Lift.Setpoint.INTAKE).initialize();
        assertSame(Lift.Setpoint.INTAKE, lift.setpoint());
    }

    @Test
    public void stopSendsZeroAndForgetsTheTarget() {
        Lift lift = homedLift(0);
        lift.goTo(Lift.Setpoint.SCORE);
        for (int i = 0; i < 5; i++) step(lift);
        assertTrue(io.power > 0);
        lift.stop();
        assertEquals(0, io.power, EPS);
        assertNull(lift.setpoint());
        step(lift);
        assertEquals("stays stopped", 0, io.power, EPS);
        assertFalse(lift.atTarget());
        assertTrue("no target after stop", Double.isNaN(lift.goal()));
    }
}
