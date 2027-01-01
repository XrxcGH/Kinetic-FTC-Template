// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import com.kinetic.auto.KineticCommand;
import com.kinetic.core.KineticCore;
import com.kinetic.core.Topic;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

/**
 * Arm (the IO layer variant) on a fake ArmIO: inputs are read once per loop and published, the control reads only
 * the inputs, the homing state machine (stall, limit switch, and timeout), the zero carried to a new Arm, setpoint
 * selection and limits, cosine gravity, and at target.
 */
public class ArmControllerTest {
    private static final double EPS = 1e-9;
    private static final double DT = 0.02;

    /** An arm the test moves by hand. */
    static final class FakeArmIO implements Arm.ArmIO {
        double positionTicks;
        double velocityTicks;
        double batteryVolts = 12.0;
        boolean limitPressed;
        double volts;
        int reads;
        int writes;

        @Override
        public void updateInputs(Arm.ArmInputs inputs) {
            inputs.positionTicks = positionTicks;
            inputs.velocityTicks = velocityTicks;
            inputs.batteryVolts = batteryVolts;
            inputs.limitPressed = limitPressed;
            inputs.motorVolts = volts;
            reads++;
        }

        @Override
        public void setVolts(double v) {
            volts = v;
            writes++;
        }
    }

    private TestClock clock;
    private FakeArmIO io;
    private final ExampleConstants constants = new ExampleConstants();

    @Before
    public void setUp() {
        clock = new TestClock().install();
        Arm.forgetZero();
        constants.install();
        io = new FakeArmIO();
    }

    @After
    public void tearDown() {
        Arm.forgetZero();
        TestClock.uninstall();
        constants.restore();
    }

    private void step(Arm arm) {
        clock.advance(DT);
        arm.update();
    }

    /** Moves the arm there in steps it can really make, one loop each. */
    private void moveTo(Arm arm, double deg) {
        double end = ticks(deg);
        double step = ticks(8);
        while (io.positionTicks != end) {
            io.positionTicks += Math.max(-step, Math.min(step, end - io.positionTicks));
            step(arm);
        }
    }

    private double ticks(double deg) {
        return deg * RobotConstants.Mechanisms.Arm.TICKS_PER_DEG;
    }

    /** An arm homed on a stall with the encoder reading {@code zeroTicks} on the bottom stop. */
    private Arm homedArm(double zeroTicks) {
        io.positionTicks = zeroTicks;
        Arm arm = new Arm(io);
        for (int i = 0; i < 40 && !arm.isHomed(); i++) step(arm);
        assertTrue(arm.isHomed());
        return arm;
    }

    @Test
    public void homingStaysWithinMaxPower() {
        RobotConstants.Mechanisms.Arm.MAX_POWER = 0.1;
        RobotConstants.Mechanisms.Arm.HOME_VOLTS = 6;
        step(new Arm(io));
        assertEquals(-0.1 * io.batteryVolts, io.volts, 1e-9);
    }

    @Test
    public void thePressedSwitchZeroesTheArmAndBlocksDownwardPower() {
        RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = true;
        io.positionTicks = 120;
        io.velocityTicks = -200; // still moving, so only the switch can end the homing
        io.limitPressed = true;
        Arm arm = new Arm(io);
        step(arm);
        assertTrue("homed by the switch", arm.isHomed());
        io.velocityTicks = 0;
        io.positionTicks += ticks(8); // the encoder says 8 deg up, but the arm rests on the switch
        arm.goTo(0);
        double lowest = 0;
        for (int i = 0; i < 4; i++) {
            step(arm);
            lowest = Math.min(lowest, io.volts);
        }
        assertEquals("never down while the switch is pressed", 0, lowest, 0);
        io.limitPressed = false;
        for (int i = 0; i < 10; i++) {
            step(arm);
            lowest = Math.min(lowest, io.volts);
        }
        assertTrue("down again once the arm left the switch", lowest < 0);
    }

    @Test
    public void inputsAreReadOncePerLoopAndPublished() {
        io.positionTicks = 42;
        io.velocityTicks = -7;
        Arm arm = new Arm(io);
        step(arm);
        assertEquals(1, io.reads);
        assertEquals(1, io.writes);
        assertEquals(42, arm.inputs().positionTicks, EPS);
        assertEquals(-7, arm.inputs().velocityTicks, EPS);
        step(arm);
        assertEquals(2, io.reads);
        Topic t = KineticCore.get().topics().get(Arm.NAME + "/positionTicks");
        assertNotNull("Kinetic.inputs published the inputs", t);
        assertEquals(42.0, (Double) t.value(), EPS);
        assertEquals("ticks", t.meta().get("units"));
    }

    @Test
    public void homesOnAStallThenZeroesThere() {
        io.positionTicks = 300;
        Arm arm = new Arm(io);
        step(arm);
        assertEquals("homing drives down at HOME_VOLTS", -RobotConstants.Mechanisms.Arm.HOME_VOLTS, io.volts, 1e-9);
        assertFalse(arm.isHomed());
        io.velocityTicks = -200; // swinging down
        for (int i = 0; i < 30; i++) step(arm);
        assertFalse(arm.isHomed());
        io.velocityTicks = 0; // resting on the bottom stop
        for (int i = 0; i < 30 && !arm.isHomed(); i++) step(arm);
        assertTrue(arm.isHomed());
        assertEquals(0, io.volts, EPS);
        io.positionTicks = 300 + ticks(8);
        step(arm);
        assertEquals(8, arm.position(), 1e-6);
    }

    @Test
    public void homesOnTheLimitSwitchWhenItHasOne() {
        RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = true;
        Arm arm = new Arm(io);
        for (int i = 0; i < 50; i++) step(arm);
        assertFalse("a stall does not count with a switch", arm.isHomed());
        io.limitPressed = true;
        step(arm);
        assertTrue(arm.isHomed());
    }

    @Test
    public void homingTimesOut() {
        RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = true;
        Arm arm = new Arm(io);
        for (double t = 0; t <= RobotConstants.Mechanisms.Arm.HOME_TIMEOUT_S + 0.1; t += DT) step(arm);
        assertTrue(arm.homingFailed());
        assertEquals(0, io.volts, EPS);
        arm.rehome();
        step(arm);
        assertTrue(io.volts < 0);
    }

    @Test
    public void zeroCarriesOverToTheNextArm() {
        Arm first = homedArm(80);
        for (double deg = 5; deg <= 45; deg += 5) {
            io.positionTicks = 80 + ticks(deg);
            step(first);
        }
        FakeArmIO teleOp = new FakeArmIO();
        teleOp.positionTicks = 80 + ticks(45);
        Arm second = new Arm(teleOp);
        assertTrue(second.isHomed());
        clock.advance(DT);
        second.update();
        assertEquals(45, second.position(), 1e-6);
    }

    @Test
    public void setpointsAreSelectedFollowedLiveAndClamped() {
        Arm arm = homedArm(0);
        arm.goTo(Arm.Setpoint.SCORE);
        step(arm);
        assertSame(Arm.Setpoint.SCORE, arm.setpoint());
        assertEquals(RobotConstants.Mechanisms.Arm.SCORE_DEG, arm.goal(), EPS);
        RobotConstants.Mechanisms.Arm.SCORE_DEG = 100;
        step(arm);
        assertEquals(100, arm.goal(), EPS);
        arm.goTo(Arm.Setpoint.STOW);
        step(arm);
        assertEquals(RobotConstants.Mechanisms.Arm.STOW_DEG, arm.goal(), EPS);
        arm.goTo(720);
        step(arm);
        assertEquals(RobotConstants.Mechanisms.Arm.MAX_DEG, arm.goal(), EPS);
        arm.goTo(-720);
        step(arm);
        assertEquals(RobotConstants.Mechanisms.Arm.MIN_DEG, arm.goal(), EPS);
    }

    @Test
    public void holdingLevelTakesKgAndHoldingUprightTakesNone() {
        Arm arm = homedArm(0);
        double level = RobotConstants.Mechanisms.Arm.HORIZONTAL_DEG;
        moveTo(arm, level);
        arm.goTo(level);
        for (int i = 0; i < 5; i++) step(arm);
        assertEquals("cosine gravity: all of kG with the arm level", RobotConstants.Mechanisms.Arm.KG, io.volts, 1e-6);

        double upright = level + 90;
        arm.stop();
        moveTo(arm, upright);
        arm.goTo(upright);
        for (int i = 0; i < 5; i++) step(arm);
        assertEquals("none of kG with the arm upright", 0, io.volts, 1e-6);
    }

    @Test
    public void voltsStayWithinMaxPower() {
        Arm arm = homedArm(0);
        arm.goTo(Arm.Setpoint.SCORE);
        for (int i = 0; i < 100; i++) {
            step(arm);
            assertTrue(Math.abs(io.volts) <= RobotConstants.Mechanisms.Arm.MAX_POWER * io.batteryVolts + 1e-6);
        }
    }

    @Test
    public void aNewCommandIsNotFinishedOnTheLastMovesAtTarget() {
        Arm arm = homedArm(0);
        arm.goTo(Arm.Setpoint.SCORE);
        moveTo(arm, RobotConstants.Mechanisms.Arm.SCORE_DEG);
        for (int i = 0; i < 200; i++) step(arm);
        assertTrue(arm.atTarget());
        // the auto runner calls initialize() and isFinished() in the same loop, before the arm's update()
        KineticCommand stow = arm.command(Arm.Setpoint.STOW);
        stow.initialize();
        assertFalse("the new move has not started", stow.isFinished());
        assertEquals(RobotConstants.Mechanisms.Arm.STOW_DEG, arm.goal(), EPS);
    }

    @Test
    public void atTargetOnceTheProfileFinishesAtTheGoal() {
        Arm arm = homedArm(0);
        arm.goTo(Arm.Setpoint.SCORE);
        step(arm);
        assertFalse(arm.atTarget());
        moveTo(arm, RobotConstants.Mechanisms.Arm.SCORE_DEG);
        for (int i = 0; i < 200; i++) step(arm);
        assertTrue(arm.atTarget());
        assertTrue(arm.command(Arm.Setpoint.SCORE).isFinished());
        arm.stop();
        assertEquals(0, io.volts, EPS);
        assertFalse(arm.atTarget());
        assertTrue("no target after stop", Double.isNaN(arm.goal()));
    }

    /** A wrong direction looks like a failed homing, so the message names the constant to flip. */
    @Test
    public void aFailedHomingNamesTheDirectionConstant() {
        RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = true;
        Arm arm = new Arm(io);
        for (int i = 0; i < 200 && arm.problem() == null; i++) step(arm);
        assertTrue(arm.problem(), arm.problem().endsWith("If it went up, flip Mechanisms.Arm.DIRECTION"));
    }

    /** Right after homing, the angle that was read before it is not where the arm is. */
    @Test
    public void holdStillRightAfterHomingDoesNotGoToTheOldAngle() {
        RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = true;
        io.limitPressed = true;
        Arm arm = new Arm(io);
        step(arm);
        io.limitPressed = false;
        moveTo(arm, 90);
        arm.rehome();
        io.limitPressed = true;
        step(arm);
        assertTrue(arm.isHomed());
        arm.holdStill();
        io.limitPressed = false;
        for (int i = 0; i < 5; i++) {
            step(arm);
            assertEquals(0, io.volts, 0);
        }
    }

    /** Homing drives the arm with fixed volts, so with its weight it can come down fast: the text must not say slowly. */
    @Test
    public void theDriverStationIsToldThatTheArmHomesAgain() {
        Arm arm = homedArm(0);
        moveTo(arm, 90);
        io.positionTicks = ticks(-90); // an impossible angle
        for (int i = 0; i < 50 && arm.isHomed(); i++) step(arm); // it waits to see whether the count started again
        assertFalse(arm.isHomed());
        assertEquals("its angle is not known any more, so it homes again. It moves down, maybe fast, and then it can go "
                + "back up by itself: keep hands away", arm.notice());
    }

    @Test
    public void holdStillStartsAnUnfinishedHomingAgain() {
        RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = false;
        Arm arm = new Arm(io);
        for (int i = 0; i < 5; i++) step(arm);
        arm.holdStill();
        clock.advance(1); // longer than the stall time
        arm.goTo(Arm.Setpoint.SCORE);
        step(arm);
        assertFalse("its angle now is not zero", arm.isHomed());
        assertTrue("it homes", io.volts < 0);
    }
}
