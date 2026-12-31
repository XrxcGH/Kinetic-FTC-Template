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
 * Turret on a fake TurretIO: zero where it is built (and carried to the next Turret), targets clamped to the soft
 * limits, manual power stopped at a soft limit and capped at MAX_POWER, setpoint selection, at target, and stop.
 */
public class TurretControllerTest {
    private static final double EPS = 1e-9;
    private static final double DT = 0.02;

    /** A turret the test turns by hand. */
    static final class FakeTurretIO implements Turret.TurretIO {
        double positionTicks;
        double velocityTicksPerSec;
        double volts = 12.0;
        double power;

        @Override
        public double positionTicks() {
            return positionTicks;
        }

        @Override
        public double velocityTicksPerSec() {
            return velocityTicksPerSec;
        }

        @Override
        public double batteryVolts() {
            return volts;
        }

        @Override
        public void setPower(double p) {
            power = p;
        }
    }

    private TestClock clock;
    private FakeTurretIO io;
    private final ExampleConstants constants = new ExampleConstants();

    @Before
    public void setUp() {
        clock = new TestClock().install();
        Turret.forgetZero();
        constants.install();
        io = new FakeTurretIO();
    }

    @After
    public void tearDown() {
        Turret.forgetZero();
        TestClock.uninstall();
        constants.restore();
    }

    private void step(Turret turret) {
        clock.advance(DT);
        turret.update();
    }

    /** Moves the turret there in steps it can really make, one loop each. */
    private void moveTo(Turret turret, double deg) {
        double end = ticks(deg);
        double step = ticks(8);
        while (io.positionTicks != end) {
            io.positionTicks += Math.max(-step, Math.min(step, end - io.positionTicks));
            step(turret);
        }
    }

    private double ticks(double deg) {
        return deg * RobotConstants.Mechanisms.Turret.TICKS_PER_DEG;
    }

    /** Right after a new zero, the angle that was read before it is not where the turret faces. */
    @Test
    public void holdStillRightAfterANewZeroDoesNotGoToTheOldAngle() {
        Turret turret = new Turret(io);
        step(turret);
        moveTo(turret, 40);
        turret.zeroHere();
        turret.holdStill();
        for (int i = 0; i < 5; i++) {
            step(turret);
            assertEquals(0, io.power, 0);
        }
    }

    @Test
    public void zeroIsWhereTheFirstTurretIsBuiltAndCarriesOver() {
        io.positionTicks = 900;
        Turret first = new Turret(io);
        step(first);
        assertEquals(0, first.position(), EPS);

        for (double deg = 5; deg <= 30; deg += 5) {
            io.positionTicks = 900 + ticks(deg);
            step(first);
        }
        FakeTurretIO teleOp = new FakeTurretIO();
        teleOp.positionTicks = 900 + ticks(30);
        Turret second = new Turret(teleOp);
        clock.advance(DT);
        second.update();
        assertEquals("TeleOp keeps the autonomous's zero", 30, second.position(), 1e-6);

        second.zeroHere();
        clock.advance(DT);
        second.update();
        assertEquals(0, second.position(), 1e-6);
    }

    @Test
    public void targetsAreClampedToTheSoftLimits() {
        Turret turret = new Turret(io);
        turret.aim(200);
        step(turret);
        assertNull(turret.setpoint());
        assertEquals(RobotConstants.Mechanisms.Turret.MAX_DEG, turret.goal(), EPS);
        turret.aim(-200);
        step(turret);
        assertEquals(RobotConstants.Mechanisms.Turret.MIN_DEG, turret.goal(), EPS);
        turret.aim(45);
        step(turret);
        assertEquals(45, turret.goal(), EPS);
    }

    @Test
    public void manualPowerStopsAtTheSoftLimitsAndIsCapped() {
        Turret turret = new Turret(io);
        turret.manual(1);
        step(turret);
        assertEquals("capped at MAX_POWER", RobotConstants.Mechanisms.Turret.MAX_POWER, io.power, EPS);

        moveTo(turret, RobotConstants.Mechanisms.Turret.MAX_DEG + 1);
        assertEquals("no further counterclockwise past MAX_DEG", 0, io.power, EPS);
        turret.manual(-0.3);
        step(turret);
        assertEquals("back toward the middle is allowed", -0.3, io.power, EPS);

        moveTo(turret, RobotConstants.Mechanisms.Turret.MIN_DEG - 1);
        assertEquals("no further clockwise past MIN_DEG", 0, io.power, EPS);
        assertFalse("manual power holds no angle", turret.atTarget());
    }

    @Test
    public void forwardSetpointFollowsLiveTuning() {
        Turret turret = new Turret(io);
        turret.aim(Turret.Setpoint.FORWARD);
        step(turret);
        assertSame(Turret.Setpoint.FORWARD, turret.setpoint());
        assertEquals(RobotConstants.Mechanisms.Turret.FORWARD_DEG, turret.goal(), EPS);
        RobotConstants.Mechanisms.Turret.FORWARD_DEG = 5;
        step(turret);
        assertEquals(5, turret.goal(), EPS);
    }

    @Test
    public void atTargetOnceTheProfileFinishesAtTheGoal() {
        Turret turret = new Turret(io);
        turret.aim(60);
        step(turret);
        step(turret);
        assertFalse(turret.atTarget());
        assertTrue("turning counterclockwise", io.power > 0);
        moveTo(turret, 60);
        for (int i = 0; i < 100; i++) step(turret);
        assertTrue(turret.atTarget());
        io.positionTicks = ticks(60 + 3 * RobotConstants.Mechanisms.Turret.TOLERANCE_DEG);
        step(turret);
        assertFalse(turret.atTarget());
    }

    @Test
    public void aNewAimIsNotAtTargetOnTheLastTurn() {
        Turret turret = new Turret(io);
        turret.aim(60);
        moveTo(turret, 60);
        for (int i = 0; i < 100; i++) step(turret);
        assertTrue(turret.atTarget());
        // the auto runner calls initialize() and isFinished() in the same loop, before the turret's update()
        KineticCommand forward = turret.command(Turret.Setpoint.FORWARD);
        forward.initialize();
        assertFalse("the new turn has not started", forward.isFinished());
        assertEquals(RobotConstants.Mechanisms.Turret.FORWARD_DEG, turret.goal(), EPS);

        turret.aim(60);
        for (int i = 0; i < 100; i++) step(turret);
        assertTrue(turret.atTarget());
        turret.manual(0.2);
        assertFalse("manual power holds no angle, from the call on", turret.atTarget());
    }

    @Test
    public void stopSendsZero() {
        Turret turret = new Turret(io);
        turret.aim(60);
        for (int i = 0; i < 5; i++) step(turret);
        assertTrue(io.power > 0);
        turret.stop();
        assertEquals(0, io.power, EPS);
        step(turret);
        assertEquals(0, io.power, EPS);
        assertTrue("no target after stop", Double.isNaN(turret.goal()));
        assertFalse(turret.atTarget());

        turret.manual(0.2);
        step(turret);
        assertTrue("manual power holds no angle", Double.isNaN(turret.goal()));
    }
}
